"""Do the sliced beads leave the ten lines' tunnels open?  Kobra X, real toolpaths, nothing printed.

From cad/personal:  python -m hardware.passage.check [--plates FOLDER] [plate ...]      about 1 min, writes report.json

Slices the projects of hardware/printing/plates again in a temporary folder (offline, see printing/check_slicing.py),
rebuilds the plastic from every bead and pushes a round line through each tunnel. If a project is not there, it is
made again from the committed STLs with hardware.printing.kobra's own list. G-code never leaves the temporary folder.
"""

import argparse
import hashlib
import json
import re
import shutil
import tempfile
import zipfile
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial import cKDTree
from shapely import LineString, Polygon, contains_xy
from shapely.ops import unary_union

from digits import digit
from hardware.frames import ASM, LINKS, PORTS, Kinematics
from hardware.passage import toolpath as tp
from hardware.printing import kobra
from printing import check_slicing as slicer
from rig import HERE as PERSONAL
from rig import apply

HERE = Path(__file__).resolve().parent
PLATES = ("links", "carriers", "palm_10")
LINE, CORD = 0.5, 1.2  # braided line; thickest return cord named in the design
SIDE, SAG = 0.10, 0.32  # assumed bad print: walls this much thicker, ceilings two layers lower


@dataclass
class Passage:
    name: str
    plate: str
    part: str  # name in hand_10.json
    holds: float
    bore: float
    path: np.ndarray  # hand frame at rest
    floor: dict = field(default_factory=dict)  # flat link tunnels: hand-frame points on the axis, for the wall and lips


# ---------------------------------------------------------------- where the tunnels are, from the CAD's own numbers
def arc(c, inward, toward, bore, rho, angle, depth, lead=0.0):
    """Middle of the bent tube that hardware.wear.lips.bent cuts, from inside the bore outwards."""
    c, inward, toward = (np.asarray(v, float) for v in (c, inward, toward))
    inward = inward / np.linalg.norm(inward)
    toward = toward - inward * (toward @ inward)
    toward /= np.linalg.norm(toward)
    a = np.radians(np.linspace(0, angle, 30))[:, None]
    R = rho + bore
    p = c + depth * inward + R * toward - R * np.cos(a) * toward - R * np.sin(a) * inward
    return np.vstack([p, p[-1] + lead * (np.sin(a[-1]) * toward - np.cos(a[-1]) * inward)])


def finger_arc(d, j, fork):
    """Rounded mouth of a finger joint in the straight frame, y from that joint's pin."""
    from hardware.wear import lips

    i, lean = (j - 1 if fork else j), 0.0
    if 0 <= i < d.n - 1:
        lean = (d.line_r[i] - d.line_r[i + 1]) / (d.piv[i + 1] - d.piv[i])
    y = digit._guide_y(d, j)[0 if fork else 1]
    back = np.array([0, 1, lean]) * (-1 if fork else 1)
    rho, angle = lips.FORK[j] if fork else lips.TONGUE
    return arc([0, y, -d.line_r[j] + y * lean], back, [0, 0, -1], lips.BORE, rho, angle, lips.lip_depth(d, j, fork))


def link_passages(h, n):
    s = h.specs[n]
    d = digit.Dims(s.lengths, s.widths)
    names = digit.names(d.n)
    for j, k in enumerate(names):
        world, r = h.neutral[LINKS[n][j]], d.line_r[j]
        put = lambda p: apply(world, np.asarray(p, float))
        row = lambda what, holds, p: Passage(f"{n} {k} {what}", "links", f"{n}_{k}", holds, digit.CHANNEL_D, put(p))
        start = digit._guide_y(d, j)[1]
        tongue = finger_arc(d, j, False)[::-1]
        if j < d.n - 1:
            long, r1 = d.piv[j + 1] - d.piv[j], d.line_r[j + 1]
            stop = long + digit._guide_y(d, j + 1)[0]
            fork = finger_arc(d, j + 1, True) + [0, long, 0]
            z = lambda y: r + (r1 - r) * y / long
            yield row("bend line, straight", LINE, [[0, 0, -r], [0, stop + 1, -z(stop + 1)]])
            both = row("bend line, over both lips", LINE, np.vstack([tongue, fork]))
            both.floor = {"tongue": both.path[len(tongue) - 1], "fork": both.path[len(tongue)]}
            yield both
            yield row("return tunnel", CORD, [[0, 0, r], [0, stop + 1, z(stop + 1)]])
        else:
            pocket = start + digit.STOPPER_Y
            yield row("bend line, straight", LINE, [[0, 0, -r], [0, pocket + 1, -r]])
            tip = row("bend line, over the lip", LINE, np.vstack([tongue, [[0, pocket + 1, -r]]]))
            tip.floor = {"tongue": tip.path[len(tongue) - 1], "end": put([0, pocket - 0.2, -r])}
            yield tip
            yield row("return tunnel", CORD, [[0, 0, r], [0, digit._clamp(d, j)[0] - d.piv[j] + 1.0, r]])


def knuckle_passages(h, n):
    """The four spreading bases, and the fixed half of each knuckle in the palm."""
    from hardware.anchors import knot_y
    from hardware.knuckles import module as kn
    from hardware.wear import lips

    s = h.specs[n]
    g, _, _, _, entry = kn._local(n)
    d, P = g.d, g.P
    put = lambda p: apply(s.frame, np.asarray(p, float))
    at = lambda u, v, z=-g.r: [g.s * u, v - P, z]
    base = lambda what, holds, bore, p: Passage(f"{n} base {what}", "carriers", f"{n}_base", holds, bore, put(p))
    palm = lambda what, holds, bore, p: Passage(f"{n} palm knuckle {what}", "palm_10", "palm_10", holds, bore, put(p))
    front, slot, a = kn.DISC_R + kn.DISC_GAP, digit._guide_y(d, 0)[0] + P, g.k.arm
    knot = knot_y(n, d) + P
    yield base("bend line, straight", LINE, digit.CHANNEL_D, [at(0, front - 0.6), at(0, slot + 1)])
    yield base("bend line, over the lip", LINE, digit.CHANNEL_D, np.vstack([[at(0, front - 0.6)], finger_arc(d, 0, True)]))
    yield base("side line", LINE, kn.PULL_D, [at(a, -1.0), at(a, kn.KNOT_WALL - 0.6 + 1)])
    yield base("return cord", CORD, kn.CORD_D, [at(-a, -1.0), at(-a, kn.KNOT_WALL - 0.6 + 1)])
    yield base("return tunnel", CORD, digit.CHANNEL_D, [at(0, knot - 1, g.r), at(0, slot + 1, g.r)])
    for kind, u, bore, out in (("flex", 0, digit.CHANNEL_D, -1.6), ("side", a, kn.PULL_D, kn.WALL_V)):
        lip = arc(*lips._entry_lip(h, n, kind))[::-1]
        what = "bend line" if kind == "flex" else "side line"
        yield palm(what, LINE, bore, np.vstack([lip, [at(u, out + 0.6)]]))
    yield palm("return cord", CORD, kn.CORD_D, [at(-a, entry["return"][1] - 0.6), at(-a, kn.WALL_V + 0.6)])


def thumb_passages(h):
    from hardware.thumb import module as th

    joint, _, spec = th.frames(h.hand)
    d = digit.Dims(spec.lengths, spec.widths)
    seat = np.linalg.inv(joint) @ spec.frame
    row = lambda what, plate, part, holds, p, frame=joint, bore=th.BORE: Passage(
        f"thumb {what}", plate, part, holds, bore, apply(frame, np.asarray(p, float)))
    for kind, (a, b) in (("bend", th.FLEX_FIXED), ("side", th.SIDE_FIXED)):
        t = np.subtract(b, a) / np.linalg.norm(np.subtract(b, a))
        yield row(f"eyelet {kind} line", "palm_10", "palm_10", LINE, [a - 0.8 * t, b + 0.8 * t])
    for x, side in ((-th.CORD_X, "a"), (th.CORD_X, "b")):
        yield row(f"fork cord {side}", "palm_10", "palm_10", CORD, [[x, th.REAR - 0.4, th.CORD_Z], [x, -5.6, th.CORD_Z]])
    exit_ = digit.base_interface(spec.lengths, spec.widths)["flexor_exit"]
    p, e = np.array(th.FLEX_MOVING), apply(seat, [0, th.SOCKET_REAR, exit_[2]])
    t = (e - p) / np.linalg.norm(e - p)
    yield row("carrier bend line", "carriers", "thumb_carrier", LINE, [p - 0.8 * t, e, apply(seat, exit_)])
    s = np.array(th.SIDE_ANCHOR)
    aim = np.array([th.SIDE_FIXED[1][0] - s[0], -8.5, 0.0])
    aim /= np.linalg.norm(aim)
    yield row("carrier side line", "carriers", "thumb_carrier", LINE, [s - 1.0 * aim, s + aim * ((s[1] - 2.6) / -aim[1] + 0.8)])
    back, r = digit.TAB_Y[0], d.line_r[0]
    out = digit._guide_y(d, 0)[0]
    base = lambda what, holds, q: row(f"base {what}", "carriers", "thumb_base", holds, q, spec.frame)
    yield base("bend line, straight", LINE, [[0, back - 0.6, -r], [0, out + 1, -r]])
    yield base("bend line, over the lip", LINE, np.vstack([[[0, back - 0.6, -r]], finger_arc(d, 0, True)]))
    yield base("return tunnel", CORD, [[0, back + 2, r], [0, out + 1, r]])


def heel_passages(manifest):
    from hardware.wear import lips

    guides = manifest["approach"]["guides"]
    ends = {}
    for key, row in guides.items():
        n, kind = key.split("_")
        ends.setdefault(n, {"entry": {}})["entry"][kind] = row["path_mm"][-1]
    for key, (x, z) in PORTS.items():
        a, b, end = map(np.array, guides[key]["path_mm"])
        if key in lips.HEEL_KEYS:
            p = np.vstack([[a - [0, 0.6, 0]], arc(*lips.heel_lip(ends, key))])
        else:
            p = [a - [0, 0.6, 0], b, b + 0.6 * (end - b) / np.linalg.norm(end - b)]
        yield Passage(f"heel port {key.replace('_', ' ')}", "palm_10", "palm_10", LINE, 2.6, np.array(p))


def passages():
    h = Kinematics()
    manifest = json.loads((ASM / "hand_10.json").read_text())
    out = [p for n in LINKS for p in link_passages(h, n)]
    out += [p for n in LINKS if n != "thumb" for p in knuckle_passages(h, n)]
    return out + list(thumb_passages(h)) + list(heel_passages(manifest)), manifest


# ---------------------------------------------------------------- slices
def project_meshes(path):
    """Each object of a project, where it stands on the bed."""
    out = {}
    with zipfile.ZipFile(path) as z:
        if any(".gcode" in n for n in z.namelist()):
            raise RuntimeError(f"{path.name} contains G-code")
        root = z.read("3D/3dmodel.model").decode()
        for item in re.findall(r"<item [^>]*transform=\"([^\"]+)\"", root):
            # Some slicer builds lift a bed-aligned part by ~5e-8 mm.
            if not np.allclose(np.asarray(item.split(), float), np.eye(4)[:, :3].ravel(), rtol=0, atol=1e-7):
                raise RuntimeError("the plate was rearranged; update project_meshes")
        for file, t in re.findall(r'<component p:path="/([^"]+)"[^>]*transform="([^"]+)"', root):
            text = z.read(file).decode()
            t = np.array(t.split(), float).reshape(4, 3)
            v = np.array(re.findall(r'<vertex x="([^"]+)" y="([^"]+)" z="([^"]+)"', text), float)
            f = np.array(re.findall(r'<triangle v1="(\d+)" v2="(\d+)" v3="(\d+)"', text), int)
            out[re.search(r"([^/]+)\.stl_\d+\.model$", file)[1]] = trimesh.Trimesh(v @ t[:3] + t[3], f, process=False)
    return out


def slice_plate(name, folder, saved):
    """(G-code text, meshes on the bed, where the project came from)"""
    work = folder / name
    source = saved / f"{name}.3mf"
    if source.exists():
        work.mkdir()
        project = Path(shutil.copy(source, work / "project.3mf"))
        origin = "saved project"
    else:
        files, supports = kobra.jobs()[name]
        slicer.job(name, files, supports, folder, False)
        project = work / "clean.3mf"
        origin = "rebuilt from the committed STLs"
    out = work / "passage"
    out.mkdir()
    txt = slicer.run_slicer(out, [str(project)])
    return txt, project_meshes(project), origin


def on_bed(mesh, stl):
    """Shift from the committed print STL to the plate, after proving both are the same solid."""
    part = trimesh.load(stl)
    shift = mesh.bounds.mean(0) - part.bounds.mean(0)
    away = cKDTree(mesh.vertices).query(part.vertices + shift)[0].max()
    if away > 2e-3 or abs(mesh.volume - part.volume) > 2e-4 * part.volume or len(mesh.faces) != len(part.faces):
        raise RuntimeError(f"{stl.name}: the plate holds another version of this part ({away:.3f} mm)")
    return shift


def drawn_layers(mesh, layers):
    zs = np.array([(a + b) / 2 for a, b in layers])
    out = []
    for (a, b), s in zip(layers, mesh.section_multiplane([0, 0, 0], [0, 0, 1], zs)):
        out.append((a, b, Polygon() if s is None else unary_union([p.buffer(0) for p in s.polygons_full])))
    return out


# ---------------------------------------------------------------- one passage
def measure(job):
    q, path, marks, near, mesh = job
    space = tp.Space(path, q.bore / 2)
    slabs = tp.plastic(near)
    drawn = drawn_layers(mesh, [(a, b) for a, b, _ in slabs])
    solid = space.fill(slabs)
    size, where = space.passes(solid)
    t = path[-1] - path[0]
    out = {
        "passage": q.name, "plate": q.plate, "holds_mm": q.holds, "drawn_bore_mm": q.bore,
        "lies": "flat" if abs(t[2]) < 0.5 * np.linalg.norm(t) else "upright",
        "fits_drawing_in_layers_mm": round(space.passes(space.fill(drawn))[0], 2), "fits_sliced_mm": round(size, 2),
        "fits_bad_print_mm": round(space.passes(space.worse(solid, SIDE, SAG))[0], 2),
        "tightest_at_mm": round(where, 1), "length_mm": round(float(space.s[-1]), 1),
        "support_inside": props_inside(space, near),
    }
    for key, held in (("bead_middle_over_air", 0.5), ("bead_90pct_over_air", 0.1)):
        run, kind, z, share = tp.over_air(near, slabs, space, held)
        out[key] = {"mm": round(run, 1), "bead": kind, "z_mm": round(z, 2), "share_on_plastic": round(share, 2)}
    thick, area, at = tp.lost(slabs, drawn, space)
    out["largest_lost_patch"] = {"thick_mm": round(thick, 2), "area_mm2": round(area, 2), "z_mm": round(at, 2)}
    if marks:
        (x, y0, z0), (_, y1, z1) = marks["tongue"], marks.get("fork", marks.get("end"))
        ys, z = np.linspace(y0, y1, 25), (z0 + z1) / 2
        out["wall_under_bore_mm"] = {"drawn": round(tp.floor(drawn, x, z, ys), 2), "sliced": round(tp.floor(slabs, x, z, ys), 2)}
        way = np.sign(y1 - y0)  # the lips start at the marks; stand 0.5 mm inside them
        out["lip_turn_per_layer_corner_deg"] = {"tongue": tp.lip_corners(slabs, x, z, y0 + 0.5 * way, -way)}
        if "fork" in marks:
            out["lip_turn_per_layer_corner_deg"]["fork"] = tp.lip_corners(slabs, x, z, y1 - 0.5 * way, way)
    return out


def props_inside(space, near):
    """Support beads that run through the drawn bore itself."""
    found = set()
    for a, b, rows in near:
        k = (space.axes[2] > a) & (space.axes[2] < b)
        ids = (space.nearest[:, :, k] >= 0).any(2).ravel()
        for r in rows if ids.any() else ():
            if r[0].startswith("Support") and contains_xy(LineString(r[4]).buffer(r[1] / 2), *space.xy[ids].T).any():
                found.add(r[0])
    return sorted(found)


def one_plate(name, folder, saved):
    txt, meshes, origin = slice_plate(name, folder, saved)
    runs, ratio = tp.beads(txt)
    settings = {k: slicer.value(txt, k) for k in (
        "layer_height", "wall_generator", "wall_loops", "outer_wall_line_width", "enable_support", "xy_hole_compensation",
        "filament_flow_ratio", "filament_shrink", "bridge_flow", "elefant_foot_compensation")}
    info = {"project": origin, "beads": len(runs), "settings": settings,
            "plastic_over_slicer_width": [round(float(v), 3) for v in np.percentile(ratio, [5, 50, 95])]}
    return tp.Plate(runs), meshes, info


def analyse(names, saved, pool, folder):
    """Slice and measure. Returns one row per passage and one per plate."""
    sliced = {n: pool.submit(one_plate, n, folder, saved) for n in names}
    every, manifest = passages()
    waiting, plates = [], {}
    for name in names:
        plate, meshes, plates[name] = sliced[name].result()
        shifts = {}
        for q in (q for q in every if q.plate == name):
            info = manifest["parts"][q.part]
            stl = PERSONAL / info["stl"]
            if q.part not in shifts:
                shifts[q.part] = on_bed(meshes[stl.stem], stl)
            place = lambda p: apply(np.linalg.inv(np.array(info["print_to_hand"])), p) + shifts[q.part]
            path = place(q.path)
            box = path.min(0) - q.bore / 2, path.max(0) + q.bore / 2
            marks = {k: place(p) for k, p in q.floor.items()}
            waiting.append(pool.submit(measure, (q, path, marks, plate.near(box), meshes[stl.stem])))
    return [w.result() for w in waiting], plates


def verdict(r):
    """What the toolpath alone can say. Not a promise about a printed part."""
    if r["support_inside"] or r["fits_sliced_mm"] < r["holds_mm"]:
        return "blocked" if r["support_inside"] or r["fits_sliced_mm"] < 0.1 else "too tight as sliced"
    return "open" if r["fits_bad_print_mm"] >= r["holds_mm"] else "open, no reserve"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--plates", type=Path, default=kobra.PLATES)
    ap.add_argument("names", nargs="*", default=PLATES)
    args = ap.parse_args()
    names = args.names or PLATES
    with tempfile.TemporaryDirectory(prefix="passage_") as tmp, ProcessPoolExecutor(10) as pool:
        rows, plates = analyse(names, args.plates, pool, Path(tmp))
    for r in rows:
        r["verdict"] = verdict(r)
        middle, hung, gone = r["bead_middle_over_air"], r["bead_90pct_over_air"], r["largest_lost_patch"]
        print(f"{r['passage']:40s}{r['lies']:8s}holds {r['holds_mm']:.2f} layers {r['fits_drawing_in_layers_mm']:.2f} sliced {r['fits_sliced_mm']:.2f} "
              f"bad {r['fits_bad_print_mm']:.2f} | air {middle['mm']} ({middle['share_on_plastic']}) {hung['mm']} {hung['bead']} | lost {gone['thick_mm']} x {gone['area_mm2']} z{gone['z_mm']} | "
              f"{r.get('wall_under_bore_mm', '')} {r.get('lip_turn_per_layer_corner_deg', '')} {r['verdict']} {r['support_inside'] or ''}")
    print(json.dumps(plates))
    if set(names) == set(PLATES):
        stls = sorted({info["stl"] for info in json.loads((ASM / "hand_10.json").read_text())["parts"].values() if "stl" in info})
        report = {
            "status": "sliced only, nothing printed or threaded",
            "assumed_bad_print_mm": {"walls_thicker_each_side": SIDE, "ceilings_lower": SAG},
            "voxel_mm": tp.CELL, "plates": plates,
            "stl_sha256_16": {Path(s).stem: hashlib.sha256((PERSONAL / s).read_bytes()).hexdigest()[:16] for s in stls},
            "passages": rows,
        }
        (HERE / "report.json").write_text(json.dumps(report, indent=1) + "\n")


if __name__ == "__main__":
    main()
