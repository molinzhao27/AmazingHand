"""Do the three delivered hand plates leave every line route open, with whole walls round them?

    cd cad/personal && python -m hardware.grip.channel_check.audit     # macOS, Anycubic Slicer Next, about 1 min

Slices ../kit/plates/*.3mf again exactly as saved (no network, empty settings folder), turns every bead back
into plastic with ../../passage and measures all routes of the fourteen lines and the elastics. Then it looks at
the wall round each route and at every thin drawn wall of all 22 parts. Writes report.json only. G-code stays in
a temporary folder here that is removed. Lengths in mm.
"""

import argparse
import hashlib
import json
import os
import re
import shutil
import tempfile
import zipfile
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from contextlib import contextmanager
from pathlib import Path

import numpy as np
import shapely
import trimesh
from scipy.spatial import cKDTree
from shapely import LineString, Point, contains_xy, make_valid, maximum_inscribed_circle
from shapely.ops import unary_union

from hardware.assist import cad as acad
from hardware.assist.geometry import BORE, FINGERS, HEEL, LIP_RHO, PORTS, STOP_Y, Assist
from hardware.frames import LINKS, Kinematics
from hardware.grip.distal import slicing as tip
from hardware.passage import check as passage
from hardware.passage import toolpath as tp
from printing import check_slicing as slicer
from rig import apply

HERE = Path(__file__).resolve().parent
GRIP = HERE.parent
KIT = GRIP / "kit"
PLATES = ("links", "carriers", "palm_14")
LINE, CORD, SHEATH = passage.LINE, passage.CORD, acad.SHEATH_OD
RUN_D = 1.2  # room looked at round a line crossing open space
LIP = 1.0  # left off both ends of a run, where the line lies on the rounded lip by design
THIN = 0.62  # drawn walls below this are looked at one by one, as in first_print
SKIP = 0.05  # a bead edge this far inside the drawing still counts as covering it
SEAM = 0.06  # two beads up to twice this apart count as touching, as in passage/toolpath.py floor()
WALL = 1.2  # how far out the wall round a route is followed


@contextmanager
def scratch():
    """Private folder inside this checkout, also for the slicer's own temporary files."""
    old = os.environ.get("TMPDIR")
    with tempfile.TemporaryDirectory(prefix="scratch_", dir=HERE) as t:
        os.environ["TMPDIR"] = t
        try:
            yield Path(t)
        finally:
            os.environ.pop("TMPDIR") if old is None else os.environ.update(TMPDIR=old)


def kit_parts():
    """The printed parts on the three plates, by their name in the assembly."""
    return {n: p for n, p in json.loads((KIT / "parts.json").read_text())["parts"].items() if p.get("plate")}


# ---------------------------------------------------------------- routes, hand frame at rest
def assist_link(a, n):
    """Assist holes of a proximal link in its straight frame. Follows assist/cad.py link_tools()."""
    k = a.at[n]
    s, z = k.side, -k.lip_z
    cy, cz = k.lip_centre
    end = np.array([s * k.knot[0], k.knot[1], z])
    w, r = np.radians(np.linspace(0, 90, 30)), LIP_RHO + BORE
    bend = np.column_stack([np.full(30, s * k.lip_u), cy - r * np.cos(w), cz + r * np.sin(w)])
    v = (end - bend[-1]) / np.linalg.norm(end - bend[-1])
    tail, out = np.array([s * 3.7, k.knot[1] + acad.POCKET_L, z]), np.array([s * 0.6, 0.8, 0])
    yield "assist line, over the lip to the knot", np.vstack([bend, [end + v * 0.5]])
    yield "assist line, tail hole", np.array([tail - out * 0.5, tail + out * 8])


def turned(c, inward, way):
    """Middle of assist/cad.py _turned_entry(), from outside to the straight hole."""
    inward, way = (np.asarray(v, float) / np.linalg.norm(v) for v in (inward, way))
    out = way @ -inward
    angle = np.degrees(np.arccos(out)) + acad.MARGIN
    return passage.arc(c, inward, way + inward * out, BORE, acad.RHO, angle, acad.RHO * np.sin(np.radians(angle)))[::-1]


def assist_palm(a, n):
    rear, front = a.eye(n)
    px, pz = PORTS[n]
    port = np.array([px, HEEL, pz])
    along = (front - rear) / np.linalg.norm(front - rear)
    yield "assist eyelet", LINE, 2 * BORE, np.vstack([turned(rear, along, port - rear), [front + along * 0.4]])
    yield "assist heel port", LINE, 2 * BORE, np.vstack([turned(port, [0, -1, 0], rear - port), [[px, STOP_Y - 0.6, pz]]])
    yield "assist sheath seat", SHEATH, acad.SEAT_D, np.array([[px, acad.SHELF_Y - 1.0, pz], [px, STOP_Y - SHEATH / 2 - 0.15, pz]])


def runs(a):
    """Straight free runs over the palm, heel to knuckle. New ties, eyelets and the thumb seat must stay out of them."""
    guides = json.loads((passage.ASM / "hand_10.json").read_text())["approach"]["guides"]
    lines = {k.replace("_", " "): np.array(row["path_mm"][-2:], float) for k, row in guides.items()}
    lines |= {f"{n} assist": np.array([[PORTS[n][0], HEEL, PORTS[n][1]], a.eye(n)[0]]) for n in FINGERS}
    for key, (p, q) in lines.items():
        way = (q - p) / np.linalg.norm(q - p)
        yield key, np.array([p + LIP * way, q - LIP * way])


def routes():
    """[(part, Passage, kind)], kind is tunnel or open run."""
    a, h = Assist(), Kinematics()
    out = [(q.part, q, "tunnel") for q in passage.passages()[0] if q.part not in {f"{n}_distal" for n in FINGERS}]
    out += [(q.part, q, "tunnel") for n in FINGERS for q in tip.tunnels(n)]
    row = lambda name, part, holds, bore, p: passage.Passage(name, "", part, holds, bore, np.asarray(p, float))
    for n in FINGERS:
        frame = h.neutral[LINKS[n][0]]
        out += [(f"{n}_proximal", row(f"{n} proximal {w}", f"{n}_proximal", LINE, 2 * BORE, apply(frame, p)), "tunnel")
                for w, p in assist_link(a, n)]
        out += [("palm_10", row(f"{n} {w}", "palm_10", *v), "tunnel") for w, *v in assist_palm(a, n)]
    out += [("palm_10", row(f"open run, {w}", "palm_10", LINE, RUN_D, p), "open run") for w, p in runs(a)]
    return out


# ---------------------------------------------------------------- plates as saved
def project_meshes(path):
    """Solid parts of a project where they stand on the bed. Support blockers share a file with their part, so
    passage.project_meshes() would mix them into the palm."""
    out = {}
    with zipfile.ZipFile(path) as z:
        if any(".gcode" in n for n in z.namelist()):
            raise RuntimeError(f"{path.name} contains G-code")
        config = z.read("Metadata/model_settings.config").decode()
        extra = set(re.findall(r'<part id="(\d+)" subtype="(?!normal_part)', config))
        root = z.read("3D/3dmodel.model").decode()
        for item in re.findall(r'<item [^>]*transform="([^"]+)"', root):
            if not np.allclose(np.array(item.split(), float), np.eye(4)[:, :3].ravel(), rtol=0, atol=1e-7):
                raise RuntimeError("the plate was rearranged; update project_meshes")
        for file, oid, t in re.findall(r'<component p:path="/([^"]+)" objectid="(\d+)"[^>]*transform="([^"]+)"', root):
            name = re.search(r"([^/]+)\.stl_\d+\.model$", file)[1]
            text = re.search(rf'<object id="{oid}".*?</object>', z.read(file).decode(), re.S)[0]
            if oid in extra and name in out:
                continue
            t = np.array(t.split(), float).reshape(4, 3)
            v = np.array(re.findall(r'<vertex x="([^"]+)" y="([^"]+)" z="([^"]+)"', text), float)
            f = np.array(re.findall(r'<triangle v1="(\d+)" v2="(\d+)" v3="(\d+)"', text), int)
            out[name] = trimesh.Trimesh(v @ t[:3] + t[3], f, process=False)
    return out


def slice_saved(name, root, project=None, reference=None):
    """Beads and settings of a delivered project, or of another version of it for the blocked control."""
    folder = root / name
    folder.mkdir()
    shutil.copy(project or KIT / "plates" / f"{name}.3mf", folder / "project.3mf")
    txt = slicer.run_slicer(folder, [str(folder / "project.3mf")])
    want = reference if reference is not None else json.loads((KIT / "plates" / f"{name}.json").read_text())
    used = {k: slicer.value(txt, k) for k in want["settings_in_gcode"]}
    grams = float(slicer.value(txt, "filament used [g]"))
    if used != want["settings_in_gcode"] or project is None and abs(grams - want["grams_total"]) > 0.02 * grams:
        raise RuntimeError(f"{name}: slices differently from its report")
    rows, _ = tp.beads(txt)
    return rows, {"grams": grams, "beads": len(rows), "layers": len({r[3] for r in rows}),
                  "time": slicer.value(txt, "estimated printing time (normal mode)"),
                  "wall_loops": used["wall_loops"], "supports": used["enable_support"] == "1"}


def by_layer(near):
    """One entry per printed layer. Bridges can have another bead height than the walls beside them."""
    out = {}
    for a, b, rows in near:
        out.setdefault(round(b, 3), []).extend(rows)
    tops = sorted(out)
    return [(a, b, out[b]) for a, b in zip([0.0, *tops], tops)]


def solid(near):
    """Beads of the part itself. Support comes off."""
    return [(a, b, [r for r in rows if not r[0].startswith("Support")]) for a, b, rows in near]


# ---------------------------------------------------------------- wall round one route
def sample(slabs, points):
    """Is each point (N, 3) in plastic?"""
    out = np.zeros(len(points), bool)
    for a, b, area in slabs:
        k = np.flatnonzero((points[:, 2] > a) & (points[:, 2] <= b))
        if len(k) and not area.is_empty:
            out[k] |= contains_xy(area, *points[k, :2].T)  # slabs overlap where one layer has beads of two heights
    return out


def ring(path, bore, slabs, drawn, step=0.25, angles=24, cell=0.04):
    """Wall round the enclosed part of a route, along rays square to it. None if it is never enclosed.

    Mouths, open slots and lips are left out: there the wall tapers to nothing by design. `through` counts rays that
    cross a drawn wall without meeting a bead.
    """
    p, s = tp.polylines(path, step)
    way = np.gradient(p, axis=0)
    way /= np.linalg.norm(way, axis=1)[:, None]
    side = np.cross(way, [0, 0, 1.0])
    flat = np.linalg.norm(side, axis=1) < 1e-3
    side[flat] = np.cross(way[flat], [1.0, 0, 0])
    side /= np.linalg.norm(side, axis=1)[:, None]
    up = np.cross(side, way)
    w = np.radians(np.arange(angles) * 360 / angles)
    ray = np.cos(w)[None, :, None] * side[:, None] + np.sin(w)[None, :, None] * up[:, None]
    r = np.arange(bore / 2 - 0.15, bore / 2 + WALL + 0.3, cell)
    pts = p[:, None, None] + ray[:, :, None] * r[None, None, :, None]
    want, have = (sample(q, pts.reshape(-1, 3)).reshape(pts.shape[:3]) for q in (drawn, slabs))
    # The wall starts behind the last layer step of the bore itself, or a ray counts one step as a 0.16 mm wall
    lip = r < bore / 2 + 0.25
    begin = lip.sum() - np.argmax(~want[..., lip][..., ::-1], 2)
    hit = want[..., lip.sum()] & (begin <= lip.sum()) & (~want[..., lip]).any(2)
    closed = hit.all(1)
    closed = closed & np.r_[True, closed[:-1]] & np.r_[closed[1:], True]  # one station in from each mouth
    if not closed.any():
        return None
    after = np.arange(len(r)) >= begin[..., None]
    gap = ~want & after
    stop = np.where(gap.any(2), np.argmax(gap, 2), len(r))
    inside = after & (np.arange(len(r)) < stop[..., None])
    thick = np.where(closed[:, None], inside.sum(2) * cell, np.inf)
    real = np.where(closed[:, None], (inside & have).sum(2) * cell, np.inf)
    i = np.unravel_index(np.argmin(thick), thick.shape)
    j = np.unravel_index(np.argmin(real), real.shape)
    through = closed[:, None] & gap.any(2) & (real < 0.1)
    return {"enclosed_mm": round(float(closed.sum() * step), 1), "drawn_min": round(float(thick[i]), 2), "beads_min": round(float(real[j]), 2),
            "drawn_there": round(float(thick[j]), 2), "at_mm": round(float(s[j[0]]), 1), "print_z": round(float(p[j[0], 2]), 2),
            "rays_through": int(through.sum())}


def room(path, slabs, most=RUN_D):
    """Thickest line, up to `most`, that lies dead straight along an open run without touching plastic."""
    p, s = tp.polylines(path)
    free, where = np.full(len(p), most / 2), shapely.points(p[:, :2])
    for a, b, area in slabs:
        dz = np.maximum(np.maximum(a - p[:, 2], p[:, 2] - b), 0)
        k = dz < most / 2
        if k.any() and not area.is_empty:
            free[k] = np.minimum(free[k], np.hypot(shapely.distance(area, where[k]), dz[k]))
    return round(2 * float(free.min()), 2), round(float(s[np.argmin(free)]), 1), round(float(s[-1]), 1)


def one_route(job):
    part, q, kind, path, marks, near, around, mesh = job
    if kind == "open run":  # support out here is meant to be pulled off
        body, every = tp.plastic(solid(near)), tp.plastic(near)
        size, at, long = room(path, body)
        worse = [(a - passage.SAG, b, area.buffer(passage.SIDE)) for a, b, area in body]
        row = {"part": part, "kind": kind, "passage": q.name, "holds_mm": q.holds, "fits_sliced_mm": size,
               "fits_bad_print_mm": room(path, worse)[0], "tightest_at_mm": at, "length_mm": long, "support_inside": [],
               "support_to_remove": room(path, every)[0] < q.holds}
    else:
        row = {"part": part, "kind": kind} | passage.measure((q, path, marks, near, mesh))
        row.pop("plate")
        body = [(a, b, area.buffer(SEAM)) for a, b, area in tp.plastic(solid(around))]
        row["round_it"] = ring(path, q.bore, body, passage.drawn_layers(mesh, [(a, b) for a, b, _ in body]))
    row["verdict"] = passage.verdict(row)
    return row


# ---------------------------------------------------------------- thin walls anywhere
def polygons(g):
    return [p for p in getattr(g, "geoms", [g]) if p.geom_type == "Polygon" and not p.is_empty]


def thin_patches(want):
    """(polygon, form) where a drawn layer is narrower than THIN.

    web: joined to thicker plastic at two or more places. fin: joined once and reaching over 1 mm.
    loose: a whole island this thin. corner: the pointed rest of an ordinary corner, no wall.
    """
    core = want.buffer(-THIN / 2)
    wide = core.buffer(THIN / 2 + 0.02)
    for g in polygons(make_valid(want.difference(wide))):
        if g.area < 0.05:
            continue
        touch = g.boundary.intersection(wide.buffer(0.01))
        touch = unary_union([touch.buffer(0.03)])
        n = len(polygons(touch))
        if n >= 2:
            form = "web"
        elif n == 0:
            form = "loose"
        else:
            form = "fin" if max(wide.distance(Point(c)) for c in g.exterior.coords) > 1.0 else "corner"
        yield g, form


def width(g):
    """Largest inscribed circle of a patch."""
    return 2 * maximum_inscribed_circle(g, tolerance=0.02).length


def part_layers(job):
    """Thin patches of some layers of one part."""
    part, near, mesh = job
    near, out, corners = solid(near), [], 0
    for (_, hi, rows), (_, _, beads), (_, _, want) in zip(near, tp.plastic(near), passage.drawn_layers(mesh, [(a, b) for a, b, _ in near]), strict=True):
        for g, form in thin_patches(want) if not want.is_empty else ():
            if form == "corner":
                corners += 1
                continue
            seen = g.buffer(-SKIP)
            gone = seen.difference(beads)
            across = sum(LineString(r[4]).buffer(r[1] / 2).intersection(g).area > 0.25 * g.area for r in rows
                         if (np.min(r[4], 0) < np.add(g.bounds[2:], 0.5)).all() and (np.max(r[4], 0) > np.subtract(g.bounds[:2], 0.5)).all())
            hole = max((width(p) for p in polygons(gone)), default=0.0)
            out.append({"z": round(hi, 3), "form": form, "poly": g, "thick": width(g), "bare": gone.area,
                        "covered": 1 - gone.area / max(seen.area, 1e-9), "beads": across, "hole": hole})
    return part, out, corners


def features(patches, layer=slicer.LAYER):
    """Join patches that stand on each other into walls."""
    patches = sorted(patches, key=lambda p: p["z"])
    home = list(range(len(patches)))

    def top(i):
        while home[i] != i:
            i = home[i]
        return i

    for i, p in enumerate(patches):
        for j in range(i - 1, -1, -1):
            if p["z"] - patches[j]["z"] > layer * 1.5:
                break
            if patches[j]["z"] < p["z"] and p["poly"].distance(patches[j]["poly"]) < 0.1:
                home[top(i)] = top(j)
    groups = {}
    for i, p in enumerate(patches):
        groups.setdefault(top(i), []).append(p)
    return list(groups.values())


def wall(group, lines):
    """One thin wall in numbers, with the routes it stands beside. lines: name -> (points in print frame, bore radius)."""
    zs = sorted({p["z"] for p in group})
    area = sum(p["poly"].area for p in group)
    near = {}
    for p in group:
        edge = np.array(p["poly"].segmentize(0.3).exterior.coords)[:, :2]
        q = np.c_[edge, np.full(len(edge), p["z"] - slicer.LAYER / 2)]
        for name, (tree, r) in lines.items():
            d = tree.query(q)[0].min() - r
            if d < 0.35:
                near[name] = min(d, near.get(name, 9))
    worst = min(group, key=lambda p: p["covered"])
    return {"form": Counter(p["form"] for p in group).most_common(1)[0][0], "layers": len(zs), "print_z": [zs[0], zs[-1]],
            "at_xy": np.round(worst["poly"].centroid.coords[0], 2).tolist(), "volume_mm3": round(area * slicer.LAYER, 2),
            "drawn_mm": [round(min(p["thick"] for p in group), 2), round(max(p["thick"] for p in group), 2)],
            "covered": round(1 - sum(p["bare"] for p in group) / area, 2), "worst_layer": round(worst["covered"], 2),
            "bare_layers": sum(p["covered"] < 0.5 for p in group), "widest_bare_mm": round(max(p["hole"] for p in group), 2),
            "single_bead_layers": sum(p["beads"] <= 1 for p in group), "beside": sorted(near, key=near.get)}


def judge(w):
    """step: one or two layers, the edge of a sloping skin. whole: beads cover it. sliver: drawn thinner than half a
    bead, so no print can follow it. gaps: beads stand in it but leave strips narrower than a bead. missing: a finding."""
    if w["layers"] <= 2:
        return "step"
    if w["drawn_mm"][1] < 0.21:
        return "sliver"
    if w["covered"] >= 0.95:
        return "whole"
    return "gaps" if w["covered"] >= 0.7 and w["widest_bare_mm"] < 0.42 else "missing"


# ---------------------------------------------------------------- all together
def measure_all(root, pool, *, projects=None, assignment=None):
    """Allow the exact staged build to use its own plate and part assignments."""
    parts = kit_parts()
    if assignment:
        for name, plate in assignment.items():
            parts[name]["plate"] = plate
    sources = projects or {n: (None, None) for n in PLATES}
    if set(sources) != {p["plate"] for p in parts.values()}:
        raise ValueError("missing or unused job")
    sliced = {n: pool.submit(slice_saved, n, root, path, ref) for n, (path, ref) in sources.items()}
    meshes = {n: project_meshes(path or KIT / "plates" / f"{n}.3mf") for n, (path, _) in sources.items()}
    beads, info = {}, {}
    for n, (_, ref) in sources.items():
        rows, info[n] = sliced[n].result()
        if ref and abs(info[n]["grams"] - ref["grams_total"]) > 0.02 * info[n]["grams"]:
            raise RuntimeError(f"{n}: staged plate slices differently from its report")
        beads[n] = tp.Plate(rows)
    place, back, body = {}, {}, {}
    for name, p in parts.items():
        stl = GRIP / p["part_stl"]
        body[name] = meshes[p["plate"]][stl.stem]
        shift = passage.on_bed(body[name], stl)
        M = np.linalg.inv(np.array(p["print_to_hand"]))
        place[name] = lambda q, M=M, shift=shift: apply(M, np.asarray(q, float)) + shift
        back[name] = lambda q, M=np.linalg.inv(M), shift=shift: apply(M, np.asarray(q, float) - shift)
    todo, lines = [], {n: {} for n in parts}
    for part, q, kind in routes():
        path, r = place[part](q.path), q.bore / 2
        marks = {k: place[part](p) for k, p in q.floor.items()}
        plate, far = beads[parts[part]["plate"]], r + WALL + 0.4
        near = plate.near((path.min(0) - r, path.max(0) + r))
        around = plate.near((path.min(0) - far, path.max(0) + far), reach=0.5)  # with the floor below and the roof above
        todo.append(pool.submit(one_route, (part, q, kind, path, marks, near, around, body[part])))
        if kind == "tunnel":
            lines[part][q.name] = cKDTree(tp.polylines(path)[0]), r
    layers = []
    for name, p in parts.items():
        near = beads[p["plate"]].near(body[name].bounds, reach=0.5)
        near = [n for n in by_layer(near) if n[0] < body[name].bounds[1, 2]]
        layers += [pool.submit(part_layers, (name, near[i:i + 60], body[name])) for i in range(0, len(near), 60)]
    rows = [t.result() for t in todo]
    patches, corners = {n: [] for n in parts}, Counter()
    for t in layers:
        name, found, c = t.result()
        patches[name] += found
        corners[name] += c
    walls = {}
    for name in parts:
        walls[name] = [wall(g, lines[name]) for g in features(patches[name])]
        for w in walls[name]:
            w["verdict"] = judge(w)
            w["at_hand"] = np.round(back[name]([*w.pop("at_xy"), np.mean(w["print_z"])]), 1).tolist()
    return info, rows, walls, corners


def problems(rows, walls):
    """What has to be fixed before printing."""
    out = [f"{r['part']}: {r['passage']}: {r['verdict']}" for r in rows if not r["verdict"].startswith("open")]
    out += [f"{r['part']}: {r['passage']}: a wall round it has no bead" for r in rows if (r.get("round_it") or {}).get("rays_through", 0) >= 3]
    return out + [f"{n}: thin wall missing at {w['at_hand']}" for n, ws in walls.items() for w in ws if w["verdict"] == "missing"]


def digests():
    files = [KIT / "plates" / f"{n}.3mf" for n in PLATES] + [GRIP / p["part_stl"] for p in kit_parts().values()]
    return {str(f.relative_to(GRIP)): hashlib.sha256(f.read_bytes()).hexdigest()[:16] for f in files}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--workers", type=int, default=12)
    args = ap.parse_args()
    with scratch() as root, ProcessPoolExecutor(args.workers) as pool:
        info, rows, walls, corners = measure_all(root, pool)
    bad = problems(rows, walls)
    kinds = {n: dict(Counter(w["verdict"] for w in ws)) | {"corner": corners[n]} for n, ws in walls.items()}
    keep = [{"part": n} | w for n, ws in walls.items() for w in ws if w["verdict"] != "step"]
    report = {
        "status": "Sliced only. Nothing printed, threaded or pulled.", "problems": bad,
        "bad_print_mm": {"walls_thicker_each_side": passage.SIDE, "ceilings_lower": passage.SAG},
        "inputs_sha256_16": digests(), "plates": info, "thin_wall_kinds": kinds, "routes": rows, "thin_walls": keep}
    # One row per line keeps the file short and its changes readable
    text = (json.dumps(v) if not isinstance(v, list) or not v else "[\n  " + ",\n  ".join(map(json.dumps, v)) + "\n ]" for v in report.values())
    (HERE / "report.json").write_text("{\n" + ",\n".join(f' "{k}": {v}' for k, v in zip(report, text)) + "\n}\n")
    for r in rows:
        print(f"{r['part']:16s}{r['passage']:54s}holds {r['holds_mm']} sliced {r['fits_sliced_mm']:.2f} bad {r['fits_bad_print_mm']:.2f} "
              f"{r['verdict']}{' (support to pull off)' if r.get('support_to_remove') else ''}")
    for n, k in kinds.items():
        print(n, k)
    print("\n".join(["PROBLEMS", *bad]) if bad else "No blocked route and no missing wall.")
    raise SystemExit(bool(bad))


if __name__ == "__main__":
    main()
