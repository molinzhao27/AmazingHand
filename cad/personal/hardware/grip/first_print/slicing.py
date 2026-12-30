"""Slice both plates for the Kobra X offline and push lines through every sliced tunnel.

    python -m hardware.grip.first_print.slicing      # about 1 min, macOS and Anycubic Slicer Next

Uses the hand's own settings (printing/check_slicing.py) and its passage test. The slicer has no
network and an empty settings folder. G-code never leaves a temporary folder. Writes plates/*.3mf and slicing.json.
"""

import json
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from shapely import LineString, box

from hardware.assist import cad as acad
from hardware.assist.geometry import BORE, HEEL, LIP_RHO, PORTS, Assist
from hardware.frames import Kinematics, write
from hardware.grip.distal import slicing as tip
from hardware.passage import check as passage
from hardware.passage import toolpath as tp
from hardware.trials import trials as t
from printing import check_slicing as slicer
from rig import apply

from . import build as b

HERE = b.HERE
PIN_COUPON = b.PERSONAL / "digits/bench/pin_fit_coupon.stl"
PLATES = {"1_lip_coupon": ("lip_coupon",), "2_index_finger": ("index_foot", *b.LINKS_USED)}
THIN = 0.62  # drawn walls below this are looked at one by one
SKIP = 0.05  # a bead edge this far inside the drawing still counts as covering it


def assist_paths(a):
    """The new holes in the proximal link, in the link's straight frame."""
    k, s = a.at["index"], a.at["index"].side
    u, z = s * k.lip_u, -k.lip_z
    cy, cz = k.lip_centre
    end = np.array([s * k.knot[0], k.knot[1], z])
    w = np.radians(np.linspace(0, 90, 30))
    r = LIP_RHO + BORE
    bend = np.column_stack([np.full(30, u), cy - r * np.cos(w), cz + r * np.sin(w)])
    v = (end - bend[-1]) / np.linalg.norm(end - bend[-1])
    tail = np.array([s * 3.7, k.knot[1] + acad.POCKET_L, z])
    out = np.array([s * 0.6, 0.8, 0])
    yield "assist line, over the lip to the knot", np.vstack([bend, [end + v * 0.5]])
    yield "assist line, tail hole", np.array([tail - out * 0.5, tail + out * 8])


def eyelet_path(a):
    """Rounded entry and hole under the knuckle, in the hand frame."""
    rear, front = a.eye("index")
    px, pz = PORTS["index"]
    along = (front - rear) / np.linalg.norm(front - rear)
    way = np.array([px, HEEL, pz]) - rear
    way /= np.linalg.norm(way)
    out = way @ -along
    angle = np.degrees(np.arccos(out)) + acad.MARGIN
    lip = passage.arc(rear, along, way + along * out, BORE, acad.RHO, angle, acad.RHO * np.sin(np.radians(angle)))[::-1]
    return np.vstack([lip, [front + along * 0.4]])


def tunnels():
    """(part, Passage in the hand frame) for every line hole of the trial."""
    a, h = Assist(), Kinematics()
    F = b.link_frame(a)
    row = lambda part, name, holds, bore, p: (part, passage.Passage(name, "", part, holds, bore, np.asarray(p, float)))
    for q in passage.link_passages(h, "index"):
        if q.part != "index_distal":
            yield q.part, q
    for q in tip.tunnels("index"):
        yield q.part, q
    for q in passage.knuckle_passages(h, "index"):
        yield ("index_foot" if q.part == "palm_10" else q.part), q
    for part in ("lip_coupon", "index_proximal"):
        for name, p in assist_paths(a):
            yield row(part, f"index proximal {name}", passage.LINE, 2 * BORE, apply(F, p))
    # The coupon's own main and return tunnels, cut short by its end face.
    for q in passage.link_passages(h, "index"):
        if q.part == "index_proximal" and "straight" in q.name or q.name == "index proximal return tunnel":
            p = apply(np.linalg.inv(F), q.path)
            stop = p[0] + (p[-1] - p[0]) * (b.COUPON_Y + 0.5 - p[0, 1]) / (p[-1, 1] - p[0, 1])
            yield row("lip_coupon", q.name, q.holds, q.bore, apply(F, [p[0], stop]))
    yield row("index_foot", "index assist eyelet", passage.LINE, 2 * BORE, eyelet_path(a))
    for name, (p, q) in b.lines(assist=a).items():
        d = (q - p) / (q - p)[1]
        ends = [p + d * (y - p[1]) for y in (t.CUT - t.FOOT_T - 0.4, t.CUT + 0.4)]
        yield row("index_foot", f"foot hole, {name}", passage.CORD if name == "return" else passage.LINE, b.BORES[name], ends)


def thin_walls(near, drawn, zone):
    """Drawn walls under THIN in a print-frame box, how much of each is covered, and by which beads."""
    out = []
    for (_, hi, runs), (_, _, beads), (_, _, want) in zip(near, tp.plastic(near), drawn, strict=True):
        thin = want.intersection(zone).difference(want.buffer(-THIN / 2).buffer(THIN / 2 + 0.02))
        for g in getattr(thin, "geoms", [thin]):
            if g.is_empty or g.area < 0.05:
                continue
            gone = g.buffer(-SKIP).difference(beads)
            out.append({"z_mm": round(hi, 2), "area_mm2": round(g.area, 2), "covered": round(1 - gone.area / max(g.buffer(-SKIP).area, 1e-9), 2),
                        "at_mm": np.round(g.centroid.coords[0], 2).tolist(),
                        "bead_widths_mm": [round(r[1], 2) for r in runs if LineString(r[4]).buffer(r[1] / 2).intersection(g).area > 0.25 * g.area]})
    return out


def one_plate(name, root):
    """Slice, slice the cleaned project again, and hand back the beads of that second slice."""
    files = [HERE / "stl" / f"{n}.stl" for n in PLATES[name]] + ([PIN_COUPON] if name[0] == "1" else [])
    job = slicer.job(name, files, False, root, False)
    code, = (root / name / "again").glob("plate_*.gcode")
    runs = tp.beads(code.read_text(errors="ignore"))[0]
    return job, tp.Plate(runs), passage.project_meshes(root / name / "clean.3mf")


def main():
    parts = json.loads((HERE / "manifest.json").read_text())["parts"]
    with tempfile.TemporaryDirectory(prefix="first_print_") as tmp, ProcessPoolExecutor(3) as pool:
        root = Path(tmp)
        sliced = {n: pool.submit(one_plate, n, root) for n in PLATES}
        sliced = {n: s.result() for n, s in sliced.items()}
        home = {p: n for n, ps in PLATES.items() for p in ps}
        place, waiting = {}, []
        for part, plate in home.items():
            shift = passage.on_bed(sliced[plate][2][part], HERE / parts[part]["stl"])
            M = np.linalg.inv(np.array(parts[part]["print_to_hand"]))
            place[part] = lambda p, M=M, shift=shift: apply(M, np.asarray(p, float)) + shift
        for part, q in tunnels():
            _, beads, meshes = sliced[home[part]]
            path = place[part](q.path)
            span = path.min(0) - q.bore / 2, path.max(0) + q.bore / 2
            marks = {k: place[part](p) for k, p in q.floor.items()}
            waiting.append((part, pool.submit(passage.measure, (q, path, marks, beads.near(span), meshes[part]))))
        rows = [{"part": part} | w.result() for part, w in waiting]
        for r in rows:
            r["verdict"] = passage.verdict(r)
        # The 0.5 mm wall sits between the assist slot and the main line's mouth, at the hand end of the link.
        walls, F = {}, b.link_frame(Assist())
        for part in ("lip_coupon", "index_proximal"):
            c = place[part](apply(F, [[-5, 2, -7], [2, 22, 0]]))
            _, beads, meshes = sliced[home[part]]
            near = beads.near((c.min(0), c.max(0)))
            walls[part] = thin_walls(near, passage.drawn_layers(meshes[part], [(x, y) for x, y, _ in near]), box(*c.min(0)[:2], *c.max(0)[:2]))
        ok = all(all(j["checks"].values()) for j, *_ in sliced.values()) and all(r["verdict"].startswith("open") for r in rows)
        (HERE / "plates").mkdir(exist_ok=True)
        for n in PLATES:
            (HERE / "plates" / f"{n}.3mf").write_bytes((root / n / "clean.3mf").read_bytes())
    write(HERE / "slicing.json", {
        "status": "Sliced only. Nothing printed, threaded or pulled.", "all_checks_pass": ok,
        "stl_sha256_16": {n: p["sha256_16"] for n, p in parts.items()},
        "bad_print_mm": {"walls_thicker_each_side": passage.SIDE, "ceilings_lower": passage.SAG},
        "plates": {n: s[0] for n, s in sliced.items()}, "passages": rows, "walls_under_0.62_mm": walls})
    for r in rows:
        print(f"{r['part']:15s}{r['passage']:46s} {r['drawn_bore_mm']} holds {r['holds_mm']} sliced {r['fits_sliced_mm']} bad {r['fits_bad_print_mm']}"
              f" air {r['bead_middle_over_air']['mm']}/{r['bead_90pct_over_air']['mm']} lost {r['largest_lost_patch']} {r['verdict']}")
    for n, (j, *_) in sliced.items():
        print(n, j["time"], j["grams_total"], [k for k, v in j["checks"].items() if not v], j["slicer_warnings"], j["overhangs_reaching_2mm_or_starting_in_air"])
    for n, w in walls.items():
        print(n, *w, sep="\n  ")
    if not ok:
        raise SystemExit("SLICE CHECK FAILED")


if __name__ == "__main__":
    main()
