"""Slice the four links for the Kobra X and push a line through the sliced tunnels.

From cad/personal:  python -m hardware.grip.distal.slicing     # macOS, Anycubic Slicer Next
Same PETG settings and passage test as the hand. Writes plate.3mf (no G-code) and slicing.json.
"""

import hashlib
import json
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from digits import digit
from hardware.frames import LINKS, write
from hardware.passage import check as passage
from hardware.passage import toolpath as tp
from printing import check_slicing as slicer
from rig import apply

from . import route


def tunnels(n):
    """Bend tunnel straight and over the lip, and the elastic's, in the hand frame."""
    h = route.kin()
    d, put = route.dims(h, n), lambda p: apply(h.neutral[LINKS[n][2]], np.asarray(p, float))
    z, y0, end = -route.LINE_Z, route.mouth_y(), route.pocket_y(d)
    lip = passage.arc([0, y0, z], [0, 1, 0], [0, 0, -1], route.BORE_D / 2, route.RHO, route.ARC, route.lip_depth())[::-1]
    row = lambda what, holds, bore, p: passage.Passage(f"{n} {what}", "distals", f"{n}_distal", holds, bore, put(p))
    yield row("bend line, straight", passage.LINE, route.BORE_D, [[0, y0 - 0.3, z], [0, end + 0.8, z]])
    tip = row("bend line, over the lip", passage.LINE, route.BORE_D, np.vstack([lip, [[0, end + 0.8, z]]]))
    tip.floor = {"tongue": tip.path[len(lip) - 1], "end": put([0, end - 0.2, z])}
    yield tip
    r = d.line_r[2]
    yield row("elastic", passage.CORD, digit.CHANNEL_D, [[0, 0, r], [0, digit._clamp(d, 2)[0] - d.piv[2] + 1.0, r]])


def main():
    info = json.loads((route.HERE / "parts.json").read_text())["parts"]
    files = [route.HERE / info[f"{n}_distal"]["print_stl"] for n in route.FINGERS]
    with tempfile.TemporaryDirectory(prefix="distals_") as tmp, ProcessPoolExecutor(2) as pool:
        root = Path(tmp)
        plate = slicer.job("distals", files, False, root, False)
        clean = root / "distals/clean.3mf"
        (gcode,) = (root / "distals/again").glob("plate_*.gcode")
        beads = tp.Plate(tp.beads(gcode.read_text(errors="ignore"))[0])
        meshes = passage.project_meshes(clean)
        jobs = []
        for n in route.FINGERS:
            stl = route.HERE / info[f"{n}_distal"]["print_stl"]
            shift = passage.on_bed(meshes[stl.stem], stl)
            move = np.linalg.inv(np.array(info[f"{n}_distal"]["print_to_hand"]))
            place = lambda p: apply(move, p) + shift
            for q in tunnels(n):
                path = place(q.path)
                box = path.min(0) - q.bore / 2, path.max(0) + q.bore / 2
                jobs.append((q, path, {k: place(p) for k, p in q.floor.items()}, beads.near(box), meshes[stl.stem]))
        rows = list(pool.map(passage.measure, jobs))
        (route.HERE / "plate.3mf").write_bytes(clean.read_bytes())
    for r in rows:
        r["verdict"] = passage.verdict(r)
        print(r["passage"], r["fits_sliced_mm"], r["fits_bad_print_mm"], r.get("lip_turn_per_layer_corner_deg"), r.get("wall_under_bore_mm"), r["verdict"])
    ok = all(plate["checks"].values()) and all(r["verdict"].startswith("open") for r in rows)
    write(route.HERE / "slicing.json", {
        "status": "Sliced only. Nothing printed or threaded.", "all_checks_pass": ok,
        "print_stl_sha256_16": {f.stem: hashlib.sha256(f.read_bytes()).hexdigest()[:16] for f in files},
        "bad_print_mm": {"walls_thicker_each_side": passage.SIDE, "ceilings_lower": passage.SAG},
        "plate": plate, "passages": rows})
    print(plate["time"], plate["grams_total"], [k for k, v in plate["checks"].items() if not v], plate["overhangs_reaching_2mm_or_starting_in_air"], plate["slicer_warnings"])
    if not ok:
        raise SystemExit("SLICE CHECK FAILED")


if __name__ == "__main__":
    main()
