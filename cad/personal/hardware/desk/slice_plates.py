"""Slice the rack for the Kobra X (0.4 nozzle, PETG) with Anycubic Slicer Next. Writes plates.json and plates/*.3mf (not in git).

Uses the settings, network-off sandbox and overhang check of ../../printing/check_slicing.py. Supports stay off.
"""

import importlib.util
import json
import sys
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import trimesh

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("check_slicing", HERE.parents[1] / "printing/check_slicing.py")
cs = importlib.util.module_from_spec(spec)
spec.loader.exec_module(cs)

PLATES = {  # name: rows of (stem, quarter turns), packed left to right and front to back
    "0_first_fit": [[("cell_frame", 0), ("cell_cover", 0), ("cell_bar", 0)], [("cell_keeper_front", 0), ("cell_keeper_rear", 0), ("spool_flex", 0), ("spool_side", 0), ("slider", 0)]],
    "1_frames": [[("frame_flex", 0)], [("frame_side", 0)]],
    "2_bars_keepers_tray": [[("bar_flex", 0), ("tray", 0)], [("bar_side", 0)], [("keeper_flex_front", 0)], [("keeper_flex_rear", 0)], [("keeper_side_front", 0)], [("keeper_side_rear", 0)]],
    "3_covers": [[("cover_flex", 0)], [("cover_side", 0)]],
    "4_spools_sliders": [[("spool_flex", 0)] * 5, [("spool_side", 0)] * 5, [("slider", 0)] * 10],
}
GAP = 9.0


def place(rows, folder):
    parts, y = [], 0.0
    for row in rows:
        x, deep = 0.0, 0.0
        for stem, _ in row:
            m = trimesh.load(HERE / "stl" / f"{stem}.stl")
            m.apply_translation([x - m.bounds[0, 0], y - m.bounds[0, 1], 0])
            parts.append((stem, m))
            x, deep = x + m.extents[0] + GAP, max(deep, m.extents[1])
        y += deep + GAP
    far = trimesh.util.concatenate([m for _, m in parts]).bounds
    files = []
    for i, (stem, m) in enumerate(parts):
        m.apply_translation([*(cs.BED / 2 - far.mean(0)[:2]), 0])
        files.append(folder / f"{i:02d}_{stem}.stl")
        m.export(files[-1])
    return files, (far[1] - far[0])[:2].round(1).tolist()


def plate(name, rows, root):
    folder = root / name
    (folder / "in").mkdir(parents=True)
    files, size = place(rows, folder / "in")
    proc = json.loads(cs.PROCESS.read_text()) | cs.SETTINGS | {"enable_support": "0"}
    (folder / "process.json").write_text(json.dumps(proc))
    txt = cs.run_slicer(folder, ["--load-settings", f"{cs.MACHINE};{folder / 'process.json'}", "--load-filaments", str(cs.FILAMENT),
                                 "--load-filament-ids", ",".join("1" * len(files)), "--arrange", "0",
                                 "--export-3mf", f"{name}.3mf", *map(str, files)])
    length, support, xy, objects = cs.read_gcode(txt)
    (HERE / "plates").mkdir(exist_ok=True)
    clean = cs.clean_3mf(folder / f"{name}.3mf", HERE / "plates" / f"{name}.3mf")
    out = {"parts": [f.stem[3:] for f in files], "size_mm": size, "time": cs.value(txt, "estimated printing time (normal mode)"),
           "grams": float(cs.value(txt, "filament used [g]")), "supports": bool(support)}
    out["ok"] = (len(objects) == len(files) and not support and xy.min() >= 0 and xy.max() <= cs.BED
                 and not clean["gcode_inside"] and not clean["personal_text_hits"])
    return out


def hangs(stem):
    return cs.overhangs(trimesh.load(HERE / "stl" / f"{stem}.stl"), {})


def main():
    stems = sorted({s for rows in PLATES.values() for row in rows for s, _ in row})
    with tempfile.TemporaryDirectory(prefix="rack_") as tmp, ProcessPoolExecutor(6) as pool:
        runs = {n: pool.submit(plate, n, rows, Path(tmp)) for n, rows in PLATES.items()}
        air = {s: pool.submit(hangs, s) for s in stems}
        plates = {n: r.result() for n, r in runs.items()}
        air = {s: r.result() for s, r in air.items()}
    counts = json.loads((HERE / "rack.json").read_text())
    made = [p for n, v in plates.items() if n[0] != "0" for p in v["parts"]]
    cell = plates["0_first_fit"]["parts"]
    checks = {"plates_ok": all(p["ok"] for p in plates.values()),
              "plates_cover_rack_counts": {s: made.count(s) for s in set(made)} == counts["counts"],
              "first_fit_plate_covers_counts": {s: cell.count(s) for s in set(cell)} == counts["first_fit_counts"],
              "nothing_starts_in_air": not any(o["starts_in_air"] for v in air.values() for o in v)}
    total = sum(cs.seconds(p["time"]) for n, p in plates.items() if n[0] != "0")
    out = {"status": "sliced only, nothing printed", "settings": {**cs.SETTINGS, "enable_support": "0", "filament": "PETG", "printer": cs.MACHINE.stem},
           "checks": checks, "rack_time": f"{total // 3600} h {total % 3600 // 60} min",
           "rack_grams": round(sum(p["grams"] for n, p in plates.items() if n[0] != "0"), 1),
           "plates": plates, "overhangs_reaching_2mm_or_starting_in_air": {k: v for k, v in air.items() if v}}
    (HERE / "plates.json").write_text(json.dumps(out, indent=1) + "\n")
    print(json.dumps(checks), out["rack_time"], out["rack_grams"], "g")
    for n, p in plates.items():
        print(n, len(p["parts"]), p["size_mm"], p["time"], p["grams"], "g", p["ok"])
    for s, v in air.items():
        for o in v:
            print("  ", s, o)
    return not all(checks.values())


if __name__ == "__main__":
    sys.exit(main())
