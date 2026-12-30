"""Slice the new parts with the hand's own Kobra X PETG settings (../../../printing/check_slicing.py). No network, no printer, G-code is deleted.

    python slicing.py        # slicing.json and plates/*.3mf without G-code. Needs Anycubic Slicer Next in /Applications
"""

import importlib.util
import json
import re
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("hand_slicing", HERE.parents[2] / "printing/check_slicing.py")
hand = importlib.util.module_from_spec(spec)
spec.loader.exec_module(hand)

JOBS = {  # first of each kind. Print these before the rest
    "drive_first": {"small_cradle": 1, "small_guard": 1, "small_drum": 1},
    "spread_lane_first": {"spread_tray": 1, "spread_lid": 1, "spread_cartridge": 1, "spread_cover": 1, "spread_puller": 1, "spread_shuttle": 1,
                          "preload_ring_0p5": 1, "preload_ring_1p0": 1, "preload_ring_2p0": 2, "line_hood": 1},
    "hoods_rest": {"line_hood": 5},
}


def run(item):
    name, want = item
    with tempfile.TemporaryDirectory() as t:
        root, files = Path(t), []
        for part, n in want.items():
            for k in range(n):
                p = root / (part + (f"_{chr(97 + k)}" if n > 1 else "") + ".stl")
                p.write_bytes((HERE / f"stl/{part}.stl").read_bytes())
                files.append(p)
        r = hand.job(name, files, False, root, False)
        if all(r["checks"].values()):
            (HERE / "plates").mkdir(exist_ok=True)
            (HERE / f"plates/{name}.3mf").write_bytes((root / name / "clean.3mf").read_bytes())
    return name, r


if __name__ == "__main__":
    with ThreadPoolExecutor(3) as pool:
        rows = dict(pool.map(run, JOBS.items()))
    keep = ("parts", "time", "grams_total", "grams_brim", "slicer_warnings", "overhangs_reaching_2mm_or_starting_in_air", "checks")
    app = re.search(r"<key>CFBundleShortVersionString</key>\s*<string>([^<]+)", (hand.APP / "Info.plist").read_text())
    out = {"status": "sliced only, nothing printed", "slicer": f"AnycubicSlicerNext {app and app.group(1)}",
           "settings": hand.SETTINGS | {"printer": hand.MACHINE.stem, "filament": hand.FILAMENT.stem}, "jobs": {n: {k: r[k] for k in keep} for n, r in rows.items()}}
    (HERE / "slicing.json").write_text(json.dumps(out, indent=1, default=str) + "\n")
    for n, r in rows.items():
        print(n, r["time"], r["grams_total"], "g", r["slicer_warnings"], [k for k, v in r["checks"].items() if not v] or "all checks pass")
        print("  overhangs", json.dumps(r["overhangs_reaching_2mm_or_starting_in_air"], default=str)[:1200])
    raise SystemExit(not all(all(r["checks"].values()) for r in rows.values()))
