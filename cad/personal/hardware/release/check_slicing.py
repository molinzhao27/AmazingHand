"""Slice one module with the hand's own Kobra X PETG settings (../../printing/check_slicing.py). G-code is thrown away.

python check_slicing.py    writes slicing.json, needs Anycubic Slicer Next in /Applications
"""

import importlib.util
import json
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("hand_slicing", HERE.parents[1] / "printing/check_slicing.py")
hand = importlib.util.module_from_spec(spec)
spec.loader.exec_module(hand)

SHUTTLES = ["hand_body", "hand_cap", "drive_body", "drive_cap"]
JOBS = {"shuttles_first": SHUTTLES, "one_module": ["base", "lid", "seat", *SHUTTLES]}

if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp, ThreadPoolExecutor(2) as pool:
        def run(kv):
            paths = [HERE / f"stl/{n}.stl" for n in kv[1]]
            if "seat" in kv[1]:
                p = Path(tmp) / "seat_b.stl"
                p.write_bytes((HERE / "stl/seat.stl").read_bytes())
                paths.append(p)
            return hand.job(kv[0], paths, False, Path(tmp), False)
        rows = dict(zip(JOBS, pool.map(run, JOBS.items())))
    keep = ("parts", "time", "grams_total", "slicer_warnings", "overhangs_reaching_2mm_or_starting_in_air", "checks")
    out = {"settings": hand.SETTINGS | {"printer": hand.MACHINE.stem, "filament": hand.FILAMENT.stem},
           "jobs": {n: {k: r[k] for k in keep} for n, r in rows.items()}}
    (HERE / "slicing.json").write_text(json.dumps(out, indent=1, default=str) + "\n")
    for n, r in rows.items():
        print(n, r["time"], r["grams_total"], "g", r["slicer_warnings"], [k for k, v in r["checks"].items() if not v] or "all checks pass")
        print("  overhangs", json.dumps(r["overhangs_reaching_2mm_or_starting_in_air"], default=str)[:900])
