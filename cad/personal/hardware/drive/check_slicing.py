"""Slice the drive with the hand's own Kobra X PETG settings (../../printing/check_slicing.py). G-code is thrown away.

python check_slicing.py    writes slicing.json, about 1 min, needs Anycubic Slicer Next in /Applications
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

JOBS = {
    "first_print": ["fit_coupon", "spool", "sheath_stop", "test_deck_1ch", "test_cover_1ch", "test_stand_1ch"],
    "bank_plates": ["deck_5ch", "cover_A_curls", "cover_B_splays"],
    "rack_bay": ["rack_bay"],
    "one_spool_one_stop": ["spool", "sheath_stop"],
}

if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp, ThreadPoolExecutor(2) as pool:
        run = lambda kv: hand.job(kv[0], [HERE / f"stl/{n}.stl" for n in kv[1]], False, Path(tmp), False)
        rows = dict(zip(JOBS, pool.map(run, JOBS.items())))
    keep = ("parts", "time", "grams_total", "printed_xy_mm", "slicer_warnings", "overhangs_reaching_2mm_or_starting_in_air", "checks")
    out = {"settings": hand.SETTINGS | {"printer": hand.MACHINE.stem, "filament": hand.FILAMENT.stem},
           "jobs": {n: {k: r[k] for k in keep} for n, r in rows.items()}}
    (HERE / "slicing.json").write_text(json.dumps(out, indent=1, default=str) + "\n")
    for n, r in rows.items():
        print(n, r["time"], r["grams_total"], "g", r["slicer_warnings"], [k for k, v in r["checks"].items() if not v] or "all checks pass")
