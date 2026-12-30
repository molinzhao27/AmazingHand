"""Slice the gang release with the hand's own Kobra X PETG settings. G-code is thrown away.

From cad/personal:  python -m hardware.relief.check_slicing     writes slicing.json, projects go to plates/ (not in git)
"""

import json
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from printing import check_slicing as hand

HERE = Path(__file__).resolve().parent
JOBS = {"one_lid": ["lid_stop"], "bar_and_rails": ["comb_left", "comb_right", "rail_left", "rail_right", "shoe_left", "shoe_right"]}
KEEP = ("parts", "time", "grams_total", "slicer_warnings", "overhangs_reaching_2mm_or_starting_in_air", "checks")


def main():
    (HERE / "plates").mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp, ThreadPoolExecutor(2) as pool:
        run = lambda kv: hand.job(kv[0], [HERE / f"stl/{n}.stl" for n in kv[1]], False, Path(tmp), False)
        rows = dict(zip(JOBS, pool.map(run, JOBS.items())))
        for n in JOBS:
            (HERE / f"plates/{n}.3mf").write_bytes((Path(tmp) / n / "clean.3mf").read_bytes())
    out = {"settings": hand.SETTINGS | {"printer": hand.MACHINE.stem, "filament": hand.FILAMENT.stem},
           "jobs": {n: {k: q[k] for k in KEEP} for n, q in rows.items()}}
    (HERE / "slicing.json").write_text(json.dumps(out, indent=1, default=str) + "\n")
    for n, q in rows.items():
        print(n, q["time"], q["grams_total"], "g", q["slicer_warnings"], [k for k, v in q["checks"].items() if not v] or "all checks pass")
        print("  overhangs", json.dumps(q["overhangs_reaching_2mm_or_starting_in_air"], default=str)[:1500])


if __name__ == "__main__":
    main()
