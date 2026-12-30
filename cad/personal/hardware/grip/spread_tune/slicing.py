"""Slice the new parts with the hand's own Kobra X PETG settings, as ../short_lanes/slicing.py. No network, no printer, no G-code kept.

    python slicing.py        # slicing.json and plates/*.3mf. Needs Anycubic Slicer Next in /Applications
"""

import importlib.util
import json
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("hand_slicing", HERE.parents[2] / "printing/check_slicing.py")
hand = importlib.util.module_from_spec(spec)
spec.loader.exec_module(hand)

RACK, LANES = HERE.parent / "rack/stl", HERE.parent / "short_lanes/stl"
WEBS = sorted(p.stem for p in (HERE / "stl").glob("tongue_*.stl"))
JOBS = {
    "soft_lane_first": {RACK / "link_base.stl": 1, RACK / "link_lid.stl": 1, RACK / "link_shuttle.stl": 1, LANES / "line_hood.stl": 1, HERE / "stl/fork.stl": 1,
                        **{HERE / f"stl/{w}.stl": 1 for w in (WEBS[4], WEBS[7], WEBS[10])}},
    "break_test_set": {HERE / "stl/fork.stl": 1, **{HERE / f"stl/{w}.stl": 1 for w in WEBS}},
}


def run(item):
    name, want = item
    with tempfile.TemporaryDirectory(dir=HERE) as t:
        root, files = Path(t), []
        for src, n in want.items():
            for k in range(n):
                p = root / f"{src.stem}{'_' + chr(97 + k) if n > 1 else ''}.stl"
                p.write_bytes(src.read_bytes())
                files.append(p)
        r = hand.job(name, files, False, root, False)
        if all(r["checks"].values()):
            (HERE / "plates").mkdir(exist_ok=True)
            (HERE / f"plates/{name}.3mf").write_bytes((root / name / "clean.3mf").read_bytes())
    return name, r


if __name__ == "__main__":
    with ThreadPoolExecutor(2) as pool:
        rows = dict(pool.map(run, JOBS.items()))
    keep = ("parts", "time", "grams_total", "grams_brim", "slicer_warnings", "overhangs_reaching_2mm_or_starting_in_air", "checks")
    out = {"status": "sliced only, nothing printed", "settings": hand.SETTINGS, "jobs": {n: {k: r[k] for k in keep} for n, r in rows.items()}}
    (HERE / "slicing.json").write_text(json.dumps(out, indent=1, default=str) + "\n")
    for n, r in rows.items():
        print(n, r["time"], r["grams_total"], "g", r["slicer_warnings"], [k for k, v in r["checks"].items() if not v] or "all checks pass")
        print("  overhangs", json.dumps(r["overhangs_reaching_2mm_or_starting_in_air"], default=str)[:1500])
    raise SystemExit(not all(all(r["checks"].values()) for r in rows.values()))
