"""Slice every plate with the hand's own Kobra X PETG settings (../../../printing/check_slicing.py). G-code is thrown away.

python slice.py [plate ...]    writes plates/*.3mf and slicing.json. One plate at a time.
"""

import importlib.util
import json
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("hand_slicing", HERE.parents[2] / "printing/check_slicing.py")
hand = importlib.util.module_from_spec(spec)
spec.loader.exec_module(hand)

MOVING, LINKS = ("tray", "cap", "input_pulley", "output_pulley"), sorted((HERE / "stl/links").glob("*.stl"))
JOBS = {f"{part}_{side}": [HERE / f"stl/{side}/{n}.stl" for n in names]
        for side in ("standard", "mirrored") for part, names in (("moving", MOVING), ("body", ("base", "lid")))}
# eight drive halves and two loop sets. Copies need their own file names.
COPIES = {"link_drive": 8, "loop_drive": 2, "loop_hand": 2}
JOBS |= {"links": LINKS, "bench_bracket": [HERE / "stl/bench_bracket.stl"]}
KEEP = ("parts", "time", "grams_total", "slicer_warnings", "overhangs_reaching_2mm_or_starting_in_air", "checks")

if __name__ == "__main__":
    out, plates = HERE / "slicing.json", HERE / "plates"
    plates.mkdir(exist_ok=True)
    rows = json.loads(out.read_text())["jobs"] if out.exists() else {}
    with tempfile.TemporaryDirectory() as tmp:
        for name in sys.argv[1:] or JOBS:
            files = list(JOBS[name])
            for stem, n in COPIES.items() if name == "links" else ():
                for k in range(2, n + 1):
                    files.append(Path(tmp) / f"{stem}_{k}.stl")
                    files[-1].write_bytes((HERE / f"stl/links/{stem}.stl").read_bytes())
            r = hand.job(name, files, False, Path(tmp), False)
            rows[name] = {k: r[k] for k in KEEP}
            bad = [k for k, v in r["checks"].items() if not v]
            if not bad:
                (plates / f"{name}.3mf").write_bytes((Path(tmp) / name / "clean.3mf").read_bytes())
            print(name, r["time"], r["grams_total"], "g", r["slicer_warnings"], bad or "all checks pass", flush=True)
    settings = hand.SETTINGS | {"printer": hand.MACHINE.stem, "filament": hand.FILAMENT.stem}
    out.write_text(json.dumps({"settings": settings, "jobs": {k: rows[k] for k in JOBS if k in rows}}, indent=1, default=str) + "\n")
