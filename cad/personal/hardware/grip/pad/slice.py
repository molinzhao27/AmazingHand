"""Slice the PETG core for the Kobra X, standing on its wrist edge, with the repository's offline slicer check.

    python slice.py        # macOS with Anycubic Slicer Next. Writes palm_core.3mf and slice.json
"""
import json
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2]))
from printing import check_slicing as slicer  # noqa: E402

slicer.SETTINGS["brim_width"] = "8"      # the foot is only 1.3 mm thick under an 83 mm tall part

if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as t:
        r = slicer.job("palm_core", [HERE / "stl/palm_core_print.stl"], True, Path(t), False)
        r["part_grams"] = round(r["grams_total"] - r["grams_brim"] - r["grams_support"], 2)
        bad = [k for k, v in r["checks"].items() if not v]
        if not bad:
            (HERE / "palm_core.3mf").write_bytes((Path(t) / "palm_core/clean.3mf").read_bytes())
    (HERE / "slice.json").write_text(json.dumps(r, indent=1, default=str) + "\n")
    print({k: r[k] for k in ("time", "part_grams", "grams_brim", "grams_support", "checks", "slicer_warnings")})
    if bad:
        sys.exit("FAILED: " + ", ".join(bad))
