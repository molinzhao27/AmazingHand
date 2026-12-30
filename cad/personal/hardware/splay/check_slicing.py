"""Slice one module with the hand's own Kobra X PETG settings (../../printing/check_slicing.py). G-code is thrown away.

    python check_slicing.py    # writes slicing.json, needs Anycubic Slicer Next in /Applications
"""

import importlib.util
import json
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("hand_slicing", HERE.parents[1] / "printing/check_slicing.py")
hand = importlib.util.module_from_spec(spec)
spec.loader.exec_module(hand)

if __name__ == "__main__":
    parts = [HERE / f"stl/{n}.stl" for n in ("housing", "cage", "drawbar", "wheel", "plug")]
    with tempfile.TemporaryDirectory() as tmp:
        r = hand.job("one_module", parts, False, Path(tmp), False)
    keep = ("parts", "time", "grams_total", "printed_xy_mm", "slicer_warnings", "overhangs_reaching_2mm_or_starting_in_air", "checks")
    out = {"settings": hand.SETTINGS | {"printer": hand.MACHINE.stem, "filament": hand.FILAMENT.stem}, "one_module": {k: r[k] for k in keep}}
    (HERE / "slicing.json").write_text(json.dumps(out, indent=1, default=str) + "\n")
    print(json.dumps(out["one_module"], indent=1, default=str))
