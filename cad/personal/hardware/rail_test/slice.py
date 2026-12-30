"""Slice the three coupons together with the hand's Kobra X PETG settings and read back what the rail is made of.

    python slice.py     writes slicing.json and plates/rail_test.3mf (git-ignored, no G-code inside)

Needs Anycubic Slicer Next in /Applications. Offline, no printer connection.
"""

import json
import math
import re
import sys
import tempfile
from collections import defaultdict
from pathlib import Path

import rail

sys.path.insert(0, str(rail.HERE.parents[1]))
from printing import check_slicing as hand  # noqa: E402

FILAMENT_AREA = math.pi * 1.75**2 / 4


def recipe(gcode):
    """Plastic in the free rail (15 to 85 mm above the foot) by line type, as mean mm2 of one layer."""
    area, seen = defaultdict(lambda: defaultdict(float)), defaultdict(set)
    kind = part = None
    z = 0.0
    lo, hi = rail.FOOT[2] + 15, rail.FOOT[2] + 85
    for line in gcode.splitlines():
        if line.startswith(";TYPE:"):
            kind = line[6:]
        elif line.startswith("EXCLUDE_OBJECT_START"):
            part = re.search(r"NAME=(\w+?)\.stl", line)[1]
        elif line.startswith("EXCLUDE_OBJECT_END"):
            part = None
        elif line.startswith(";Z:"):
            z = float(line[3:])
        elif part and lo < z < hi and line.startswith("G1 "):
            v = dict(re.findall(r"([XYE])(-?\d*\.?\d+)", line.split(";")[0]))
            if float(v.get("E", 0)) > 0 and ("X" in v or "Y" in v):
                area[part][kind] += float(v["E"]) * FILAMENT_AREA / hand.LAYER
                seen[part].add(z)
    return {p: {k: round(a / len(seen[p]), 2) for k, a in sorted(row.items())} for p, row in sorted(area.items())}


def main():
    with tempfile.TemporaryDirectory() as tmp:
        files = [rail.HERE / f"stl/{n}.stl" for n in rail.COUPONS]
        row = hand.job("rail_test", files, False, Path(tmp), False)
        folder = Path(tmp) / "rail_test"
        (gcode,) = (folder / "again").glob("plate_*.gcode")    # sliced from the clean project itself
        made = recipe(gcode.read_text(errors="ignore"))
        checks = row["checks"] | {"rail_recipe_read_for_all_parts": set(made) == set(rail.COUPONS)}
        bad = [k for k, v in checks.items() if not v]
        keep = ("parts", "time", "grams_total", "grams_brim", "printed_xy_mm", "smallest_part_gap_mm", "slicer_warnings",
                "overhangs_reaching_2mm_or_starting_in_air", "settings_in_gcode", "project_3mf")
        out = {"status": "sliced only, nothing printed"} | {k: row[k] for k in keep}
        out |= {"rail_plastic_mm2_per_layer": made, "checks": checks}
        (rail.HERE / "slicing.json").write_text(json.dumps(out, indent=1, default=str) + "\n")
        if not bad:
            (rail.HERE / "plates").mkdir(exist_ok=True)
            (rail.HERE / "plates/rail_test.3mf").write_bytes((folder / "clean.3mf").read_bytes())
    print(row["time"], row["grams_total"], "g", row["slicer_warnings"], "failed:", bad or "none")
    print(json.dumps(made, indent=1))
    return bool(bad)


if __name__ == "__main__":
    raise SystemExit(main())
