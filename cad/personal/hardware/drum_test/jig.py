"""Dummy servo: lets a drum be turned by hand in the real rack or one-servo cell, with no servo and no power.

Run:  python jig.py       writes dummy_servo.stl, dummy_servo.step and jig.json, exits 1 on overlap
It bolts to the servo's four holes and holds the drum at the horn's nominal height. Print as saved, no supports.
"""

import json
import sys
from pathlib import Path

import cadquery as cq
import trimesh as tm

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "desk"))
import rack as R  # noqa: E402
from check_rack import vol  # noqa: E402

PLATE = 5.0
PEG_D, PEG_H = 6.3, 2.5  # spool bore is 6.6, and only 2.8 deep on the small drum
PILOT = 1.7  # M2 self-tapping, same screws as the servo


def dummy():
    z = R.Z_RAISED
    s = R.box(-12.2, 12.2, -33.0, 9.8, z - PLATE, z).edges("|Z").chamfer(1.5)
    s = s.union(R.rod(0, 0, R.HORN_D, z - 0.1, R.Z_SPOOL))
    s = s.union(R.rod(0, 0, PEG_D, R.Z_SPOOL - 0.1, R.Z_SPOOL + PEG_H).faces(">Z").chamfer(0.4))
    for x, y in R.S_HOLES:
        s = s.cut(R.rod(x, y, PILOT, z - PLATE - 1, z + 1))
    return s


def main():
    d = dummy()
    assert d.val().isValid() and len(d.solids().vals()) == 1
    hits, tests = {}, 0
    for kind, n in (("flex", 1), ("flex", R.N), ("side", R.N)):
        x = R.shafts(kind, n)[0]
        skip = ("servo", "horn", "screws")
        parts = [(m, w) for m, w, _ in R.module_parts(kind, n=n) if not m.endswith(skip)]
        here = R.at(d, x)
        neighbour = R.at(d, x + R.PITCH) if n > 1 else None
        for m, w in parts + ([("next dummy", neighbour)] if neighbour else []):
            for drop in ((0, 3, 8, 20) if m == "frame" else (0,)):  # goes in from below, like the servo
                tests += 1
                if (v := vol(here, w, (0, 0, -drop))) > 0.01:
                    hits[f"{kind} x{n} {m} {drop} mm down"] = round(v, 3)
    on_bed = d.translate((0, 0, PLATE - R.Z_RAISED))
    on_bed.val().exportStl(str(HERE / "dummy_servo.stl"), 0.02, 0.15)
    cq.exporters.export(on_bed, str(HERE / "dummy_servo.step"))
    m = tm.load_mesh(HERE / "dummy_servo.stl")
    good = not hits and m.is_volume and abs(m.volume / d.val().Volume() - 1) < 0.01
    data = {"all_checks_pass": bool(good), "pairs_tested": tests, "overlaps_mm3": hits, "size_mm": m.extents.round(2).tolist(),
            "cm3": round(m.volume / 1000, 2), "peg_play_mm": round(6.6 - PEG_D, 2), "screw_bite_mm": round(6 - 2.2, 1)}
    (HERE / "jig.json").write_text(json.dumps(data, indent=1) + "\n")
    print(json.dumps(data))
    return not good


if __name__ == "__main__":
    sys.exit(main())
