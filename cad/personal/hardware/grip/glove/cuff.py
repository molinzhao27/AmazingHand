"""Wrist band, hem and line exits. Hem and band stay on the solid heel, in front of every sheath.

    python cuff.py [--exits exits.json]     # a second. Writes cuff.json, exits 1 if a line would meet the cuff

exits.json: {"name": [x, z] or [x, z, radius]} on the wrist face, hand frame, mm. Lines must leave straight back (-Y).
The default checks all 14 ports, with the four auxiliary tubes seated on the lower bore wall.
"""
import argparse
import json
import sys
from pathlib import Path

from shapely.geometry import Point, box

HERE = Path(__file__).resolve().parent
CAD = HERE.parents[2]
HEEL_X, HEEL_Z, HEEL_R, HEEL_Y = 57.0, 25.8, 7.2, 11.4  # palm.py heel_stock and PLATE, checked in test_glove.py
FOLD, BAND = 1.5, (2.0, 8.0)   # hem turns here, band lies here, mm above the wrist face
PORT_R, EDGE_ROOM = 1.3, 2.0   # hole radius, plastic left between a hole and the band
WANT = 14


def heel():
    a, b = HEEL_X / 2 - HEEL_R, HEEL_Z / 2 - HEEL_R
    return box(-a, -b, a, b).buffer(HEEL_R, quad_segs=32)


def check(exits):
    """Room from each exit to the outline that carries the band."""
    ring, out = heel(), {}
    for k, v in exits.items():
        x, z, r = [*v, PORT_R][:3]
        p = Point(x, z)
        room = p.distance(ring.exterior) * (1 if ring.contains(p) else -1) - r
        out[k] = {"xz_mm": [x, z], "room_to_band_mm": round(room, 2), "ok": room >= EDGE_ROOM}
    return out


def hem(glove_length, hand_length=199.2, pull=6.0):
    """Film left below the fold line when the glove is drawn on with the hand straight."""
    return glove_length + pull - (hand_length - FOLD)


def band(perimeter, low=0.10, high=0.25):
    """Unstretched loop length that holds without cutting in, working values."""
    return [round(perimeter / (1 + high)), round(perimeter / (1 + low))]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--exits", type=Path)
    a = ap.parse_args()
    ports = json.loads((CAD / "hardware/assembly/hand_10.json").read_text())["wrist_ports_xz_mm"]
    ports.update({n+"_assist": [x, -3.75, 1.15] for n, x in zip(
        ("index","middle","ring","little"), (-6.1,-2.7,2.7,6.1), strict=True)})
    exits = json.loads(a.exits.read_text()) if a.exits else ports
    rows, per = check(exits), heel().length
    size = json.loads((HERE / "sizes.json").read_text())
    left = hem(size["length"])
    out = {"heel_girth_mm": round(per, 1), "fold_line_y": FOLD, "band_y": BAND, "hem_mm": round(left, 1),
           "band_loop_unstretched_mm": band(per), "exits_checked": len(rows), "exits_wanted": WANT,
           "all_exits_known": len(rows) >= WANT, "exits": rows,
           "rule": f"An exit is clear if its centre is {PORT_R + EDGE_ROOM} mm or more inside the {HEEL_X} x {HEEL_Z} mm heel outline and it leaves straight back.",
           "passed": all(r["ok"] for r in rows.values())}
    (HERE / "cuff.json").write_text(json.dumps(out, indent=1) + "\n")
    print({k: v for k, v in out.items() if k != "exits"}, "\nleast room", min(r["room_to_band_mm"] for r in rows.values()))
    if not out["passed"]:
        sys.exit("FAILED: " + ", ".join(k for k, r in rows.items() if not r["ok"]))


if __name__ == "__main__":
    main()
