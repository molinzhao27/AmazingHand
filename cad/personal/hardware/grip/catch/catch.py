"""Passive catch for the upright bottle test. Geometry only: no lines, no motor, no load rating. Millimetres.

    python catch.py      writes interface.json and parts.csv

World frame as in ../bench_fit/static.py: X as the stand, Y towards the operator (fingertips), Z up. z = 0 is the top of
the board or desk that the wedges of the stand rest on.
Local numbers are measured from the bottle axis and from the top of the shelf. The operator faces the hand, so -X
("left" in the part names, as in static.py) is on the operator's right. The operator faces the hand, so -X
("left" in the part names, as in static.py) is on the operator's right.
"""

import csv
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "bench_fit")]

import cadquery as cq  # noqa: E402
import motion as m  # noqa: E402
import static as s  # noqa: E402

f = s.f
AXIS = tuple(float(v) for v in s.bottle_points()[1][:2])   # the standing bottle passes through the grip centre
DOWN_Z = float(s.shelf_top())                              # plate top when lowered: the catch surface of static.py

PLY, THIN, STUD = 12.0, 6.0, (38.0, 89.0)
CARD, CARDS, STEP = 0.3, 10, 2.5                            # ten index cards, stepped 2.5 mm
CARRIER, TRAVEL = 0.3, 34.0
PUCK = (10.0, 6.0, 6.0)
LOW, HOLE = 10.0, 32.0                                     # bottle to fence, radius of the cap hole
BOTTLE_D, BOTTLE_H, CAP_R, NECK_R = 65.0, 184.0, 15.0, 16.5
HEIGHTS = (184.0, 225.0)                                   # bottle heights. Shorter puts the collar in the thumb's way
FENCE_T, FENCE_UP = 19.0, 13.0                             # fence thickness, height above the raised plate
SHELF = (-145.0, 145.0, -76.0, 64.0)                       # world x, local y
LEG_SCREWS = [(s_ * 126.0, y) for s_ in (-1, 1) for y in (190.0, 236.0)]  # world, 4 x 30 from below through a 12 mm board
POST = (145.0, 157.0, -30.0, 30.0)
POST_TOP = 365.0

SHELF_Z = DOWN_Z - THIN - PUCK[2] - CARRIER                # top of the shelf
UP = CARRIER + CARD * CARDS + PUCK[2] + THIN               # raised plate top above the shelf
FLAT = UP - CARD * CARDS                                   # lowered
FENCE_H = UP + FENCE_UP
LEG = SHELF_Z - PLY


def inside(d=BOTTLE_D):
    """Half width inside the fence."""
    return d / 2 + LOW


def plate_half(d=BOTTLE_D):
    return inside(d) - 1.0


def lbox(x0, x1, y0, y1, z0, z1):
    return f.box(AXIS[0] + x0, AXIS[0] + x1, AXIS[1] + y0, AXIS[1] + y1, SHELF_Z + z0, SHELF_Z + z1)


def wbox(x0, x1, y0, y1, z0, z1):
    return f.box(x0, x1, AXIS[1] + y0, AXIS[1] + y1, z0, z1)


def pucks(d=BOTTLE_D):
    h = plate_half(d)
    return [(sx * (h - PUCK[0] / 2), sy * (h - PUCK[1] / 2)) for sx in (-1, 1) for sy in (-1, 1)]


def cards(y, layer):
    """Local y range of one card under a puck at y, ladder pushed home. Layer 0 lies on the carrier."""
    return y - PUCK[1] / 2 - 1 - STEP * (CARDS - 1 - layer), y + PUCK[1] / 2 + 3


def lift(pull, d=BOTTLE_D):
    """Height of the four pucks above the carrier when the ladder has been pulled out by `pull`."""
    out = []
    for _, y in pucks(d):
        a, b = y - PUCK[1] / 2 - pull, y + PUCK[1] / 2 - pull   # puck seen from the ladder
        top = 0
        for _, q in set(pucks(d)):
            for n in range(CARDS):
                lo, hi = cards(q, n)
                if a < hi - 1e-9 and b > lo + 1e-9:
                    top = max(top, n + 1)
        out.append(top * CARD)
    return out


def ladder(pull=0.0, d=BOTTLE_D):
    """Carrier with a window for the front stop, and four stepped stacks."""
    h = plate_half(d)
    out = lbox(-h, h, -h - TRAVEL + pull, 95 + pull, 0, CARRIER).cut(lbox(-22, 22, 7 + pull, 62 + pull, -1, 1))
    stacks = [lbox(x - 5, x + 5, cards(y, n)[0] + pull, cards(y, n)[1] + pull, CARRIER + n * CARD, CARRIER + (n + 1) * CARD) for x, y in pucks(d) for n in range(CARDS)]
    return out.fuse(*stacks)


def collar_z(height=BOTTLE_H):
    """Underside of the cap collar for a bottle of this height."""
    return DOWN_Z + m.GAP + height - 22


def solids(raised=True, d=BOTTLE_D, height=BOTTLE_H, collar=True):
    """Every part of the catch, world frame. The collar lifts off to load."""
    i, h = inside(d), plate_half(d)
    z = UP if raised else FLAT
    x0, x1, y0, y1 = SHELF
    out = {"shelf": wbox(x0, x1, y0, y1, SHELF_Z - PLY, SHELF_Z)}
    for n, sg in (("left", -1), ("right", 1)):
        q = lambda a, b: sorted((sg * a, sg * b))  # noqa: E731
        out[f"leg_{n}"] = wbox(*q(107, 145), -STUD[1] / 2, STUD[1] / 2, 0, LEG)
        out[f"post_{n}"] = wbox(*q(*POST[:2]), *POST[2:], 0, POST_TOP)
        out[f"cleat_{n}"] = wbox(*q(126, 145), *POST[2:], collar_z(height) - 19, collar_z(height))
        out[f"fence_{n}"] = lbox(*q(i, i + FENCE_T), -i - PLY, i + 18, 0, FENCE_H)
    out["fence_rear"] = lbox(-i, i, -i - PLY, -i, 5, FENCE_H)
    out["fence_front"] = lbox(-i, i, i, i + PLY, 18, FENCE_H)
    out["front_stop"] = lbox(-20, 20, i, i + 18, 0, 11.5)
    plate = lbox(-h, h, -h, h, z - THIN, z)
    out["plate"] = plate.fuse(*(lbox(x - PUCK[0] / 2, x + PUCK[0] / 2, y - PUCK[1] / 2, y + PUCK[1] / 2, z - THIN - PUCK[2], z - THIN) for x, y in pucks(d)))
    out["ladder"] = ladder(0 if raised else TRAVEL, d)
    c = collar_z(height)
    if collar:
        out["collar"] = wbox(-145, 145, -50, 64, c, c + PLY).cut(cq.Solid.makeCylinder(HOLE, 20, cq.Vector(*AXIS, c - 4)))
        out["strip_side"] = f.box(AXIS[0] - HOLE - 20, AXIS[0] - HOLE, AXIS[1] - 40, AXIS[1] + 40, c + PLY, c + PLY + THIN)
        out["strip_front"] = f.box(AXIS[0] - 52, AXIS[0] + 28, AXIS[1] + HOLE, AXIS[1] + HOLE + 20, c + PLY, c + PLY + THIN).cut(out["strip_side"])
    return out


def bottle(raised=True, d=BOTTLE_D, height=BOTTLE_H, base=29.0):
    """Upright gauge: heel, body, shoulder, neck and cap. Illustrative outline."""
    r = d / 2
    pts = [(0, 0), (base, 0), (r, 8), (r, height - 58), (NECK_R, height - 26), (NECK_R, height - 20), (CAP_R, height - 20), (CAP_R, height), (0, height)]
    z = SHELF_Z + (UP if raised else FLAT)
    wire = cq.Wire.makePolygon([cq.Vector(a, 0, b) for a, b in pts], close=True)
    return cq.Solid.revolve(cq.Face.makeFromWires(wire), 360, cq.Vector(0, 0, 0), cq.Vector(0, 0, 1)).moved(cq.Location(cq.Vector(*AXIS, z)))


def clearances(height=BOTTLE_H):
    """Side room at the fence and at the collar, against what 2 mm and 5 degrees use up."""
    t = m.radians(m.TILT)
    low, high = m.BELOW - FENCE_UP, height - 4 - m.BELOW
    neck = height - 22 - m.BELOW
    return {"fence_mm": LOW, "fence_used_mm": round(m.SLIP + low * m.sin(t), 1), "cap_mm": HOLE - CAP_R, "cap_used_mm": round(m.SLIP + high * m.sin(t), 1),
            "neck_ring_mm": HOLE - NECK_R, "neck_used_mm": round(m.SLIP + neck * m.sin(t), 1),
            "most_lean_on_the_catch_deg": round(float(m.np.degrees(m.np.arctan((LOW * 2 ** 0.5 + HOLE - CAP_R) / (height - 4 - FENCE_UP)))), 1)}


PARTS = [  # part, qty, material, size, job
    ("Shelf", 1, "12 mm ply", "290 x 140", "replaces the 290 x 89 shelf"),
    ("Collar", 1, "12 mm ply", f"290 x 114, {2 * HOLE:.0f} mm hole centred {-SHELF[0] + AXIS[0]:.1f} from the operator's right end and 50 from the rear", "stops the cap. Lifts off, two 3 mm nails into the cleats"),
    ("Post", 2, "12 mm ply", f"{POST_TOP:.0f} x 60", "carries the collar, screwed to leg and shelf edge"),
    ("Leg", 2, "38 x 89 stud", f"{LEG:.1f} high", "cut to height, see README"),
    ("Side fence", 2, "19 mm batten", f"{2 * inside() + PLY + 18:.0f} x {FENCE_H:.1f} high", "beside the plate"),
    ("Rear fence", 1, "12 mm ply", f"{2 * inside():.0f} x {FENCE_H - 5:.1f} high", "5 mm above the shelf, screwed between the side fences"),
    ("Front fence", 1, "12 mm ply", f"{2 * inside():.0f} x {FENCE_H - 18:.1f} high", "18 mm above the shelf, screwed between the side fences"),
    ("Front stop", 1, "12 mm ply", "40 x 18, sanded to 11.5 high", "stops the plate from following the ladder"),
    ("Reading strip", 2, "6 mm ply", "80 x 20, one trimmed", "straight edges on the collar, 32 from the hole centre, for the stair gauge"),
    ("Plate", 1, "6 mm ply", f"{2 * plate_half():.0f} x {2 * plate_half():.0f}", "bottle stands on it"),
    ("Puck", 4, "6 mm ply", "10 x 6", "glued under the plate corners"),
    ("Cleat", 2, "19 x 19 batten", "60 long", "under the collar"),
    ("Ladder", 1, "index cards", "sheet 2 of gauges.pdf", "lowers the plate 3 mm"),
]


def interface():
    box = {n: [round(float(v), 1) + 0.0 for v in (b.xmin, b.xmax, b.ymin, b.ymax, b.zmin, b.zmax)] for n, q in solids().items() for b in [q.BoundingBox()]}
    return {
        "status": "Geometry only. Nothing built, loaded or measured. No test may start until line holding and release are checked.",
        "frame": "world frame of ../bench_fit/static.py: X as the stand, Y to the operator, Z up, 0 = top of the board under the wedges", "leg_screws_xy": LEG_SCREWS,
        "bottle_axis_xy": [round(v, 2) for v in AXIS], "plate_top_raised_z": round(DOWN_Z + m.GAP, 2), "plate_top_lowered_z": round(DOWN_Z, 2),
        "real_catch_mm": round(CARD * CARDS, 2), "shelf_top_z": round(SHELF_Z, 2), "leg_mm": round(LEG, 1),
        "side_room": clearances(), "bottle_heights_mm": HEIGHTS, "reserved_x0_x1_y0_y1_z0_z1": box,
        "bottle_path": "straight down from above with the collar off, and out the same way",
        "needs_from_the_line_side": {
            "to_load_and_unload": "all lines slack, thumb held by hand at 36 deg. At 30 deg it blocks a 65 mm bottle. At 36 deg the bottle just touches foam, 2.2 mm from hard parts",
            "last_control": "finger lines slack while the thumb stays held, by hand or with a clip on its line",
            "slack_thumb": "crosses the bottle axis and pushes the bottle against the guards. Take the bottle out before the thumb is let go",
            "bed": "legs stand on the board under the wedges, two 4 x 30 screws each from below at leg_screws_xy. The board must be clamped",
            "keep_free": "everything in reserved, 40 mm in front of the shelf for the ladder tab, 200 mm above the collar"},
    }


if __name__ == "__main__":
    (HERE / "interface.json").write_text(f.tidy(interface()))
    with (HERE / "parts.csv").open("w", newline="") as h:
        w = csv.writer(h, lineterminator="\n")
        w.writerow(["part", "qty", "material", "size_mm", "job"])
        w.writerows(PARTS)
    print(json.dumps(interface(), indent=1))
