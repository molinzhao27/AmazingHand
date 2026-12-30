"""A separate, supported fixture that points gravity along the bottle axis. Geometry only: no load, no line and no motor.

It does not use the rack. The hand sits little side down on its own printed stand, on a second sole board that is tipped
back by two wedges. A shelf on two legs stands on the desk just below the bottle, so the bottle can drop 3 mm at most.
World frame: X as the stand, Z up, z = 0 on the desk.
"""

import json
from math import cos, radians, tan

import cadquery as cq
import numpy as np

import fit as f

TILT = f.best_tilt()
BOTTLE = dict(radius=f.TARGET["diameter_mm"] / 2, below=75.0, above=109.0)  # length as drawn in ../sim. Measure the real one
WEDGE_L, WEDGE_T = 250.0, 38.0
GAP = 3.0
SHELF = (290.0, 89.0, 12.0)


def world(turn=90.0):
    """4x4 from the hand frame, for the hand and everything bolted to it. turn = 0 gives the stand and the sole."""
    m = np.eye(4)
    m[:3, :3] = f.about_x(TILT) @ f.b.about_y(turn)[:3, :3]
    x0, _, y0, _, _ = f.BOARDS["sole"]
    m[:3, 3] = -(f.about_x(TILT) @ [0, y0, f.DESK])
    return m


def placed(shape, turn=0.0):
    return f.b.turned(shape, turn).moved(cq.Location(cq.Vector(*world()[:3, 3]), cq.Vector(1, 0, 0), TILT))


def bottle_points():
    m, c = world(), np.array(f.TARGET["center_mm"])
    at = lambda s: (m @ [*(c + s * f.DOWN), 1])[:3]  # noqa: E731
    return at(-BOTTLE["above"]), at(0.0), at(BOTTLE["below"])


def solids():
    """The bottle, the stand and the support, all in the world frame."""
    top, _, low = bottle_points()
    axis = low - top
    x0, x1, y0, y1, z = f.BOARDS["sole"]
    made = {"bottle": cq.Solid.makeCylinder(BOTTLE["radius"], float(np.linalg.norm(axis)), cq.Vector(*top), cq.Vector(*axis)),
            "sole": placed(f.box(x0, x1, y0, y1, z - f.BOARD, z)), "base": placed(f.b.base()), "upright": placed(f.wp.upright())}
    h = WEDGE_L * tan(radians(TILT))
    for side, x in (("left", x0), ("right", x1 - WEDGE_T)):
        wire = cq.Wire.makePolygon([cq.Vector(x, 0, 0), cq.Vector(x, WEDGE_L, 0), cq.Vector(x, WEDGE_L, h)], close=True)
        made[f"wedge_{side}"] = cq.Solid.extrudeLinear(wire, [], cq.Vector(WEDGE_T, 0, 0))
    w, d, t = SHELF
    z1, y = shelf_top(), float(low[1])
    made["shelf"] = f.box(-w / 2, w / 2, y - d / 2, y + d / 2, z1 - t, z1)
    for side, s in (("left", -1), ("right", 1)):
        xs = sorted((s * w / 2, s * (w / 2 - f.STUD[0])))
        made[f"leg_{side}"] = f.box(*xs, y - d / 2, y + d / 2, 0, z1 - t)
    return made


def shelf_top():
    """Below the lowest point of the slightly leaning bottle."""
    low = bottle_points()[2]
    lean = radians(f.off_target(90, TILT))
    return float(low[2]) - BOTTLE["radius"] * np.sin(lean) - GAP


def summary():
    top, mid, low = bottle_points()
    return {"status": "Orientation and support geometry only. No test may start until the line holding method and release are checked.",
            "hand_turn_deg": 90, "finger_end_up_deg": round(TILT, 2), "gravity_off_bottle_axis_deg": round(f.off_target(90, TILT), 2),
            "wedges": {"count": 2, "length_mm": WEDGE_L, "high_end_mm": round(WEDGE_L * tan(radians(TILT)), 1), "thickness_mm": WEDGE_T},
            "shelf_mm": list(SHELF), "leg_height_mm": round(shelf_top() - SHELF[2], 1), "bottle_gap_mm": GAP,
            "bottle_centre_above_desk_mm": round(float(mid[2]), 1), "bottle_underside_above_desk_mm": round(float(low[2]), 1),
            "bottle_centre_behind_wedge_front_mm": round(WEDGE_L * 1.0 - float(mid[1]), 1),
            "sole_length_on_the_desk_mm": round((f.BOARDS["sole"][3] - f.BOARDS["sole"][2]) * cos(radians(TILT)), 1)}


if __name__ == "__main__":
    print(json.dumps(summary(), indent=1))
    (f.HERE / "static.json").write_text(f.tidy(summary()))
