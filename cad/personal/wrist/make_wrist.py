"""Removable wrist adapter: Talon roll stage (12_roll_cup + 29_band) to the personal tendon hand.

Two printed parts, millimetres, modelled in the Talon hand frame (+X distal, origin on the J4 axis):
  A_talon_base   bolts to 29/12 with the claw's own four M3x25
  B_palm_plate   bolts to the palm on the bench, then slips over A and takes four side M3x10

Run:  python make_wrist.py      (cadquery only; writes step/, stl/ and transform.json)
"""

import json
from pathlib import Path

import cadquery as cq
import numpy as np

HERE = Path(__file__).resolve().parent

# --- Talon datums (deskarm/geometry.py, cad/hand.py; check_wrist.py compares them with the source)
ECC = 11.781  # J5 roll axis is at y = ECC, z = 0
MATE = 82.5  # distal face of 29_band
TIES = [(y, z) for y in (-13.619, 13.281) for z in (-16.15, 16.15)]
BAND_Y, BAND_Z, BAND_R = 25.3, 20.5, 12.7  # half sizes and corner radius of 29_band

# --- Interface to the palm, hand frame (+x pinky, +y distal, +z dorsal)
CREASE = 103.0  # hand origin, on the roll axis
PALM_X, PALM_Z, PALM_R = 30.0, 15.5, 7.0
BOLT_X, BOLT_Z = 18.0, 8.0
WINDOW_X, WINDOW_Z = 8.0, 6.0  # half sizes of the clear centre
LANE_X = 24.0
LANE_Z = (-7.2, -3.6, 0.0, 3.6, 7.2)
SHEATH, TENDON = 2.25, 1.2  # slots for 2 mm OD sheath, <= 1 mm tendon

# --- Coupling
M3 = 3.45
HEAD_D, HEAD_H = 6.4, 2.0  # pocket for a 5.7 x 1.65 button head
TIE_WEB = 3.5  # same as 36_cradle, so the same M3x25 fits
FLANGE = MATE + TIE_WEB + HEAD_H
BOSS_Y, BOSS_Z, BOSS_H = 10.5, 11.0, 10.0
HOLLOW_Y, HOLLOW_Z = 6.1, 8.0
FIT = 0.2  # per side
WALL_Z = 14.6
SIDE_X, SIDE_Z = FLANGE + 5.0, 5.5
SIDE_WEB = 3.0
NUT_AF, NUT_H = 5.7, 2.6
PLATE = FLANGE + BOSS_H + FIT

# talon = R @ hand + t
R = np.array([[0, 1, 0], [0, 0, -1], [-1, 0, 0]], float)
HAND_TO_TALON = np.eye(4)
HAND_TO_TALON[:3, :3] = R
HAND_TO_TALON[:3, 3] = (CREASE, ECC, 0)


def box(x1, x2, y1, y2, z1, z2, r=0):
    p = cq.Workplane(obj=cq.Solid.makeBox(x2 - x1, y2 - y1, z2 - z1, cq.Vector(x1, y1, z1)))
    return (p.edges("|X").fillet(r) if r else p).val()


def about_axis(x1, x2, hy, hz, r=0):
    return box(x1, x2, ECC - hy, ECC + hy, -hz, hz, r)


def cyl(d, start, length, axis="X"):
    v = {"X": (1, 0, 0), "Y": (0, 1, 0)}[axis]
    return cq.Solid.makeCylinder(d / 2, length, cq.Vector(*start), cq.Vector(*v))


def palm_points():
    """Bolt centres as Talon (y, z)."""
    return [(ECC - z, -x) for x in (-BOLT_X, BOLT_X) for z in (-BOLT_Z, BOLT_Z)]


def lanes():
    return [(ECC - z, -x) for x in (-LANE_X, LANE_X) for z in LANE_Z]


def slot(x1, x2, width, y, z):
    """Round seat at the lane centre, open to the outer edge so the sheath drops in sideways."""
    far = np.sign(z) * 40
    return cyl(width, (x1, y, z), x2 - x1).fuse(
        box(x1, x2, y - width / 2, y + width / 2, *sorted((z, far)))
    )


def nut(side, z):
    """Hex pocket opening into the hollow, one corner toward +X so it prints without support."""
    r = NUT_AF / np.sqrt(3)
    pts = [(r * np.cos(a), r * np.sin(a)) for a in np.arange(6) * np.pi / 3]
    p = cq.Workplane("XY").polyline(pts).close().extrude(NUT_H + 1).val()
    p = p.rotate(cq.Vector(), cq.Vector(1, 0, 0), -90)  # extrude along +Y
    y = ECC + side * HOLLOW_Y
    return p.translate(cq.Vector(SIDE_X, y - 1 if side > 0 else y - NUT_H, z))


def base():
    p = box(MATE, FLANGE, -BAND_Y, BAND_Y, -BAND_Z, BAND_Z, BAND_R)
    p = p.fuse(about_axis(MATE, FLANGE, 9.6, LANE_X + 3.0, 1.5))  # sheath combs
    p = p.fuse(about_axis(FLANGE - 1, FLANGE + BOSS_H, BOSS_Y, BOSS_Z, 1.5))
    p = p.fuse(box(FLANGE - 1, FLANGE + BOSS_H, ECC - 1.5, ECC + 1.5, BOSS_Z - 1, BOSS_Z + 1.3))
    cuts = [about_axis(MATE - 1, FLANGE + BOSS_H + 1, HOLLOW_Y, HOLLOW_Z, 1.5)]
    for y, z in TIES:
        cuts += [cyl(M3, (MATE - 1, y, z), 10), cyl(HEAD_D, (MATE + TIE_WEB, y, z), 20)]
    cuts += [slot(MATE - 1, FLANGE + 1, SHEATH + 0.25, y, z) for y, z in lanes()]
    for z in (-SIDE_Z, SIDE_Z):
        cuts += [cyl(M3, (SIDE_X, ECC - 20, z), 40, "Y"), nut(-1, z), nut(1, z)]
    return p.cut(*cuts).clean()


def plate():
    p = about_axis(PLATE, CREASE, PALM_Z, PALM_X, PALM_R)
    p = p.fuse(about_axis(FLANGE, PLATE + 1, PALM_Z, WALL_Z, 1.5))
    cuts = [
        about_axis(FLANGE - 1, PLATE, BOSS_Y + FIT, BOSS_Z + FIT, 1.3),
        box(FLANGE - 1, PLATE, ECC - 1.8, ECC + 1.8, BOSS_Z - 1, BOSS_Z + 1.6),
        about_axis(FLANGE, CREASE + 1, WINDOW_Z, WINDOW_X, 1.5),
    ]
    for y, z in palm_points():
        cuts += [cyl(M3, (PLATE - 1, y, z), 10), cyl(HEAD_D, (FLANGE - 1, y, z), PLATE + HEAD_H - FLANGE + 1)]
    for y, z in lanes():
        cuts += [slot(FLANGE, CREASE - 1.5, SHEATH, y, z), slot(FLANGE, CREASE + 1, TENDON, y, z)]
    seat = BOSS_Y + FIT + SIDE_WEB
    for z in (-SIDE_Z, SIDE_Z):
        cuts += [
            cyl(M3, (SIDE_X, ECC - 20, z), 40, "Y"),
            cyl(HEAD_D, (SIDE_X, ECC + seat, z), 10, "Y"),
            cyl(HEAD_D, (SIDE_X, ECC - seat - 10, z), 10, "Y"),
        ]
    return p.cut(*cuts).clean()


def palm_stub(depth=10.0):
    """Trial wrist end of the palm: tests the pattern in plastic before the real palm is printed."""
    p = about_axis(CREASE, CREASE + depth, PALM_Z, PALM_X, PALM_R)
    cuts = [about_axis(CREASE - 1, CREASE + depth + 1, WINDOW_Z, WINDOW_X, 1.5)]
    cuts += [cyl(2.62, (CREASE - 1, y, z), 9.5) for y, z in palm_points()]
    cuts += [cyl(1.6, (CREASE - 1, y, z), depth + 2) for y, z in lanes()]
    return p.cut(*cuts).clean()


def moved(shape, m):
    t = cq.Plane(origin=tuple(m[:3, 3]), xDir=tuple(m[:3, 0]), normal=tuple(m[:3, 2]))
    return shape.moved(cq.Location(t))


def parts():
    return {"A_talon_base": base(), "B_palm_plate": plate(), "palm_stub": palm_stub()}


def main():
    for d in ("step", "stl"):
        (HERE / d).mkdir(exist_ok=True)
    made = parts()
    to_hand = np.linalg.inv(HAND_TO_TALON)
    assembly = cq.Assembly(name="wrist_adapter_hand_frame")
    for name, s in made.items():
        assert s.isValid() and len(s.Solids()) == 1, name
        cq.exporters.export(cq.Workplane(obj=s), str(HERE / f"step/{name}.step"))
        # Bed pose: A mating face down, B and the stub palm-interface face down.
        up = -90 if name != "B_palm_plate" else 90
        q = s.rotate(cq.Vector(), cq.Vector(0, 1, 0), up)
        b = q.BoundingBox()
        q = q.translate(cq.Vector(-b.center.x, -b.center.y, -b.zmin))
        cq.exporters.export(
            cq.Workplane(obj=q), str(HERE / f"stl/{name}.stl"), tolerance=0.02, angularTolerance=0.1
        )
        if name != "palm_stub":
            assembly.add(moved(s, to_hand), name=name)
        print(f"{name}: {s.Volume() / 1000:.2f} cm3, bed {b.xlen:.1f} x {b.ylen:.1f} x {b.zlen:.1f}")
    assembly.export(str(HERE / "step/wrist_adapter_hand_frame.step"))
    (HERE / "transform.json").write_text(json.dumps(spec(), indent=2) + "\n")


def spec():
    return {
        "units": "mm",
        "convention": "p_talon = T_talon_hand_from_personal_hand @ [x, y, z, 1] (column vectors, row-major lists)",
        "frames": {
            "talon_hand": "Talon 'hand' body at roll 0. Origin on J4 pitch axis, +X distal, +Y left, +Z up. J5 axis is parallel to X through (y=11.781, z=0).",
            "personal_hand": "Right hand. Origin at wrist crease on the palm mounting face, +x pinky, +y distal, +z dorsal.",
        },
        "T_talon_hand_from_personal_hand": HAND_TO_TALON.tolist(),
        "T_personal_hand_from_talon_hand": np.round(np.linalg.inv(HAND_TO_TALON), 9).tolist(),
        "crease_from_J4_mm": CREASE,
        "talon_mating_face_x_mm": MATE,
        "remove_talon_parts": ["36_cradle", "37_hook", "38_round_tip_TPU", "J6_HX-35H"],
        "palm_interface": {
            "face": "y = 0",
            "outline_mm": {"x": 2 * PALM_X, "z": 2 * PALM_Z, "corner_radius": PALM_R},
            "M3_centres_xz_mm": [[x, z] for x in (-BOLT_X, BOLT_X) for z in (-BOLT_Z, BOLT_Z)],
            "M3_screw": "M3x10 button head from the arm side",
            "M3_reach_into_palm_mm": round(10 - (CREASE - PLATE - HEAD_H), 3),
            "clear_centre_xz_mm": [2 * WINDOW_X, 2 * WINDOW_Z],
            "tendon_centres_xz_mm": [[x, z] for x in (-LANE_X, LANE_X) for z in LANE_Z],
            "tendon_exit_slot_mm": TENDON,
            "sheath_od_mm": 2.0,
        },
        "files": {
            "A_talon_base": "step/A_talon_base.step (Talon hand frame)",
            "B_palm_plate": "step/B_palm_plate.step (Talon hand frame)",
            "assembly": "step/wrist_adapter_hand_frame.step (personal hand frame)",
            "stl": "stl/*.stl (print orientation, not assembly pose)",
        },
    }


if __name__ == "__main__":
    main()
