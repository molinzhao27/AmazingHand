"""Bench-test wrist fitting and desk stand for the right hand. No arm parts.

Millimetres, hand frame: +X little side, +Y to the fingertips, +Z back of the hand, wrist face at y = 0.
Every dimension is in this file. Parts are modelled where they sit on the hand, palm down.

    sheath_adapter   bolts to the palm heel, holds ten sheath stops
    sheath_cap       two off, clamps five sheaths each (strain relief)
    stand_upright    holds the adapter from behind, hand can be turned in 90 degree steps
    stand_base       desk plate for clamps or wood screws
    port_coupon      one side of the adapter, print this first

Run:  python bench.py    (writes stl/, step/ and manifest.json)
"""

import json
import re
from pathlib import Path

import cadquery as cq
import numpy as np

HERE = Path(__file__).resolve().parent
V = cq.Vector

# --- Palm heel (given, must match palm.py)
HEEL_X, HEEL_Z, HEEL_R = 57.0, 25.8, 7.2
PALM_BOLT = (18.0, 8.0)
PALM_PILOT_DEPTH = 8.6
WINDOW = (16.4, 12.4)
PORT_X, PORT_Z = 24.0, (-7.2, -3.6, 0.0, 3.6, 7.2)
PORT_D = 2.6

# --- Line and sheath
LINE, SHEATH_OD, SHEATH_ID = 0.5, 2.0, 1.0
SEAT_D = 2.3  # hole and half grooves for the sheath
STOP_D = 1.2  # passes the line, not the sheath
STOP_Y = -2.5  # sheath ends butt here
SQUEEZE = 0.25  # how far a closed cap flattens the sheath

# --- M3
CLEAR, PILOT = 3.45, 2.62
HEAD_D, HEAD_H = 5.7, 1.65  # button head
TOOL_D = 6.4  # straight path kept open for head and driver

# --- Adapter
REAR = -20.0
WEB = 3.0  # under the palm screw heads, so M3x10 reaches 7.0 mm into the palm
SHELF = -8.0  # sheaths are fully enclosed in front of this, clamped behind it
CLAMP_Z = 16.6  # half height behind the shelf
CAP_BOLT_Z, CAP_BOLT_Y = 13.4, -14.0
CAP_EAR = 3.0
STAND_BOLT = 10.0  # square pattern, x = z = +/-10
STAND_PILOT = 16.5

# --- Stand
AXIS_H = 125.0  # hand axis above the base plate
UP_T, UP_HALF = 12.0, 33.0
SINK = 2.2
CORE = 14.4  # half size of the pad behind the adapter
ARM_C = 4.8  # the two arms lie between z = -x + c and z = -x - c
ARCH = -31.0  # top of the solid part of the upright
BASE_T = 6.0
SOCKET_WALL, SOCKET_H, FIT = 5.0, 24.0, 0.2
BASE_BOLT = (20.0, 14.0)  # x, height above the plate
NUT_AF, NUT_DEEP = 5.7, 2.6


def box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))


def rod(d, x, z, y0, y1):
    """Cylinder along Y."""
    y0, y1 = sorted((y0, y1))
    return cq.Solid.makeCylinder(d / 2, y1 - y0, V(x, y0, z), V(0, 1, 0))


def rod_x(d, x0, x1, y, z):
    x0, x1 = sorted((x0, x1))
    return cq.Solid.makeCylinder(d / 2, x1 - x0, V(x0, y, z), V(1, 0, 0))


def cone(d0, d1, x, z, y0, y1):
    return cq.Solid.makeCone(d0 / 2, d1 / 2, y1 - y0, V(x, y0, z), V(0, 1, 0))


def plate_xz(points, y0, y1):
    wire = cq.Wire.makePolygon([V(x, y0, z) for x, z in points], close=True)
    return cq.Solid.extrudeLinear(wire, [], V(0, y1 - y0, 0))


def four(x, z):
    return [(sx * x, sz * z) for sx in (-1, 1) for sz in (-1, 1)]


def ports():
    return [(x, z) for x in (-PORT_X, PORT_X) for z in PORT_Z]


def turned(shape, degrees):
    """Turn about the hand axis."""
    return shape.rotate(V(0, 0, 0), V(0, 1, 0), degrees)


def adapter():
    front = cq.Workplane(obj=box(-HEEL_X / 2, HEEL_X / 2, SHELF, 0, -HEEL_Z / 2, HEEL_Z / 2))
    front = front.edges("|Y").fillet(HEEL_R).faces(">Y").edges().chamfer(0.4).val()
    # Behind the shelf the body grows in z at 45 degrees and stops at the clamp plane.
    back = cq.Workplane(obj=box(-PORT_X, PORT_X, REAR, -3.5, -CLAMP_Z, CLAMP_Z))
    back = back.faces(">Y").edges("|X").chamfer(4.5).faces("<Y").edges("|X").chamfer(0.6).val()
    cuts = [box(-WINDOW[0] / 2, WINDOW[0] / 2, REAR - 1, 1, -WINDOW[1] / 2, WINDOW[1] / 2)]
    for x, z in four(*PALM_BOLT):
        cuts += [rod(CLEAR, x, z, REAR - 1, 1), rod(TOOL_D, x, z, REAR - 1, -WEB)]
    for x, z in four(STAND_BOLT, STAND_BOLT):
        cuts += [rod(PILOT, x, z, REAR - 1, REAR + STAND_PILOT)]
    for x, z in ports():
        cuts += [
            rod(SEAT_D, x, z, REAR - 1, STOP_Y),
            rod(STOP_D, x, z, STOP_Y - 1, 1),
            cone(STOP_D, STOP_D + 0.8, x, z, -0.4, 0),
            cone(SEAT_D + 0.7, SEAT_D, x, z, REAR, REAR + 0.7),
        ]
    for sx in (-1, 1):
        for z in (-CAP_BOLT_Z, CAP_BOLT_Z):
            cuts.append(rod_x(PILOT, sx * (PORT_X + 1), sx * (PORT_X - 9), CAP_BOLT_Y, z))
    return front.fuse(back).cut(*cuts).clean()


def cap():
    """The +X cap. The other side is the same part turned half a turn about Y."""
    x0, ear, top, half = PORT_X, PORT_X + CAP_EAR, PORT_X + 6.5, 9.6
    y0, y1 = REAR + 0.2, SHELF - 0.2
    c = 2.0
    outline = [(x0, -CLAMP_Z), (ear, -CLAMP_Z), (ear, -half), (top - c, -half), (top, -half + c)]
    outline += [(x, -z) for x, z in reversed(outline)]
    p = plate_xz(outline, y0, y1)
    cuts = [rod_x(CLEAR, x0 - 1, top + 1, CAP_BOLT_Y, z) for z in (-CAP_BOLT_Z, CAP_BOLT_Z)]
    # A seated sheath reaches this x. The groove floor sits SQUEEZE lower.
    reach = PORT_X - SEAT_D / 2 + SHEATH_OD
    gx = reach - SQUEEZE - SEAT_D / 2
    for z in PORT_Z:
        cuts += [rod(SEAT_D, gx, z, y0 - 1, y1 + 1), cone(SEAT_D + 0.7, SEAT_D, gx, z, y0, y0 + 0.7)]
    return p.cut(*cuts).clean()


def upright():
    y0, y1, foot = REAR - UP_T, REAR, -AXIS_H
    c, s = ARM_C, CORE
    solids = [box(-s, s, y0, y1, -s, s), box(-UP_HALF, UP_HALF, y0, y1, foot, ARCH)]
    for k in (-1, 1):
        arm = [(s - c - 2, c - (s - c - 2)), (UP_HALF, c - UP_HALF), (UP_HALF, ARCH - 6), (-ARCH - c, ARCH - 6),
               (-ARCH - c, ARCH), (s - c - 2, -c - (s - c - 2))]
        solids.append(plate_xz([(k * x, z) for x, z in arm], y0, y1))
    p = solids[0].fuse(*solids[1:]).clean()
    p = cq.Workplane(obj=p).faces("<Y or >Y").chamfer(0.6).val()  # no sharp edge beside the sheaths
    a, b = WINDOW[0] / 2, WINDOW[1] / 2
    cuts = [box(-a, a, y0 - 1, y1 + 1, -b, b), box(-b, b, y0 - 1, y1 + 1, -a, a)]
    for x, z in four(STAND_BOLT, STAND_BOLT):
        cuts += [rod(CLEAR, x, z, y0 - 1, y1 + 1), rod(TOOL_D, x, z, y0 - 1, y0 + SINK)]
    hole = cq.Workplane(obj=box(-18, 18, y0 - 1, y1 + 1, foot + SOCKET_H + 6, ARCH - 13)).edges("|Y").fillet(6).val()
    cuts.append(hole)
    for x in (-BASE_BOLT[0], BASE_BOLT[0]):
        cuts.append(rod(CLEAR, x, foot + BASE_BOLT[1], y0 - 1, y1 + 1))
    return p.cut(*cuts).clean()


BASE_X, BASE_Y = 60.0, (-72.0, 72.0)


def base():
    top = -AXIS_H
    p = cq.Workplane(obj=box(-BASE_X, BASE_X, *BASE_Y, top - BASE_T, top)).edges("|Z").fillet(8)
    p = p.faces(">Z").edges().chamfer(0.8).val()
    f, r = REAR + FIT, REAR - UP_T - FIT  # inner faces of the socket
    w = UP_HALF + 5
    solids = [
        box(-w, w, f, f + SOCKET_WALL, top - 1, top + SOCKET_H),
        box(-w, w, r - SOCKET_WALL, r, top - 1, top + SOCKET_H),
    ]
    for x0, x1 in ((-w, -UP_HALF - FIT), (UP_HALF + FIT, w)):
        solids.append(box(x0, x1, r, f, top - 1, top + SOCKET_H))
    for y, sign in ((f + SOCKET_WALL, 1), (r - SOCKET_WALL, -1)):
        for x in (-w, -2.5, w - 5):
            pts = [V(x, y - sign, top - 1), V(x, y + sign * 28, top - 1), V(x, y + sign * 28, top + 1),
                   V(x, y, top + SOCKET_H - 1), V(x, y - sign, top + SOCKET_H - 1)]
            solids.append(cq.Solid.extrudeLinear(cq.Wire.makePolygon(pts, close=True), [], V(5, 0, 0)))
    p = p.fuse(*solids).clean()
    cuts = []
    for x in (-BASE_BOLT[0], BASE_BOLT[0]):
        z = top + BASE_BOLT[1]
        cuts.append(rod(CLEAR, x, z, r - 10, f + 10))
        a = NUT_AF / np.sqrt(3)  # a corner points up, so the pocket needs no support
        hexagon = [(x + a * np.sin(t), z + a * np.cos(t)) for t in np.arange(6) * np.pi / 3]
        back = r - SOCKET_WALL
        cuts.append(plate_xz(hexagon, back - 1, back + NUT_DEEP))
    for y0, y1 in ((-62, -44), (-6, 58)):
        for x0, x1 in ((-28, -6), (6, 28)):
            hole = cq.Workplane(obj=box(x0, x1, y0, y1, top - BASE_T - 1, top + 1)).edges("|Z").fillet(4).val()
            cuts.append(hole)
    for x in (-52, 52):
        for y in (BASE_Y[0] + 8, BASE_Y[1] - 8):
            cuts.append(cq.Solid.makeCylinder(2.25, BASE_T + 2, V(x, y, top - BASE_T - 1)))
    return p.cut(*cuts).clean()


def coupon():
    return adapter().intersect(box(13, 40, -30, 10, -30, 30)).clean()


# --- Print poses. All but the base stand on their +Y face.
TURN = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float)
PARTS = {  # name: (builder, rotation hand -> print, places on the hand as turns about Y, use)
    "port_coupon": (coupon, TURN, [], "test piece, not part of the assembly"),
    "sheath_adapter": (adapter, TURN, [0], "stays with the hand"),
    "sheath_cap": (cap, TURN, [0, 180], "stays with the hand"),
    "stand_upright": (upright, TURN, [0], "stand"),
    "stand_base": (base, np.eye(3), [0], "stand"),
}
PETG = 1.27  # g/cm3


def location(m):
    return cq.Location(cq.Plane(tuple(m[:3, 3]), tuple(m[:3, 0]), tuple(m[:3, 2])))


def print_pose(shape, r):
    """Returns the shape on the bed and the 4x4 that puts it back in the hand frame."""
    m = np.eye(4)
    m[:3, :3] = r
    b = shape.moved(location(m)).BoundingBox()
    m[:3, 3] = (-(b.xmin + b.xmax) / 2, -(b.ymin + b.ymax) / 2, -b.zmin)
    return shape.moved(location(m)), np.linalg.inv(m)


def about_y(degrees):
    c, s = np.cos(np.radians(degrees)), np.sin(np.radians(degrees))
    return np.array([[c, 0, s, 0], [0, 1, 0, 0], [-s, 0, c, 0], [0, 0, 0, 1]])


def build():
    made = {}
    for name, (make, *_rest) in PARTS.items():
        s = make()
        if not s.isValid() or len(s.Solids()) != 1:
            raise ValueError(f"{name} must be one valid solid, got {len(s.Solids())}")
        made[name] = s.Solids()[0]
    return made


def main():
    for d in ("stl", "step"):
        (HERE / d).mkdir(exist_ok=True)
    made, parts = build(), {}
    assembly = cq.Assembly(name="hand_bench")
    for name, s in made.items():
        _, r, places, use = PARTS[name]
        q, back = print_pose(s, r)
        cq.exporters.export(cq.Workplane(obj=q), str(HERE / f"stl/{name}.stl"), tolerance=0.02, angularTolerance=0.15)
        b = q.BoundingBox()
        for i, turn in enumerate(places):
            assembly.add(turned(s, turn), name=name if len(places) == 1 else f"{name}_{'little' if turn == 0 else 'thumb'}")
        parts[name] = {
            "stl": f"stl/{name}.stl",
            "use": use,
            "quantity": max(1, len(places)),
            "print_size_mm": [round(v, 2) for v in (b.xlen, b.ylen, b.zlen)],
            "volume_cm3_each": round(s.Volume() / 1000, 3),
            "solid_petg_g_each": round(s.Volume() / 1000 * PETG, 1),
            "T_hand_from_stl": [(np.round(about_y(t) @ back, 6) + 0.0).tolist() for t in places],
        }
        print(name, parts[name]["print_size_mm"], parts[name]["volume_cm3_each"], "cm3")
    assembly.export(str(HERE / "step/hand_bench.step"))

    def solid(use):
        return round(sum(p["solid_petg_g_each"] * p["quantity"] for p in parts.values() if p["use"] == use), 1)

    manifest = {
        "units": "mm",
        "frame": "hand: +X little side, +Y to the fingertips, +Z back of the hand, wrist face y = 0",
        "transform": "p_hand = T @ [x, y, z, 1] of an STL point, one matrix per copy, rows first",
        "parts": parts,
        "solid_petg_g": {"on_the_hand": solid("stays with the hand"), "stand": solid("stand")},
        "note": "Solid mass is an upper limit. Sliced mass is in check_report.json.",
        "assembly_step": "step/hand_bench.step (hand frame, without port_coupon)",
        "interface": {
            "palm_face": "y = 0",
            "palm_screws": {"thread": "M3x10 button head, from behind", "xz": four(*PALM_BOLT), "into_palm_mm": 10 - WEB},
            "ports": {"xz": ports(), "sheath_stop_y": STOP_Y, "seat_d": SEAT_D, "line_hole_d": STOP_D},
            "clear_window_xz": WINDOW,
            "rear_face": f"y = {REAR:g}",
            "rear_screws": {"thread": f"M3 into {PILOT} mm pilots, {STAND_PILOT} mm deep", "xz": four(STAND_BOLT, STAND_BOLT)},
            "hand_axis_above_desk_mm": AXIS_H + BASE_T,
        },
    }
    text = re.sub(r"\[\s+([-\d.,\s]+?)\s+\]", lambda m: "[" + " ".join(m[1].split()) + "]", json.dumps(manifest, indent=1))
    (HERE / "manifest.json").write_text(text + "\n")


if __name__ == "__main__":
    main()
