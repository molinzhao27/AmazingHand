"""Breakaway tendon coupler: one captured magnetic link per line, with a push-tab manual release. CadQuery, mm.

    python release.py            writes stl/, step/ and release.json

Module frame: the line runs along +Y from the servo (y = 0) to the hand (y = LEN) at x = 0, z = AXIS_Z.
z = 0 is the mounting face. Shuttle frame: butt face at u = 0, body towards +u, z = 0 on the line.
The hand shuttle carries the magnet, the drive shuttle a steel M6 hex bolt whose position sets the air gap.
"""

import json
from functools import cache
from math import cos, radians, sin
from pathlib import Path

import cadquery as cq

HERE = Path(__file__).resolve().parent

# ---- bought parts, nominal
MAG_D, MAG_L = 12.0, 10.0                        # N45 disc
BOLT_K, BOLT_AF, BOLT_L, PITCH_M6 = 4.0, 10.0, 10.0, 1.0   # M6x10 full thread hex bolt, DIN 933 / ISO 4017
NUT_M = 5.0                                      # M6 nut, DIN 934 (ISO 4032 is 5.2 at most)
PIN_D, PIN_L = 3.0, 12.0                         # smooth steel dowel
LINE_D, SHEATH_OD, SHEATH_ID = 0.5, 2.0, 1.0

# ---- shuttles
W, BELOW, TOP, CAP_T = 17.2, 7.7, 6.2, 2.0       # width, underside and top from the line, cap thickness
LIP = 0.8                                        # plastic in front of the magnet: the smallest air gap
E_MAX = 3.2                                      # bolt head recess, 0 to this
HALF_POCKET, HEX_Z = 6.1, 5.15                   # half width of the big pockets, hex flats run between +-HEX_Z
WALL, PIN_SLOT, SHOULDER = 2.0, 3.2, 6.4
MAG_SLOT, WEB, NUT_SLOT, TAIL = MAG_L + 0.15, 2.2, 5.2, 7.8
HEAD_SLOT = BOLT_K + E_MAX + 0.2
TUNNEL = 2.2                                     # half width of the knot tunnel
POST_X, SCREW_X = 2.4, 5.6

HAND_PIN0 = LIP + MAG_SLOT + WALL                # front of the pin slot
DRIVE_PIN0 = HEAD_SLOT + WEB + NUT_SLOT + TAIL + WALL
HAND_L = HAND_PIN0 + PIN_SLOT + SHOULDER
DRIVE_L = DRIVE_PIN0 + PIN_SLOT + SHOULDER

# The extra 5 mm behind the drive nut separates the two tabs at maximum
# stroke, leaving room for the optional lid stop and re-arm tool.
# ---- enclosure
WIDTH, END, LEN = 24.0, 12.0, 126.0
FLOOR, SIDE_GAP, LID_GAP, LID_T = 3.0, 0.3, 0.3, 3.0
AXIS_Z = FLOOR + BELOW
BASE_TOP = AXIS_Z + TOP + CAP_T + LID_GAP
TOTAL_H = BASE_TOP + LID_T
SHEATH_SLOT, SHEATH_DEPTH, SHEATH_HEIGHT, LINE_SLOT = 2.2, 8.0, 1.75, 0.9
SLOT_X = 2.7                                     # half width of the lid slot
SCREW_XY = {"lid": ((-7.8, 6.0), (7.8, LEN - 6.0)), "mount": ((7.8, 6.0), (-7.8, LEN - 6.0))}
M3, M2, M3_AF, M2_AF = 3.4, 2.2, 5.7, 4.2
MOUNT_SEAT = 12.2                                # M3x20 stands 7.8 out of the underside
TAB_UP = 6.5                                     # release tab above the lid

# ---- travel, given as the y of the butt face
Y_OUT, Y_IN = LEN - END - HAND_L, END + DRIVE_L  # against the hand end, against the servo end
TRAVEL = Y_OUT - Y_IN
MARGIN_OUT, STROKE = 5.0, 36.0
Y_REST = Y_OUT - MARGIN_OUT                      # line fully paid out, finger straight
MARGIN_IN = TRAVEL - MARGIN_OUT - STROKE


def box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, cq.Vector(x0, y0, z0))


def cyl(p, axis, r, length):
    return cq.Solid.makeCylinder(r, length, cq.Vector(*p), cq.Vector(*axis))


def hexagon(x, y, z0, z1, af, turn=30):
    p = [(x + af / 3**0.5 * cos(radians(turn + 60 * k)), y + af / 3**0.5 * sin(radians(turn + 60 * k))) for k in range(6)]
    return cq.Workplane("XY", origin=(0, 0, z0)).polyline(p).close().extrude(z1 - z0).val()


def hex_bar(u0, u1, af):
    """Hexagon along the line with two flats facing up and down."""
    p = [(af / 3**0.5 * cos(radians(60 * k)), af / 3**0.5 * sin(radians(60 * k))) for k in range(6)]
    return cq.Workplane("XZ", origin=(0, u0, 0)).polyline(p).close().extrude(u0 - u1).val()


def trough(u0, u1, r, top=30):
    """Slot along the line, round at the bottom and open at the top."""
    return [cyl((0, u0, 0), (0, 1, 0), r, u1 - u0), box(-r, r, u0, u1, 0, top)]


def one(s):
    s = s.clean()
    assert len(s.Solids()) == 1 and s.isValid(), (len(s.Solids()), s.isValid())
    return s.Solids()[0]


# ---------------------------------------------------------------- shuttles
def rear(u0):
    """Cuts shared by both shuttles behind u0, the front of the pin slot."""
    x, back, screw = PIN_L / 2 + 0.15, u0 + PIN_SLOT + SHOULDER, u0 + PIN_SLOT + SHOULDER / 2
    r = PIN_SLOT / 2
    cuts = [cyl((-x, u0 + r, 0), (1, 0, 0), r, 2 * x), box(-x, x, u0, u0 + PIN_SLOT, 0, 30),
            box(-TUNNEL, TUNNEL, u0 - 1.0, back + 1, -TUNNEL, 2.0),          # eye, knot and line
            box(-TUNNEL, TUNNEL, u0 - 1.0, u0 + PIN_SLOT, 0, 30)]
    for s in (-1, 1):
        cuts += [cyl((s * SCREW_X, screw, -20), (0, 0, 1), M2 / 2, 40), hexagon(s * SCREW_X, screw, -20, -1.8, M2_AF)]
    return cuts


def tab(u0, z_top):
    """Upright on the shoulder, eased on top."""
    b = box(-POST_X, POST_X, u0 + PIN_SLOT, u0 + PIN_SLOT + SHOULDER, TOP - 1, z_top)
    return cq.Workplane(obj=b).faces(">Z").edges().chamfer(0.8).val()


@cache
def hand_body():
    s = box(-W / 2, W / 2, 0, HAND_L, -BELOW, TOP).fuse(tab(HAND_PIN0, TOTAL_H + TAB_UP - AXIS_Z))
    return one(s.cut(*trough(LIP, LIP + MAG_SLOT, HALF_POCKET), *rear(HAND_PIN0)))


@cache
def drive_body():
    top = TOTAL_H - 1.0 - AXIS_Z                 # stays 1 mm below the lid's face: nothing to catch a finger
    s = box(-W / 2, W / 2, 0, DRIVE_L, -BELOW, TOP).fuse(tab(DRIVE_PIN0, top))
    a, b = HEAD_SLOT + WEB, HEAD_SLOT + WEB + NUT_SLOT
    p = HALF_POCKET
    return one(s.cut(box(-p, p, -1, HEAD_SLOT, -HEX_Z, 30), box(-p, p, a, b, -HEX_Z, 30),
                     *trough(HEAD_SLOT - 1, a + 1, 3.2), *trough(b - 1, b + TAIL, 3.3), *rear(DRIVE_PIN0),
                     cyl((0, DRIVE_PIN0 + PIN_SLOT + SHOULDER / 2, top - 5), (0, 0, 1), 1.5, 9)))


def cap(u0, length, pads=()):
    """Closes the pockets. Its feet keep the dowel down; the drive cap's pads lock the bolt and nut flats."""
    s = box(-W / 2, W / 2, 0.2, length, TOP, TOP + CAP_T)
    for x in (-1, 1):
        a, b = sorted((x * (TUNNEL + 0.3), x * (PIN_L / 2 - 0.1)))
        s = s.fuse(box(a, b, u0 + 0.2, u0 + PIN_SLOT - 0.2, PIN_D / 2 + 0.15, TOP + 0.5))
    for a, b in pads:
        s = s.fuse(box(-HALF_POCKET + 0.2, HALF_POCKET - 0.2, a, b, HEX_Z, TOP + 0.5))
    gap, screw = POST_X + 0.3, u0 + PIN_SLOT + SHOULDER / 2
    s = s.cut(box(-gap, gap, u0 + PIN_SLOT - 0.3, length + 1, 0, 30))
    for x in (-SCREW_X, SCREW_X):                # M2 countersunk, 90 deg, head 3.8
        s = s.cut(cyl((x, screw, 0), (0, 0, 1), M2 / 2, 30),
                  cq.Solid.makeCone(M2 / 2, 2.1, 1.0, cq.Vector(x, screw, TOP + CAP_T - 1.0)))
    return one(s)


@cache
def hand_cap():
    return cap(HAND_PIN0, HAND_L)


@cache
def drive_cap():
    a = HEAD_SLOT + WEB
    return cap(DRIVE_PIN0, DRIVE_L, ((0.2, HEAD_SLOT - 0.2), (a + 0.2, a + NUT_SLOT - 0.2)))


# ---------------------------------------------------------------- enclosure
@cache
def base():
    s = box(-WIDTH / 2, WIDTH / 2, 0, LEN, 0, BASE_TOP)
    c = W / 2 + SIDE_GAP
    cuts = [box(-c, c, END, LEN - END, FLOOR, 60)]
    for y, d in ((0, 1), (LEN, -1)):             # outer face, inward direction
        def run(a, b, r):
            y0, y1 = sorted((y + d * a, y + d * b))
            return [cyl((0, y0, AXIS_Z), (0, 1, 0), r, y1 - y0), box(-r, r, y0, y1, AXIS_Z, 60)]
        cuts += run(-1, SHEATH_DEPTH, SHEATH_SLOT / 2) + run(SHEATH_DEPTH - 1, END + 1, LINE_SLOT / 2)
        y0, y1 = sorted((y + d * (END - 2), y + d * (END + 1)))
        cuts.append(box(-TUNNEL, TUNNEL, y0, y1, AXIS_Z - TUNNEL, 60))       # room for a knot
    for x, y in SCREW_XY["lid"]:                 # M3x20 from the lid into a nut below
        cuts += [cyl((x, y, -1), (0, 0, 1), M3 / 2, 60), hexagon(x, y, -1, 5.1, M3_AF)]
    for x, y in SCREW_XY["mount"]:
        cuts += [cyl((x, y, -1), (0, 0, 1), M3 / 2, 60), cyl((x, y, MOUNT_SEAT), (0, 0, 1), 3.1, 60)]
    return one(s.cut(*cuts))


def words(text, x, y, size, turn=90):
    t = cq.Workplane("XY").text(text, size, 2, combine=False, halign="center", valign="center", kind="bold").val()
    return t.rotate(cq.Vector(), cq.Vector(0, 0, 1), turn).translate(cq.Vector(x, y, TOTAL_H - 0.5))


def tab_y(s):
    """Centre of the release tab with s mm of line pulled in."""
    return Y_REST - s + HAND_PIN0 + PIN_SLOT + SHOULDER / 2


def lettering():
    """Tools for the 0.5 deep text and the travel scale of the release tab, in mm of line pulled in."""
    out = []
    for k in (*range(0, int(STROKE)-2, 5), int(STROKE)):
        long = k in (0, STROKE)
        out.append(box(SLOT_X - 0.1, SLOT_X + (4.5 if long else 2.5), tab_y(k) - 0.4, tab_y(k) + 0.4, TOTAL_H - 0.5, TOTAL_H + 1.5))
    out += [words("0", 9.4, tab_y(0), 4.5), words(str(int(STROKE)), 9.4, tab_y(STROKE), 4.5),
            words("PUSH TO RELEASE", -7.4, 64.0, 5.0), words("SERVO", 7.4, 30.0, 5.0)]
    tip = [(-7.4, 106.0), (-10.0, 98.0), (-7.4, 99.5), (-4.8, 98.0)]
    return out + [cq.Workplane("XY", origin=(0, 0, TOTAL_H - 0.5)).polyline(tip).close().extrude(2).val()]


@cache
def lid(marks=True):
    s = box(-WIDTH / 2, WIDTH / 2, 0, LEN, BASE_TOP, TOTAL_H)
    foot = AXIS_Z - SHEATH_SLOT / 2 + SHEATH_HEIGHT                          # presses the sheath to SHEATH_HEIGHT
    for y in (0.3, LEN - SHEATH_DEPTH + 0.3):
        s = s.fuse(box(-0.9, 0.9, y, y + SHEATH_DEPTH - 0.6, foot, BASE_TOP + 1))
    cuts = [box(-SLOT_X, SLOT_X, END - 0.3, LEN - END + 0.3, 0, 60)]
    cuts += [cyl((x, y, 0), (0, 0, 1), M3 / 2, 60) for x, y in SCREW_XY["lid"]]
    cuts += [cyl((x, y, 0), (0, 0, 1), 3.1, 60) for x, y in SCREW_XY["mount"]]
    cuts += lettering() if marks else []
    return one(s.cut(*cuts))


# ---------------------------------------------------------------- bought parts and placement
def magnet():
    return cyl((0, LIP, 0), (0, 1, 0), MAG_D / 2, MAG_L)      # the pull keeps it against the lip


def bolt(e):
    head = hex_bar(e, e + BOLT_K, BOLT_AF)
    return one(head.fuse(cyl((0, e + BOLT_K, 0), (0, 1, 0), 3.0, BOLT_L)))


def nut():
    a = HEAD_SLOT + WEB
    return one(hex_bar(a, a + NUT_M, BOLT_AF).cut(cyl((0, a - 1, 0), (0, 1, 0), 3.0, NUT_M + 2)))


def pin(u0):
    return cyl((-PIN_L / 2, u0 + PIN_SLOT - PIN_D / 2, 0), (1, 0, 0), PIN_D / 2, PIN_L)  # pulled to the rear


def cap_screws(u0):
    u = u0 + PIN_SLOT + SHOULDER / 2
    out = []
    for x in (-SCREW_X, SCREW_X):
        s = cyl((x, u, TOP + CAP_T - 12), (0, 0, 1), 1.0, 11.5)
        out += [one(s.fuse(cq.Solid.makeCone(1.0, 1.9, 0.9, cq.Vector(x, u, TOP + CAP_T - 0.95)))),
                hexagon(x, u, -3.4, -1.8, 4.0).cut(cyl((x, u, -9), (0, 0, 1), 1.0, 20))]
    return out


def screw(x, y, seat):
    return one(cyl((x, y, seat - 20), (0, 0, 1), 1.5, 20).fuse(cyl((x, y, seat), (0, 0, 1), 2.85, 1.65)))


def eye(u0):
    """Envelope of the tied eye and knot, for clearance only."""
    p = u0 + PIN_SLOT - PIN_D / 2
    ring = cyl((-0.4, p, 0), (1, 0, 0), PIN_D / 2 + 0.55, 0.8).cut(cyl((-1, p, 0), (1, 0, 0), PIN_D / 2, 2))
    return ring, cyl((0, p + 4.5, 0), (0, 1, 0), 1.5, 3.0), cyl((0, p + 2, 0), (0, 1, 0), 0.5, 3.0)


def place(s, side, y):
    """Shuttle frame to module frame with the butt face at y."""
    s = s if side == "hand" else s.rotate(cq.Vector(), cq.Vector(0, 0, 1), 180)
    return s.translate(cq.Vector(0, y, AXIS_Z))


def shuttle(side, e=1.0):
    u0 = HAND_PIN0 if side == "hand" else DRIVE_PIN0
    core = {"hand_body": hand_body(), "hand_cap": hand_cap(), "magnet": magnet()} if side == "hand" else \
           {"drive_body": drive_body(), "drive_cap": drive_cap(), "bolt": bolt(e), "nut": nut()}
    return core | {f"{side}_pin": pin(u0)} | {f"{side}_m2_{i}": s for i, s in enumerate(cap_screws(u0))}


# A loose lid nut may otherwise drop all the way to the mounting plate,
# leaving just 0.2 mm of thread. The open bore avoids a second threaded nut
# which could jam when the two thread starts do not line up.
SEAT_HEIGHT = 2.24  # 14 layers at 0.16 mm
def seat():
    return one(cyl((0, 0, 0), (0, 0, 1), 2.65, SEAT_HEIGHT).cut(
               cyl((0, 0, -1), (0, 0, 1), 1.85, SEAT_HEIGHT + 2)))


def assembly(y_hand, y_drive, e=1.0, marks=False):
    parts = {"base": base(), "lid": lid(marks)}
    parts |= {n: place(s, "hand", y_hand) for n, s in shuttle("hand").items()}
    parts |= {n: place(s, "drive", y_drive) for n, s in shuttle("drive", e).items()}
    for i, (x, y) in enumerate(SCREW_XY["lid"]):
        parts[f"seat_{i}"] = seat().translate((x, y, 0))
        parts |= {f"lid_m3_{i}": screw(x, y, TOTAL_H), f"lid_nut_{i}": hexagon(x, y, 2.7, 5.1, 5.5).cut(cyl((x, y, 0), (0, 0, 1), 1.5, 9))}
    for i, (x, y) in enumerate(SCREW_XY["mount"]):
        parts[f"mount_m3_{i}"] = screw(x, y, MOUNT_SEAT)
    return parts


# name: (shape, turn to print, orientation)
PRINTED = {
    "seat": (seat, None, "flat beneath each lid nut"),
    "base": (base, None, "floor on the bed"),
    "lid": (lid, 180, "face with the text on the bed"),
    "hand_body": (hand_body, None, "flat side on the bed, tab up"),
    "hand_cap": (hand_cap, 180, "countersinks on the bed, feet up"),
    "drive_body": (drive_body, None, "flat side on the bed"),
    "drive_cap": (drive_cap, 180, "countersinks on the bed, feet up"),
}

BOM = [  # item, one module, use
    ("Disc magnet 12 x 10 mm, N45, nickel plated (supermagnete S-12-10-N or equal)", 1, "in the hand shuttle, behind 0.8 mm of plastic"),
    ("M6x10 hex bolt, full thread, plain or zinc-plated STEEL. Not stainless", 1, "adjustable armature. Must stick firmly to the magnet"),
    ("M6 hex nut, steel, 10 across flats, 5 high", 1, "holds the armature"),
    ("Smooth dowel 3 x 12 mm, steel", 2, "one eye of line each"),
    ("M2x12 countersunk screw", 4, "caps"),
    ("M2 hex nut", 4, "caps"),
    ("M3x20 button head screw", 4, "2 for the lid, 2 to mount"),
    ("M3 hex nut", 4, "2 for the lid, 2 under the mounting plate"),
]


def printed(name, marks=True):
    shape, turn, _ = PRINTED[name]
    s, plain = (lid(marks), lid(False)) if name == "lid" else (shape(),) * 2
    if turn:
        s, plain = (q.rotate(cq.Vector(), cq.Vector(0, 1, 0), turn) for q in (s, plain))
    b = plain.BoundingBox()                      # letters loosen the box a little
    return s.translate(cq.Vector(-(b.xmin + b.xmax) / 2, -(b.ymin + b.ymax) / 2, -b.zmin))


def interface():
    r = lambda v: round(v, 3)
    return {
        "units": "mm, N",
        "status": "CAD, calculation and slicer only. Nothing printed, assembled, pulled or connected.",
        "frame": "line along +Y from servo (y = 0) to hand, x = 0 on the line, z = 0 mounting face",
        "envelope": {"width": WIDTH, "length": LEN, "height_lid": r(TOTAL_H), "height_tab": r(TOTAL_H + TAB_UP), "rack_pitch": 28.0},
        "line": {"x": 0.0, "z": r(AXIS_Z), "servo_face_y": 0.0, "hand_face_y": LEN},
        "sheath_seat": {"slot": SHEATH_SLOT, "depth": SHEATH_DEPTH, "pressed_height": SHEATH_HEIGHT, "line_slot": LINE_SLOT,
                        "stop_y": {"servo": SHEATH_DEPTH, "hand": LEN - SHEATH_DEPTH}},
        "mount": {"screw": "M3x20 from above, 7.8 below the module: plate 3 to 5 thick plus nut",
                  "holes_xy": [list(p) for p in SCREW_XY["mount"]], "clear_hole": M3,
                  "lid_nut_seat_height_mm": SEAT_HEIGHT,
                  "lid_nuts_xy_kept_in_by_the_plate": [list(p) for p in SCREW_XY["lid"]]},
        "travel": {"total": r(TRAVEL), "useful": STROKE, "spare_hand_end": MARGIN_OUT, "spare_servo_end": r(MARGIN_IN),
                   "tab_centre_y_at_0": r(tab_y(0)), f"tab_centre_y_at_{int(STROKE)}": r(tab_y(STROKE))},
        "shuttle_length": {"hand": r(HAND_L), "drive": r(DRIVE_L)},
        "magnet_nearest_servo_face": r(Y_IN + LIP),
        "bom_one_module": [{"item": i, "qty": q, "use": u} for i, q, u in BOM],
        "parts": {},
    }


def main():
    for d in ("stl", "step"):
        (HERE / d).mkdir(exist_ok=True)
    data = interface()
    for name, (_, _, how) in PRINTED.items():
        s = printed(name)
        cq.exporters.export(cq.Workplane(obj=s), str(HERE / f"stl/{name}.stl"), tolerance=0.02, angularTolerance=0.15)
        plain = printed(name, False)             # STEP and size: lid without its text
        cq.exporters.export(cq.Workplane(obj=plain), str(HERE / f"step/{name}.step"))
        b = plain.BoundingBox()
        data["parts"][name] = {"qty": 2 if name == "seat" else 1, "size_mm": [round(v, 2) for v in (b.xlen, b.ylen, b.zlen)], "solid_cm3": round(s.Volume() / 1000, 2), "orientation": how}
        print(name, data["parts"][name])
    a = cq.Assembly(name="release_module")
    for n, s in assembly(Y_REST, Y_REST).items():
        a.add(s, name=n)
    a.export(str(HERE / "step/release_module.step"))
    (HERE / "release.json").write_text(json.dumps(data, indent=1) + "\n")
    print("length", LEN, "travel", round(TRAVEL, 2), "shuttles", round(HAND_L, 2), round(DRIVE_L, 2), "height", round(TOTAL_H, 2))


if __name__ == "__main__":
    main()
