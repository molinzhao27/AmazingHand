"""Printed desk drive rack for the bottle grip: 4 x MG996R (14 mm) and 6 x MG90S (6.75 mm). CadQuery, mm.

Rack frame: X across the lanes as in shopping/budget/motion.csv, +Y from the drives to the wrist, Z up.
Y = 0 is the front face of the four large drives in the RUN position. Z = 0 is the top of the base board.
Module frame: servo shaft at x = y = 0, z = 0 on the sled. Line leaves the drum at x = +r along +Y.
Seen from above a drum turns clockwise to pull. No electronics and no motion commands live here.
"""

import csv
import json
from math import cos, radians, sin
from pathlib import Path

import cadquery as cq

HERE = Path(__file__).resolve().parent
PERSONAL = HERE.parents[2]

# ---- servos. y = distance from the shaft, + towards the hand. z from the UNDERSIDE of the ears.
# status of every number is in README.md. Put caliper readings in measured.json to override and rebuild.
SERVO = {
    "large": dict(body_w=19.7, body_l=40.7, shaft_to_front=10.35, hole_front=14.75, hole_back=-34.75,
                  hole_x=5.0, ear_w=18.6, ear_front=17.0, ear_back=-37.0, ear_t=2.5, below=28.5, case_top=10.5,
                  horn_face=16.0, horn_t=2.5, horn_r=11.0, hub_r=4.7),
    "small": dict(body_w=12.2, body_l=22.8, shaft_to_front=6.1, hole_front=8.85, hole_back=-19.45,
                  hole_x=0.0, ear_w=12.2, ear_front=11.1, ear_back=-21.7, ear_t=2.5, below=18.5, case_top=10.5,
                  horn_face=15.0, horn_t=1.6, horn_r=10.5, hub_r=3.6),
}
if (HERE / "measured.json").exists():
    for _k, _v in json.loads((HERE / "measured.json").read_text()).items():
        SERVO[_k].update(_v)
HORN_RANGE = {"large": (14.5, 17.5), "small": (13.5, 16.5)}  # horn face above ear underside taken up by shims
SHIMS = (0.5, 1.0, 1.5)

# ---- line, fits, screws
LINE_D, SHEATH_OD = 0.5, 2.0
M3, M3_PILOT, M3_HEAD = 3.4, 2.62, 6.2
M2, M2_PILOT, M2_SLOT, M2_HEAD = 2.3, 1.7, 1.6, 4.4
SHEATH_BORE, LINE_BORE = 2.2, 1.2

# ---- wood and heights
BASE_T, SLED_T, GAP = 12.0, 6.0, 3.5
SLED_TOP = GAP + SLED_T
LINE_Z = 60.0
UNIT_H = 10.7  # line above the mounting face of any lane unit. Same as hardware/release
DECK_Z = LINE_Z - UNIT_H

# ---- drums
DRUM = {
    "large": dict(r=14.0, flange=15.75, low=2.6, top=2.6, bore=4.25, bore_top=10.0, half=17.75),
    "small": dict(r=6.75, flange=9.2, low=5.6, top=1.5, bore=2.3, bore_top=6.5, half=14.5),  # why 6.75: ../short_lanes
}
GROOVE, RUN_GAP, PRE_DEG = 1.2, 0.45, 60.0
SHAFT_DX = {"large": 14.0, "small": 5.0}  # shaft to lane centre. Small lines leave 1.75 mm beside the lane and run in
KNOT_HOLE, KNOT_D, KNOT_T = 1.4, 3.6, 2.2
SLOT = {"large": (6.0, 9.3), "small": (5.6, 7.7)}  # radii of the horn screws

for _k, _d in DRUM.items():
    _d["floor"] = _d["r"] - LINE_D / 2
    _d["line"] = _d["low"] + GROOVE / 2
    _d["h"] = _d["low"] + GROOVE + (_d["flange"] - _d["floor"]) + _d["top"]
    _d["face"] = LINE_Z - _d["line"] - SLED_TOP            # horn face in the module frame
    _d["shelf"] = _d["face"] - HORN_RANGE[_k][1]           # ear shelf in the module frame
    _d["well"] = _d["flange"] + RUN_GAP
GUARD = {  # module frame. low = underside, relief = raised underside over the servo case
    "large": dict(low=42.8, relief=46.6, y=(-28.0, 26.0), screws=[(-15, -23), (6, 21.8)], arm=0.0),
    "small": dict(low=39.0, relief=43.4, y=(-22.5, 20.0), screws=[(-11.5, -17.8), (1.5, 16.2)], arm=12.0),
}
FEET = {"large": [(-14, -11.5), (14, 6.5)], "small": [(-11, -8.5), (11, 1.0)]}  # two on a diagonal
GUARD_GRIP = 4.0
REAR = {"large": -38.6, "small": -22.5}

# ---- lanes
PITCH = 36.0
ROWS = [r for r in csv.DictReader((PERSONAL / "shopping/budget/motion.csv").open()) if r["case"] == "nominal"]
LANES = [dict(lane=int(r["lane"]), channel=r["channel"], x=float(r["exit_x"]), wrist=(float(r["wrist_x"]), float(r["wrist_z"])),
              kind={"MG996R": "large", "MG90S": "small"}[r["candidate"]]) for r in ROWS]
LONG = {"index_flex": -6.1, "middle_flex": -2.7, "ring_flex": 2.7, "little_flex": 6.1}  # wrist x of the added knuckle line
ASSIST_Z, ASSIST_STOP_Y, MAIN_STOP_Y = -3.6, 8.7, -2.5                                   # hand frame, from the assist-path work
SHAFT_Y = {"large": -GUARD["large"]["y"][1]}
SHAFT_Y["small"] = SHAFT_Y["large"] + REAR["large"] - 0.8 - GUARD["small"]["y"][1]

# ---- sled
SLACK = 40.0
SLED_X, SLED_Y = 188.0, (-110.5, -1.0)
RAIL_Y = (-68.0, 44.3)
RAIL_FLOOR, NUT_AF = 4.0, 5.7
CBORE = (8.0, 3.5)  # under the base, for heads, washers and glide nuts. The board then lies flat
RAIL_SCREWS = (-58.0, -12.0, 34.0)
PIN_D, PIN_HOLE, PIN_XY = 12.0, 12.5, (30.0, -92.0)
TIES = [(x, -100.0) for x in (-20.0, -12.0, 88.0, 96.0)]  # cable tie holes for the servo leads, clear of the glides
BASE_XY = (-200.0, 200.0, -220.0, 491.1)
POWER = dict(x=(-60.0, 60.0), y=(-210.0, -130.0), z=(0.0, 35.0))  # reserved for ../power, nothing of this rack enters it
GLIDES = [(-32.0, -45.0), (76.0, -45.0)]  # clear of every foot screw over the whole slide

# ---- lane stations. The release bay has the footprint and holes of hardware/release, so either unit fits it
BAY_L, BAY_HOLES = 126.0, ((7.8, 6.0), (-7.8, 120.0))
LINK_Y0 = 44.0
EQ = json.loads((HERE / "equalizer_interface.json").read_text())  # snapshot of ../equalizer/interface.json
EQ_BODY, EQ_LINE = EQ["body_mm"], EQ["ports"]["drum_line"]["xyz"]
EQ_SCREWS = [tuple(p) for p in EQ["screws_M3_through"]["xy"]]
EQ_MIRROR = {n + "_flex" for n in EQ["lanes"]["mirrored"]}
EQ_LIFT = UNIT_H - EQ_LINE[2]
EQ_Y0 = 56.0  # leaves the clamp screw and the slackened sled apart
EQ_ROWS = tuple(sorted({EQ_Y0 + y for _, y in EQ_SCREWS}))
A_ROWS = (LINK_Y0 + BAY_HOLES[0][1], EQ_ROWS[0])
B_ROWS = (LINK_Y0 + BAY_HOLES[1][1], EQ_ROWS[1])
C_ROWS = (EQ_ROWS[2],)
STATIONS = [("beam_a", A_ROWS), ("beam_b", B_ROWS), ("beam_c", C_ROWS)]
C_Y = C_ROWS[0]
PORT_D, PORT_W, SEAT, PORT_GRIP = 15.0, 23.0, 10.0, 3.0
SEAT_Y, PORT_FRONT = C_Y + PORT_D / 2 - SEAT, C_Y + PORT_D / 2
SLOT_X = (6.6, 12.6)  # screw centres either side of the lane, every unit fits
BEAM_D = {"beam_a": 21.0, "beam_b": 19.0, "beam_c": 18.0}
FOOT_X = (-2, -1, 1, 2)
FAN = dict(straight_out=18.0, curve=300.0, straight_in=25.0, adapter_depth=17.5)  # as budget/motion.py
FAN_START = EQ_Y0 + EQ["ports"]["main"]["xyz"][1]  # match bench_fit, 2.5 mm behind single ports
WRIST_Y = FAN_START + FAN["straight_out"] + FAN["curve"] + FAN["straight_in"] + FAN["adapter_depth"] - MAIN_STOP_Y


# ---------------------------------------------------------------- helpers
def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane(cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, cq.Vector(x0, y0, z0)))


def cyl(x, y, z0, z1, r):
    return cq.Workplane(cq.Solid.makeCylinder(r, z1 - z0, cq.Vector(x, y, z0)))


def cone(z0, z1, r0, r1, x=0, y=0):
    return cq.Workplane(cq.Solid.makeCone(r0, r1, z1 - z0, cq.Vector(x, y, z0)))


def ycyl(x, z, y0, y1, r):
    return cq.Workplane(cq.Solid.makeCylinder(r, y1 - y0, cq.Vector(x, y0, z), cq.Vector(0, 1, 0)))


def slot(x0, y0, x1, y1, z0, z1, w):
    """Vertical obround between two centres (parallel to x or y)."""
    r = w / 2
    s = cyl(x0, y0, z0, z1, r)
    if (x0, y0) == (x1, y1):
        return s
    b = box(min(x0, x1), max(x0, x1), y0 - r, y0 + r, z0, z1) if y0 == y1 else box(x0 - r, x0 + r, min(y0, y1), max(y0, y1), z0, z1)
    return s.union(cyl(x1, y1, z0, z1, r)).union(b)


def cut(s, *tools):
    for t in tools:
        s = s.cut(t)
    return s


def join(s, *more):
    for t in more:
        s = s.union(t)
    return s


def polar(r, deg):
    return r * cos(radians(deg)), r * sin(radians(deg))


# ---------------------------------------------------------------- drive modules
def drum(kind):
    """Origin on the horn face. The knot sits at angle 0 in this frame."""
    d = DRUM[kind]
    z1 = d["low"] + GROOVE
    z2 = z1 + d["flange"] - d["floor"]
    s = join(cyl(0, 0, 0, d["low"], d["flange"]), cyl(0, 0, 0, d["h"], d["floor"]),
             cone(z1, z2, d["floor"], d["flange"]), cyl(0, 0, z2, d["h"], d["flange"]))
    s = s.cut(cyl(0, 0, -1, d["h"] + 1, d["bore"]))
    kr = d["floor"] - 0.35
    s = cut(s, cyl(kr, 0, d["low"], d["h"] + 1, KNOT_HOLE / 2), cyl(kr - 0.4, 0, d["h"] - KNOT_T, d["h"] + 1, KNOT_D / 2))
    a, b = SLOT[kind]
    if kind == "large":  # M2 through the drum and the round horn, nut below the horn
        for k in range(4):
            s = s.cut(slot(a, 0, b, 0, -1, 20, M2).union(slot(a, 0, b, 0, d["h"] - 3.0, 20, M2_HEAD)).rotate((0, 0, 0), (0, 0, 1), 45 + 90 * k))
    else:                # M2 from below, cutting a thread in the two walls of a narrow blind slot
        for k in range(2):
            s = s.cut(slot(a, 0, b, 0, -1, 5.0, M2_SLOT).rotate((0, 0, 0), (0, 0, 1), 90 + 180 * k))
    return s


def drum_angle(phi):
    """Rotation of the drum in the module frame after phi degrees of pull."""
    return -PRE_DEG - phi


def cradle(kind):
    d, v, g = DRUM[kind], SERVO[kind], GUARD[kind]
    h, shelf, top = d["half"], d["shelf"], g["low"]
    y0, y1 = REAR[kind], g["y"][1]
    front = v["shaft_to_front"] + 0.7
    back = v["shaft_to_front"] - v["body_l"] - 0.7
    bw = v["body_w"] / 2 + 0.4
    s = box(-h, h, y0, y1, 0, 4).union(box(-h, h, front, y1, 0, shelf)).union(box(-h, h, y0, back, 0, shelf))
    wall = v["ear_front"] + 0.8
    if kind == "large":
        s = s.union(box(-h, h, wall, y1, shelf - 1, top))
        for sx in (-1, 1):
            s = s.union(box(*sorted((sx * 12.4, sx * h)), g["y"][0], g["y"][0] + 10, 0, top))
    else:  # keep the front wall outside the horn arm sweep
        s = s.union(box(-h, h, 12.2, y1, shelf - 1, top))
        for sx in (-1, 1):
            s = s.union(box(*sorted((sx * 8.7, sx * h)), y0, y0 + 9.4, 0, top))
    s = s.cut(box(-bw, bw, back, front, -1, shelf + 1))                                       # body
    lx0, lx1 = -min(7.0, h - 7), h - 3.2
    s = cut(s, box(lx0, lx1, front - 0.1, y1 - 4.0, 4, 18.5), box(lx0, lx1, y0 - 1, back + 0.1, 4, 18.5))  # lead turns back beside the case and leaves at the rear
    pz = (M3_PILOT, 11) if kind == "large" else (M2_PILOT, 9)
    for y in (v["hole_front"], v["hole_back"]):
        for x in {v["hole_x"], -v["hole_x"]}:
            s = s.cut(slot(x, y - 0.7, x, y + 0.7, shelf - pz[1], shelf + 1, pz[0]))
    for x, y in g["screws"]:
        s = s.cut(cyl(x, y, top - 10, top + 1, M3_PILOT / 2))
    for x, y in FEET[kind]:
        s = s.cut(cyl(x, y, -1, 5, M3 / 2))
    return s


def guard(kind):
    d, g = DRUM[kind], GUARD[kind]
    h, (y0, y1) = d["half"], g["y"]
    roof = d["face"] + d["h"] + 1.0
    top = roof + 2.4
    s = box(-h, h, y0, y1, g["low"], top).edges("|Z").chamfer(1.0)
    s = cut(s, cyl(0, 0, 0, roof, d["well"]), cyl(0, 0, roof - 1, top + 1, d["bore_top"]))
    if g["arm"]:
        s = s.cut(cyl(0, 0, 0, d["face"] + 0.7, g["arm"]))
    bw = SERVO[kind]["body_w"] / 2 + 1.0
    s = s.cut(box(-bw, bw, y0 - 1, 0, 0, g["relief"]))
    lz = d["face"] + d["line"]
    s = s.cut(box(d["r"] - 1.0, d["r"] + 1.0, 0, y1 + 1, 0, lz + 2.0))                           # line exit, open below
    for x, y in g["screws"]:
        s = cut(s, cyl(x, y, 0, 99, M3 / 2), cyl(x, y, g["low"] + GUARD_GRIP, 99, M3_HEAD / 2))
    for deg in (-PRE_DEG, -PRE_DEG - 150):                                                      # released / 150 degrees
        x, y = polar(d["bore_top"], deg)
        s = s.cut(cyl(x, y, top - 0.8, top + 1, 0.8))
    return s


def shim(kind, t):
    v = SERVO[kind]
    w, y0, y1 = v["ear_w"] / 2, 0.9 + v["shaft_to_front"], v["ear_front"]
    s = box(-w, w, y0, y1, 0, t)
    for x in {v["hole_x"], -v["hole_x"]}:
        s = s.cut(slot(x, v["hole_front"] - 0.6, x, v["hole_front"] + 0.6, -1, t + 1, 3.6 if kind == "large" else 2.4))
    return s


def centre_plug(kind):
    r = DRUM[kind]["bore"] - 0.08
    h = DRUM[kind]["h"]
    return join(cone(0, r - 0.8, 0.8, r), cyl(0, 0, r - 0.8, h + 6, r), cyl(0, 0, h + 6, h + 12, r + 3))


# ---------------------------------------------------------------- sled
def rail(side):
    """side = +1 right, -1 left. Ledge below, lip above, stop at the front."""
    y0, y1 = RAIL_Y
    w = SLED_X + 0.4
    top = SLED_TOP + 0.4 + 4
    s = join(box(w, w + 10, y0, y1, 0, top), box(w - 8.4, w + 1, y0, y1, 0, GAP), box(w - 5.4, w + 1, y0, y1, SLED_TOP + 0.4, top),
             box(w - 8.4, w + 1, SLED_Y[1] + SLACK + 0.3, y1, 0, top))
    for y in RAIL_SCREWS:
        s = cut(s, cyl(w + 5, y, -1, top + 1, M3 / 2), cq.Workplane("XY", origin=(w + 5, y, RAIL_FLOOR)).polygon(6, NUT_AF / cos(radians(30))).extrude(top))
    return s if side > 0 else s.mirror("YZ")


def glide():
    s = box(-8, 8, -14, 14, 0, GAP)
    for y in (-9, 9):
        s = cut(s, cyl(0, y, -1, 9, M2 / 2), cyl(0, y, 1.0, 9, M2_HEAD / 2))
    return s


def pull_pin():
    """Axis along Z, tip at z = 0. Printed lying on its flat."""
    n = BASE_T + GAP + SLED_T
    r = PIN_D / 2
    s = join(cone(0, 1.5, r - 1.5, r), cyl(0, 0, 1.5, n + 1, r), cyl(0, 0, n + 1, n + 5, 9), box(-9, 9, -6, 6, n + 5, n + 14),
             cq.Workplane(cq.Solid.makeCylinder(15, 12, cq.Vector(0, -6, n + 25), cq.Vector(0, 1, 0))))
    s = s.cut(ycyl(0, n + 25, -9, 9, 10.5))
    return s.intersect(box(-20, 20, -20, 5.0, -1, 99))


# ---------------------------------------------------------------- lane supports and units
def beam(name):
    """Five lanes wide, centred on lane 3 of 5. Printed on its side. Units bolt to the slots in the top."""
    dy, w = BEAM_D[name] / 2, 2.5 * PITCH - 0.25
    rows = dict(STATIONS)[name]
    mid = sum(rows) / len(rows)
    s = box(-w, w, -dy, dy, 0, DECK_Z)
    for k in range(5):
        x = (k - 2) * PITCH
        lo, hi = (-w + 4 if k == 0 else x - 16), (w - 4 if k == 4 else x + 16)
        s = s.cut(box(lo, hi, -dy - 1, dy + 1, 4, DECK_Z - 6))
        for y in (q - mid for q in rows):
            for sx in (-1, 1):
                s = s.cut(slot(x + sx * SLOT_X[0], y, x + sx * SLOT_X[1], y, DECK_Z - 7, DECK_Z + 1, M3))
    for k in FOOT_X:
        s = s.cut(cyl(k * PITCH, 0, -1, 5, M3 / 2))
    return s


def port_block():
    """Sheath seat for a lane without an equalizer. Unit frame: z = 0 mounting face, y = 0 screw row."""
    y0, y1, w = -PORT_D / 2, PORT_D / 2, PORT_W / 2
    s = box(-w, w, y0, y1, 0, UNIT_H + 5)
    s = cut(s, ycyl(0, UNIT_H, y0 - 1, y1 + 1, LINE_BORE / 2), ycyl(0, UNIT_H, y1 - SEAT, y1 + 1, SHEATH_BORE / 2),
            cq.Workplane(cq.Solid.makeCone(1.6, LINE_BORE / 2, 1.0, cq.Vector(0, y0, UNIT_H), cq.Vector(0, 1, 0))),
            cyl(0, 3.5, UNIT_H, 99, M2_PILOT / 2))
    for x in (-8, 8):
        s = cut(s, cyl(x, 0, -1, 99, M3 / 2), cyl(x, 0, PORT_GRIP, 99, M3_HEAD / 2))
    return s


def eq_spacer():
    """Lifts the equalizer so its drum line port meets the rack line. One under each screw row."""
    s = box(-17, 17, -4.4, 4.4, 0, EQ_LIFT)
    return cut(s, slot(-13.0, 0, -12.5, 0, -1, 9, M3), slot(1.9, 0, 6.5, 0, -1, 9, M3))


SHUTTLE = dict(l=15.0, w=10.8, z0=3.3, z1=15.7, pin=3.5)
LINK_CC = 20.0
TRAY = (12.0, 114.0)  # walls. Room for a 48 mm stroke, more than a large drum moves in 180 degrees
TRAY_IN = (TRAY[0] + 3.0, TRAY[1] - 3.0)
STROKE = TRAY_IN[1] - TRAY_IN[0] - 2 * SHUTTLE["l"] - (LINK_CC - 2 * SHUTTLE["pin"])
TRAY_LID = [(-9.8, 28.0), (9.8, 98.0)]


def link_base():
    """Guarded slide for the replaceable link. y = 0 at the drive end, x = 0 on the line."""
    y0, y1 = TRAY
    s = box(-12, 12, 0, BAY_L, 0, 3).union(box(-8.2, 8.2, y0, y1, 0, 16.2))
    for x, y in TRAY_LID:
        s = s.union(box(*sorted((x / 9.8 * 7, x / 9.8 * 12.4)), y - 4, y + 4, 0, 16.2))
    s = s.cut(box(-5.7, 5.7, *TRAY_IN, 3, 99))
    s = s.cut(box(-0.9, 0.9, -1, BAY_L + 1, UNIT_H - 1.2, 99))                                  # line drops in from above
    for x, y in TRAY_LID:
        s = s.cut(cyl(x, y, 5, 99, M3_PILOT / 2))
    for x, y in BAY_HOLES:
        s = cut(s, cyl(x, y, -1, 9, M3 / 2))
    for k in range(5):                                                                          # 0, 9, 18, 27, 36 mm of pull
        y = TRAY_IN[1] - 3 - SHUTTLE["l"] - 9 * k                                               # rear face of the hand shuttle
        s = s.cut(box(5, 9, y - 0.3, y + 0.3, 15.6, 99))
    return s


def link_lid():
    y0, y1 = TRAY
    s = box(-8.2, 8.2, y0, y1, 0, 2.4)
    for x, y in TRAY_LID:
        s = s.union(box(*sorted((0, x / 9.8 * 12.4)), y - 4, y + 4, 0, 2.4))
    s = s.cut(slot(0, y0 + 10, 0, y1 - 10, -1, 9, 5.0))
    for x, y in TRAY_LID:
        s = s.cut(cyl(x, y, -1, 9, M3 / 2))
    return s.translate((0, -y0, 0))


def shuttle():
    """Line knot at the outer end (-Y), M2 post for the replaceable loop at the inner end (+Y). z from the unit base."""
    q = SHUTTLE
    w, z = q["w"] / 2, UNIT_H
    s = box(-w, w, 0, q["l"], q["z0"], q["z1"])
    s = cut(s, ycyl(0, z, -1, 5, LINE_BORE / 2 + 0.1), cyl(0, 5.0, z - 2, 99, 2.2))               # knot pocket, open above
    s = s.cut(box(-0.7, 0.7, -1, 5, z, 99))                                                      # line drops in
    s = s.cut(box(-3.4, 3.4, q["l"] - 7.0, q["l"] + 1, z - 1.5, z + 1.5))                         # room for the loop
    y = q["l"] - q["pin"]
    return cut(s, cyl(0, y, z, 99, 1.05), cyl(0, y, q["z0"] + 0.8, z, M2_PILOT / 2))


def gauge_eye():
    """Pull eye for a hanging scale: braid through the small hole, scale hook in the large one."""
    s = box(-5.4, 5.4, 0, 26, 0, 5).edges("|Z").chamfer(2)
    return cut(s, cyl(0, 19, -1, 9, 3.0), cyl(0, 5.0, -1, 9, 0.9))


def coupon():
    s = box(0, 74, 0, 16, 0, 11)
    for i, d in enumerate((2.55, M3_PILOT, 2.7)):
        s = s.cut(cyl(6 + 8 * i, 4.5, 1, 12, d / 2))
    for i, d in enumerate((1.6, M2_PILOT, 1.8)):
        s = s.cut(cyl(6 + 8 * i, 11.8, 1, 12, d / 2))
    for i, d in enumerate((1.5, M2_SLOT, 1.7)):
        s = s.cut(slot(29 + 8 * i, 3.5, 29 + 8 * i, 5.5, 5, 12, d))
    for i, d in enumerate((2.1, SHEATH_BORE, 2.3)):
        s = cut(s, cyl(29 + 8 * i, 11.8, 1, 12, d / 2), cyl(29 + 8 * i, 11.8, -1, 12, LINE_BORE / 2))
    for i, d in enumerate((LINE_BORE, KNOT_HOLE)):
        s = s.cut(cyl(54 + 8 * i, 4.5, -1, 12, d / 2))
    for row, y in ((0, 8.2),):
        for i in range(3):
            for n in range(i + 1):
                s = s.cut(box(5 + 8 * i + 1.3 * n, 5.6 + 8 * i + 1.3 * n, y - 0.8, y + 0.8, 10.4, 12))
    return s


# ---------------------------------------------------------------- dummies for checks and pictures
def servo(kind, horn_face=None):
    """Envelope in the module frame, sitting on its shims so that the horn face is at the design height."""
    d, v = DRUM[kind], SERVO[kind]
    e = d["face"] - (horn_face or v["horn_face"])
    w, f = v["body_w"] / 2, v["shaft_to_front"]
    s = join(box(-w, w, f - v["body_l"], f, e - v["below"], e + v["case_top"] - 1),
             box(-v["ear_w"] / 2, v["ear_w"] / 2, v["ear_back"], v["ear_front"], e, e + v["ear_t"]),
             cyl(0, 0, e, e + v["case_top"], w))
    return s


def horn(kind):
    d, v = DRUM[kind], SERVO[kind]
    f = d["face"]
    s = cyl(0, 0, f - v["horn_face"] + v["case_top"] + 0.2, f, v["hub_r"])
    if kind == "large":
        s = s.union(cyl(0, 0, f - v["horn_t"], f, v["horn_r"]))
        for k in range(4):
            x, y = polar(7.6, 45 + 90 * k)
            s = s.union(cyl(x, y, f - v["horn_t"] - 2.0, f, 2.3))
    else:
        s = s.union(box(-2.6, 2.6, -v["horn_r"], v["horn_r"], f - v["horn_t"], f))
        for sy in (-1, 1):
            s = s.union(cyl(0, 6.6 * sy, f - v["horn_t"] - 2.0, f, 1.9))
    return s


def sled(state=0.0):
    s = box(-SLED_X, SLED_X, *SLED_Y, GAP, SLED_TOP)
    for x, y in [(a, b) for _, a, b, _ in sled_holes() if _ != "pin"]:
        s = s.cut(cyl(x, y, 0, 20, M3 / 2))
    return s.cut(cyl(*PIN_XY, 0, 20, PIN_HOLE / 2)).translate((0, state, 0))


def shaft(lane):
    return lane["x"] - SHAFT_DX[lane["kind"]], SHAFT_Y[lane["kind"]]


def sled_holes():
    """part, x, y, use  (rack frame, RUN position)."""
    out = []
    for q in LANES:
        sx, sy = shaft(q)
        out += [(f"lane {q['lane']} {q['channel']}", sx + x, sy + y, "module foot") for x, y in FEET[q["kind"]]]
    return out + [("lead tie", x, y, "tie") for x, y in TIES] + [("sled", *PIN_XY, "pin")]


def base_holes():
    out = [("rail", s * (SLED_X + 5.4), y, M3) for s in (-1, 1) for y in RAIL_SCREWS]
    out += [("glide", x, y + dy, M2) for x, y in GLIDES for dy in (-9, 9)]
    out += [(n, sx * 2.5 * PITCH + x, sum(rows) / len(rows), M3) for n, rows in STATIONS for sx in (-1, 1) for x in (k * PITCH for k in FOOT_X)]
    return out + [("pin RUN", *PIN_XY, PIN_HOLE), ("pin SLACK", PIN_XY[0], PIN_XY[1] + SLACK, PIN_HOLE)]


def eq_place(q):
    """x of the equalizer centreline and the sign of its local x axis."""
    m = -1 if q["channel"] in EQ_MIRROR else 1
    return q["x"] - m * EQ_LINE[0], m


def ports():
    """Every sheath leaving the rack: six from port blocks, four pairs from the equalizers."""
    out = []
    for q in LANES:
        name = q["channel"]
        if name in LONG:
            cx, m = eq_place(q)
            for kind, new, wrist, stop in (("main", name, q["wrist"], MAIN_STOP_Y),
                                           ("assist", name.replace("_flex", "_assist"), (LONG[name], ASSIST_Z), ASSIST_STOP_Y)):
                x, y, z = EQ["ports"][kind]["xyz"]
                out.append(dict(name=new, lane=q["lane"], x=cx + m * x, z=DECK_Z + EQ_LIFT + z, front_y=EQ_Y0 + y,
                                seat_y=EQ_Y0 + EQ["ports"][kind]["sheath_stop_y"], wrist=wrist, stop=stop, owner="equalizer"))
        else:
            out.append(dict(name=name, lane=q["lane"], x=q["x"], z=LINE_Z, front_y=PORT_FRONT, seat_y=SEAT_Y,
                            wrist=q["wrist"], stop=MAIN_STOP_Y, owner="rack"))
    return out


# name: (builder, print rotation (axis, degrees), quantity, note)
X, Y = (1, 0, 0), (0, 1, 0)
PARTS = {
    "fit_coupon": (coupon, None, 1, "print first"),
    "large_cradle": (lambda: cradle("large"), None, 4, "foot on the bed"),
    "large_guard": (lambda: guard("large"), (X, 180), 4, "roof on the bed"),
    "large_drum": (lambda: drum("large"), None, 4, "horn side on the bed"),
    "small_cradle": (lambda: cradle("small"), None, 6, "foot on the bed"),
    "small_guard": (lambda: guard("small"), (X, 180), 6, "roof on the bed"),
    "small_drum": (lambda: drum("small"), None, 6, "horn side on the bed"),
    **{f"shim_large_{t}".replace(".", "p"): (lambda t=t: shim("large", t), None, 8, "one under each ear, as measured") for t in SHIMS},
    **{f"shim_small_{t}".replace(".", "p"): (lambda t=t: shim("small", t), None, 12, "one under each ear, as measured") for t in SHIMS},
    "centre_plug_large": (lambda: centre_plug("large"), (X, 180), 1, "assembly tool"),
    "centre_plug_small": (lambda: centre_plug("small"), (X, 180), 1, "assembly tool"),
    "rail_left": (lambda: rail(-1), (Y, -90), 1, "outer face on the bed"),
    "rail_right": (lambda: rail(1), (Y, 90), 1, "outer face on the bed"),
    "glide": (glide, None, 2, "flat"),
    "pull_pin": (pull_pin, (X, -90), 1, "flat side on the bed"),
    **{n: (lambda n=n: beam(n), (X, 90), 2, "on its side") for n in ("beam_a", "beam_b", "beam_c")},
    "link_base": (link_base, None, 2, "flat, thumb lanes. The spread lanes use ../short_lanes"),
    "link_lid": (link_lid, None, 2, "flat"),
    "link_shuttle": (shuttle, None, 4, "flat"),
    "gauge_eye": (gauge_eye, None, 1, "flat"),
    "port_single": (port_block, (X, 90), 6, "drive face on the bed"),
    "eq_spacer": (eq_spacer, None, 12, "flat, three under each equalizer"),
}


def printed(name, solid):
    rot = PARTS[name][1]
    s = solid if rot is None else solid.rotate((0, 0, 0), rot[0], rot[1])
    b = s.val().BoundingBox()
    return s.translate((-b.xmin, -b.ymin, -b.zmin))
