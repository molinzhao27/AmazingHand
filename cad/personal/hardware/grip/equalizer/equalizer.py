"""Printable two-tendon equalizer: base, lid, sliding tray with cap, two stepped pulleys, bench bracket. CadQuery, mm.

    python equalizer.py     writes stl/, step/ and interface.json

Unit frame: +Y to the hand, y = 0 rear face, z = 0 mounting face, x = 0 body centreline. The index unit is a mirror image.
"""

import json
from functools import cache
from math import cos, radians, sin
from pathlib import Path

import cadquery as cq
import balance as m

HERE = Path(__file__).resolve().parent
LINE, SHEATH = 0.5, 2.0
PIN_D, PIN_L = 3.0, 12.0

# ---- body
HALF, WALL, LEN = 17.0, 2.0, 154.5
REAR, FRONT = 9.0, 88.5                           # carriage stops
LANE0, LANE1, LANE_HALF = 91.5, 144.5, 3.6        # break link lanes between the carriage and the sheath seats
FLOOR, LID_Z, LID_T = 3.0, 16.3, 2.5
SEAT, SEAT_W, LINE_W = 8.0, 2.2, 1.6
SCREWS = ((-12.5, 4.5), (6.5, 4.5), (1.9, 116.0), (-13.0, 149.5), (4.0, 149.5))
M3, NUT_AF = 3.4, 5.7
CLAMP_X, CLAMP_Z = 0.5, 9.5                       # ground line clamp, M3x8 along +Y in the rear face
BAND_X, BAND_W, BAND_Z = 2.0, 2.6, 1.2            # rubber strand channel in the floor

# ---- carriage
CAR_HALF, CAR_Z, PLATE, CAP_T, AIR = 14.6, 3.1, 2.4, 2.0, 0.4
SKIN = 0.6                                        # plastic under each dowel
SHROUD = 0.35                                     # less than a line, so a slack line stays in its groove

# ---- break link, own frame: line along +Y at x = z = 0, y = 0 at the rear of the drive half
LK_W, LK_H, LK_L, LK_DRIVE, LK_PIN_Y = 6.4, 6.5, 16.5, 10.0, 7.6
LK_BORE, LK_KNOT = 0.9, 1.7
TONGUES = tuple(round(1.0 + 0.2 * k, 1) for k in range(11))
LK_HOME = LANE1 - 3.0 - LK_L                      # rear face of the link with the finger straight
STROKE = {"assist": (-1.5, 16.0), "main": (-1.5, 31.0)}

# ---- pulleys, print frame: large groove at the bottom
FL, FLAT, RISE, RIM = 1.0, 1.0, 1.5, 0.8
THICK = 2 * (FLAT + RISE + RIM) + FL
BIG, KNOT = m.R_MAIN - LINE / 2 + RISE, 3.4
BORE, KNOT_R = 3.2, 7.9
PULLEYS = {"input_pulley": (m.R_IN, "input", "ground"), "output_pulley": (m.R_ASSIST, "assist", "main")}

PULLEY_Z = CAR_Z + PLATE + AIR                    # underside in use, small groove down
LOW = PULLEY_Z + THICK - (FL + FLAT + RISE + RIM + FLAT / 2)    # drum line and assist
HIGH = PULLEY_Z + THICK - (FL + FLAT / 2)                       # ground line and main
CAR_TOP = PULLEY_Z + THICK + AIR + CAP_T
SPACING = 2 * BIG + 1.0
CAR_L = 2 * CAR_HALF + SPACING

X_INPUT, X_GROUND, X_ASSIST, X_MAIN = -m.R_IN, m.R_GROUND, -m.R_ASSIST, m.R_MAIN
# anchor positions at x = 0 in the unit frame, following each line round from its tangent point
ANCHOR = {"input": 180 - m.HOME_WRAP["input"], "ground": m.HOME_WRAP["ground"],
          "assist": 180 + m.HOME_WRAP["assist"], "main": -m.HOME_WRAP["main"]}


def axles(x):
    """y of the input and output axle at carriage travel x."""
    a = REAR + CAR_HALF + m.X_END - x
    return a, a + SPACING


def box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, cq.Vector(x0, y0, z0))


def cyl(x, y, z0, z1, r):
    return cq.Solid.makeCylinder(r, z1 - z0, cq.Vector(x, y, z0))


def along_y(x, z, y0, y1, r):
    return cq.Solid.makeCylinder(r, y1 - y0, cq.Vector(x, y0, z), cq.Vector(0, 1, 0))


def hexagon(plane, origin, depth, af, turn=0):
    p = [(af / 3**0.5 * cos(radians(turn + 60 * k)), af / 3**0.5 * sin(radians(turn + 60 * k))) for k in range(6)]
    return cq.Workplane(cq.Plane(origin, *plane)).polyline(p).close().extrude(depth).val()


def rounded(x0, x1, y0, y1, z0, z1, r):
    return cq.Workplane(obj=box(x0, x1, y0, y1, z0, z1)).edges("|Z").fillet(r).val()


def one(s):
    s = s.clean()
    assert s.isValid() and len(s.Solids()) == 1, (s.isValid(), len(s.Solids()))
    return s.Solids()[0]


def polar(r, a):
    return r * cos(radians(a)), r * sin(radians(a))


# ------------------------------------------------------------------ pulleys
@cache
def pulley(name):
    """Print frame. In use it is turned over about X, so unit angles change sign here."""
    small, low, high = PULLEYS[name]
    a, b, s = m.R_MAIN - LINE / 2, BIG, small - LINE / 2
    z = [0, FL, FL + FLAT, FL + FLAT + RISE, FL + FLAT + RISE + RIM]
    top = z[-1]
    prof = [(BORE / 2, 0), (b, 0), (b, z[1]), (a, z[1]), (a, z[2]), (b, z[3]), (b, top), (s, top), (s, top + FLAT),
            (s + RISE, top + FLAT + RISE), (s + RISE, THICK), (BORE / 2, THICK)]
    body = cq.Workplane("XZ").polyline(prof).close().revolve(360, (0, 0, 0), (0, 1, 0)).val()
    # large groove: knot pocket and open slot in the face, so the tied line drops in
    x, y = polar(KNOT_R, -ANCHOR[high])
    slot = box(KNOT_R, b + 1, -0.6, 0.6, -1, z[2]).rotate(cq.Vector(), cq.Vector(0, 0, 1), -ANCHOR[high])
    # small groove: the line turns down a hole through the pulley to a pocket in the same face
    u, v = polar(small + 0.25, -ANCHOR[low])
    cuts = [cyl(x, y, -1, 2.8, KNOT / 2), slot, cyl(u, v, -1, top + 0.01, 0.65), cyl(u, v, -1, 2.6, KNOT / 2)]
    # one dot on the input pulley, two on the output, seen from above
    for k in range(1 + (name == "output_pulley")):
        px, py = polar(4.0, -(ANCHOR[high] + 90 + 35 * k))
        cuts.append(cyl(px, py, -1, 0.5, 0.6))
    return one(body.cut(*cuts))


# ----------------------------------------------------------------- carriage
def carriage_axles():
    return CAR_HALF, CAR_HALF + SPACING          # from the rear face of the tray


@cache
def tray():
    """Own frame: x as the unit, y = 0 at its rear face, z as the unit."""
    top = PULLEY_Z + THICK + AIR
    s = rounded(-CAR_HALF, CAR_HALF, 0, CAR_L, CAR_Z, top, 2.0)
    step = PULLEY_Z + THICK - (FL + FLAT + RISE + RIM) - AIR
    cuts, add = [], []
    for y, r_small, xs, xb, d in zip(carriage_axles(), (m.R_IN, m.R_ASSIST), (X_INPUT, X_ASSIST), (X_GROUND, X_MAIN), (-1, 1)):
        rim = r_small - LINE / 2 + RISE + SHROUD
        cuts += [cyl(0, y, step, top + 1, BIG + SHROUD), cyl(0, y, CAR_Z + PLATE, top, rim)]
        y0, y1 = sorted((y, y + d * (CAR_HALF + 1)))
        w = LINE_W / 2
        cuts += [box(xs - w, xs + w, y0, y1, LOW - 0.9, top + 1), box(xb - w, xb + w, y0, y1, HIGH - 0.9, top + 1)]
        add.append(cyl(0, y, CAR_Z + PLATE - 0.1, CAR_Z + PLATE + 0.25, 3.2))
    s = s.cut(*cuts).fuse(*add)
    holes = [cyl(0, y, CAR_Z + SKIN, top, 3.04 / 2) for y in carriage_axles()]
    # rubber strand: up over the front lower edge into a knot pocket
    e = CAR_L
    holes += [box(BAND_X - 0.9, BAND_X + 0.9, e - 3.2, e + 1, CAR_Z - 1, 6.0), box(BAND_X - 2, BAND_X + 2, e - 3.2, e - 1.2, 4.2, 8.0),
              box(BAND_X - 0.9, BAND_X + 0.9, e - 3.2, e + 1, 4.2, 8.0)]
    return one(s.cut(*holes))


@cache
def cap():
    z = PULLEY_Z + THICK + AIR
    s = rounded(-CAR_HALF, CAR_HALF, 0, CAR_L, z, CAR_TOP, 2.0)
    s = s.fuse(*[cyl(0, y, z - 0.25, z + 0.1, 3.2) for y in carriage_axles()])
    mid = CAR_L / 2
    return one(s.cut(*[cyl(0, y, z - 1, CAR_TOP + 1, 3.15 / 2) for y in carriage_axles()],
                     box(-5, 5, mid - 0.4, mid + 0.4, CAR_TOP - 0.8, CAR_TOP + 1)))


# --------------------------------------------------------------------- body
@cache
def base():
    s = rounded(-HALF, HALF, 0, LEN, 0, LID_Z, 1.5).cut(box(-HALF + WALL, HALF - WALL, REAR, FRONT, FLOOR, LID_Z + 1))
    w = LINE_W / 2
    cuts = [cyl(x, y, -1, 30, M3 / 2) for x, y in SCREWS]
    cuts += [box(X_INPUT - w, X_INPUT + w, -1, REAR + 1, LOW - 0.8, 30), box(X_GROUND - w, X_GROUND + w, -1, REAR + 1, HIGH - 0.8, 30)]
    cuts += [along_y(CLAMP_X, CLAMP_Z, -1, REAR + 1, 1.6),
             hexagon(((0, 0, 1), (0, 1, 0)), (CLAMP_X, 3.3, CLAMP_Z), 2.7, NUT_AF),
             box(CLAMP_X - NUT_AF / 2, CLAMP_X + NUT_AF / 2, 3.3, 6.0, CLAMP_Z, 30)]
    cuts += [box(BAND_X - BAND_W / 2, BAND_X + BAND_W / 2, -1, FRONT, BAND_Z, FLOOR)]
    for x, z in ((X_ASSIST, LOW), (X_MAIN, HIGH)):
        cuts += [box(x - LANE_HALF, x + LANE_HALF, LANE0, LANE1, z - LK_H / 2 - 0.4, 30)]
        cuts += [along_y(x, z, LEN - SEAT, LEN + 1, SEAT_W / 2), box(x - SEAT_W / 2, x + SEAT_W / 2, LEN - SEAT, LEN + 1, z, 30),
                 box(x - 0.55, x + 0.55, FRONT - 1, LEN, z - 0.55, 30),
                 box(x - SEAT_W / 2, x + SEAT_W / 2, FRONT - 1, LANE0 + 1, z + 0.7, 30),
                 box(x - SEAT_W / 2, x + SEAT_W / 2, LANE1 - 1, LEN, z + 0.7, 30)]
    return one(s.cut(*cuts))


@cache
def lid():
    s = rounded(-HALF, HALF, 0, LEN, LID_Z, LID_Z + LID_T, 1.5)
    for x, z in ((X_ASSIST, LOW), (X_MAIN, HIGH)):
        s = s.fuse(box(x - 0.9, x + 0.9, LANE1 + 0.2, LEN - 0.2, z + SHEATH / 2 - 0.05, LID_Z + 0.5),
                   box(x - 0.9, x + 0.9, FRONT + 0.2, LANE0 - 0.2, z + SHEATH / 2 - 0.05, LID_Z + 0.5))
    s = s.fuse(box(X_ASSIST - 3.2, X_ASSIST + 3.2, LANE0 + 0.4, LANE1 - 0.4, LOW + LK_H / 2 + 0.4, LID_Z + 0.5))
    mark = [REAR + m.X_END - x + CAR_L / 2 for x in (m.X_END, m.X_HOME)]      # y of the cap's mark
    cuts = [cyl(x, y, 0, 30, M3 / 2) for x, y in SCREWS]
    cuts += [box(-1.5, 1.5, mark[0] - 1.5, mark[1] + 1.5, 0, 30)]
    for k in range(5):                                                        # 0, 5, 10, 15, 20 mm
        y = REAR + m.X_END - 5 * k + CAR_L / 2
        cuts.append(box(1.5, 7.0 if k in (0, 2, 4) else 4.5, y - 0.3, y + 0.3, LID_Z + LID_T - 0.6, 30))
    return one(s.cut(*cuts))


# -------------------------------------------------------------- break links
@cache
def link_drive():
    w, h = LK_W / 2, LK_H / 2
    s = box(-w, w, 0, LK_DRIVE, -h, h)
    return one(s.cut(box(-LK_KNOT, LK_KNOT, 1.8, 5.1, -LK_KNOT, h + 1), box(-0.55, 0.55, -1, 2, -0.5, h + 1),
                     box(-m.CLEVIS / 2, m.CLEVIS / 2, 5.0, LK_DRIVE + 1, -h - 1, h + 1), across_x(LK_PIN_Y)))


def across_x(y):
    return cq.Solid.makeCylinder(LK_BORE / 2, 2 * LK_W, cq.Vector(-LK_W, y, 0), cq.Vector(1, 0, 0))


@cache
def link_hand(tongue):
    w, h = LK_W / 2, LK_H / 2
    s = box(-w, w, LK_DRIVE + 0.5, LK_L, -h, h).fuse(box(-tongue / 2, tongue / 2, 5.6, LK_DRIVE + 1, -h, h))
    s = s.cut(box(-LK_KNOT, LK_KNOT, 11.5, 14.7, -LK_KNOT, h + 1), box(-0.55, 0.55, 14, LK_L + 1, -0.5, h + 1), across_x(LK_PIN_Y))
    # size marks on the bottom: one groove for each 0.2 mm above 1.0
    n = TONGUES.index(tongue)
    return one(s.cut(*[box(-w - 1, -w + 0.4, 10.8 + 0.55 * k, 11.05 + 0.55 * k, -h - 1, h + 1) for k in range(n)]) if n else s)


# alternate link for the same lane: an endless loop of light fishing line over two pegs
PEG_R, PEG_Y, KNOT_L = 1.1, (5.9, 10.6), 2.9


@cache
def loop_drive():
    w, h = LK_W / 2, LK_H / 2
    s = box(-w, w, 0, 1.8 + KNOT_L, -h, h).fuse(box(-w, w, 0, 7.1, -h, -0.8), cyl(0, PEG_Y[0], -1, 2.9, PEG_R))
    return one(s.cut(box(-LK_KNOT, LK_KNOT, 1.8, 1.8 + KNOT_L + 0.01, -LK_KNOT, h + 1), box(-0.55, 0.55, -1, 2, -0.5, h + 1)))


@cache
def loop_hand():
    return one(loop_drive().rotate(cq.Vector(0, LK_L / 2, 0), cq.Vector(0, LK_L / 2, 1), 180))


@cache
def loop_jig():
    """Two pegs at the working distance for tying equal loops."""
    s = box(-8, 8, -6, 6 + PEG_Y[1] - PEG_Y[0], 0, 3).fuse(*[cyl(0, y - PEG_Y[0], 2.9, 8, PEG_R) for y in PEG_Y])
    return one(s)


# ------------------------------------------------------------------- bench
BR_T, BR_W, TONGUE, UP, DOWN = 8.0, 40.0, 75.0, 144.0, 16.0
BR_V0 = 140.5                                     # height of the unit's rear face above the table top


@cache
def bracket():
    """Clamps to a table top. Unit hangs on its outer face, tendons down. Print frame: lying on one side, z is the unit's x."""
    def slab(u0, u1, v0, v1, w0=-BR_W / 2, w1=BR_W / 2):
        return box(u0, u1, v0, v1, w0, w1)
    s = slab(0, BR_T, -DOWN, UP).fuse(slab(-TONGUE, 1, 0, BR_T))
    rib = cq.Workplane("XY", origin=(0, 0, -BR_W / 2)).polyline([(1, 1), (-55, 1), (-55, BR_T), (0, 115), (1, 115)]).close().extrude(5).val()
    s = s.fuse(rib)
    cuts = []
    for x, y in SCREWS:
        v = BR_V0 - y
        cuts += [cq.Solid.makeCylinder(M3 / 2, 40, cq.Vector(-20, v, x), cq.Vector(1, 0, 0)),
                 hexagon(((0, 1, 0), (1, 0, 0)), (-20, v, x), 20 + 4.5, NUT_AF)]
    return one(s.cut(*cuts))


# ---------------------------------------------------------------- assembly
def mirrored(s):
    return s.mirror("YZ")


def turned(name, ay, deg_out):
    """Pulley in the unit frame at axle ay, turned counterclockwise by deg_out."""
    s = pulley(name).rotate(cq.Vector(), cq.Vector(1, 0, 0), 180).translate(cq.Vector(0, 0, THICK + PULLEY_Z))
    return s.rotate(cq.Vector(), cq.Vector(0, 0, 1), deg_out).translate(cq.Vector(0, ay, 0))


def place(x=0.0, out=0.0, assist=None, main=None, loops=False):
    """Every solid at carriage travel x with the output pulley turned by out degrees and the tendons at their travel."""
    assist = STROKE["assist"][1] * x / m.X_WORK if assist is None else assist
    main = STROKE["main"][1] * x / m.X_WORK if main is None else main
    a, b = axles(x)
    d = cq.Vector(0, a - CAR_HALF, 0)
    parts = {"base": base(), "lid": lid(), "tray": tray().translate(d), "cap": cap().translate(d),
             "input_pulley": turned("input_pulley", a, x / m.R_GROUND * 180 / 3.141592653589793),
             "output_pulley": turned("output_pulley", b, out)}
    for n, y in (("pin_input", a), ("pin_output", b)):
        parts[n] = cyl(0, y, CAR_Z + SKIN, CAR_Z + SKIN + PIN_L, PIN_D / 2)
    for n, lx, lz, t in (("assist", X_ASSIST, LOW, assist), ("main", X_MAIN, HIGH, main)):
        d = cq.Vector(lx, LK_HOME - t, lz)
        parts[f"{n}_link_drive"] = (loop_drive() if loops else link_drive()).translate(d)
        parts[f"{n}_link_hand"] = (loop_hand() if loops else link_hand(1.8)).translate(d)
        if loops:
            continue
        parts[f"{n}_lead"] = cq.Solid.makeCylinder(m.LEAD_D / 2, 6.2, cq.Vector(-3.1, LK_PIN_Y, 0), cq.Vector(1, 0, 0)).translate(d)
    return parts


def lines(x=0.0):
    """Straight runs of the four lines from their tangent points to outside the body."""
    a, b = axles(x)
    r = LINE / 2
    return {"input": along_y(X_INPUT, LOW, -15, a, r), "ground": along_y(X_GROUND, HIGH, 0, a, r),
            "assist": along_y(X_ASSIST, LOW, b, LEN + 15, r), "main": along_y(X_MAIN, HIGH, b, LEN + 15, r)}


def print_parts():
    """Each part flat side down as printed."""
    def flip(s):
        s = s.rotate(cq.Vector(), cq.Vector(1, 0, 0), 180)
        return s.translate(cq.Vector(0, 0, -s.BoundingBox().zmin))

    def down(s):
        return s.translate(cq.Vector(0, 0, -s.BoundingBox().zmin))
    return {"base": base(), "lid": flip(lid()), "tray": down(tray()), "cap": flip(cap()),
            "input_pulley": pulley("input_pulley"), "output_pulley": pulley("output_pulley")}


def link_parts():
    """Same for both sides. Printed as used, open side up."""
    return {"link_drive": link_drive(), **{f"link_hand_{t:.1f}": link_hand(t) for t in TONGUES},
            "loop_drive": loop_drive(), "loop_hand": loop_hand(), "loop_jig": loop_jig().translate(cq.Vector(0, 0, -LK_H / 2))}


def interface():
    x = m.X_WORK
    exits = {f: {k: m.tubes()[0][f, k]["exit"] for k in ("assist", "main")} for f in m.FINGERS}
    return {
        "status": "CAD and calculation only. Nothing printed or loaded. Unpowered.",
        "frame": "+Y to the hand, y = 0 rear face, z = 0 mounting face, x = 0 body centreline. Mirrored unit: negate every x.",
        "body_mm": {"x": [-HALF, HALF], "y": [0, LEN], "z": [0, LID_Z + LID_T], "screw_heads_to_z": LID_Z + LID_T + 2.0,
                    "keep_free_behind_rear_face": 10},
        "ports": {
            "drum_line": {"xyz": [X_INPUT, 0, round(LOW, 3)], "direction_out": [0, -1, 0], "bare_line": True},
            "assist": {"xyz": [X_ASSIST, LEN, round(LOW, 3)], "direction_out": [0, 1, 0], "sheath_stop_y": LEN - SEAT, "sheath_od": SHEATH},
            "main": {"xyz": [X_MAIN, LEN, round(HIGH, 3)], "direction_out": [0, 1, 0], "sheath_stop_y": LEN - SEAT, "sheath_od": SHEATH}},
        "screws_M3_through": {"xy": SCREWS, "hole_mm": M3, "note": "Five. M3x25 with nut for up to 3.5 mm of plate, M3x30 up to 8 mm. They hold the lid as well."},
        "lanes": {"drum_line_pitch_mm": m.motion.PITCH, "body_gap_mm": m.motion.PITCH - 2 * HALF, "mirrored": list(m.MIRRORED),
                  "rack_x_of_drum_line": {f: (m.motion.ORDER.index(f + "_flex") - 4.5) * m.motion.PITCH for f in m.FINGERS},
                  "rack_x_z_of_tube_exits_from_drum_line_height": exits},
        "straight_run_mm": {"total": m.motion.BARE, "equalizer": LEN, "left_to_the_drum": m.motion.BARE - LEN},
        "ratio": {"carriage_pull_over_drum_pull": m.RATIO, "assist_share": m.SPLIT, "drum_mm_per_assist_mm": m.RATIO * m.SPLIT,
                  "drum_mm_per_main_mm": m.RATIO * (1 - m.SPLIT)},
        "carriage_travel_mm": {"front_stop": m.X_HOME, "work": [0, x], "rear_stop": m.X_END},
        "tendon_stroke_room_mm": {"assist_and_main": [-3.0, LK_HOME - LANE0]},
        "release": "Inside the unit: one break pin in each tendon, downstream of every moving part. None in the drum line. Trial feature, not a safety device.",
    }


def export():
    (HERE / "stl/links").mkdir(parents=True, exist_ok=True)
    for side in ("standard", "mirrored"):
        (HERE / "stl" / side).mkdir(parents=True, exist_ok=True)
        for n, s in print_parts().items():
            s = mirrored(s) if side == "mirrored" else s
            cq.exporters.export(cq.Workplane(obj=s), str(HERE / f"stl/{side}/{n}.stl"), tolerance=0.02, angularTolerance=0.12)
    for n, s in link_parts().items():
        cq.exporters.export(cq.Workplane(obj=s.translate(cq.Vector(0, 0, LK_H / 2))), str(HERE / f"stl/links/{n}.stl"), tolerance=0.01, angularTolerance=0.12)
    cq.exporters.export(cq.Workplane(obj=bracket()), str(HERE / "stl/bench_bracket.stl"), tolerance=0.02, angularTolerance=0.12)
    (HERE / "step").mkdir(exist_ok=True)
    for side in ("standard", "mirrored"):
        asm = cq.Assembly(name=f"equalizer_{side}")
        for n, s in {**place(), **{f"line_{k}": v for k, v in lines().items()}}.items():
            asm.add(mirrored(s) if side == "mirrored" else s, name=n)
        asm.export(str(HERE / f"step/equalizer_{side}.step"))
    cq.exporters.export(cq.Workplane(obj=bracket()), str(HERE / "step/bench_bracket.step"))
    (HERE / "interface.json").write_text(json.dumps(interface(), indent=1) + "\n")


if __name__ == "__main__":
    export()
    for n, s in (print_parts() | link_parts() | {"bracket": bracket()}).items():
        b = s.BoundingBox()
        print(f"{n:14} {b.xlen:6.1f} {b.ylen:6.1f} {b.zlen:5.1f} mm  {s.Volume() * 1.27e-3:5.1f} g")
    print("line heights", LOW, HIGH, "carriage", CAR_L, "spacing", SPACING, "anchors", ANCHOR)
