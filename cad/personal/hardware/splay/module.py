"""Series elastic tension module for one spread line (CadQuery, mm). Four identical units, one per long finger.

    python module.py               # writes stl/, step/ and module.json, about 20 s

Frame: +y to the hand, -y to the servo, +z up, both lines on the axis x = z = 0. y = 0 is the inner face of the
front wall. The cage (finger line) and the drawbar (servo line) pull apart and squeeze the spring between them:

    servo line > drawbar tray > octagon rod, through the cage's rear wall and the spring > M2 screw > wheel
    wheel > spring > cage rear wall > cage rails > cage tray > finger line

States: `c` cage front to front wall, `x` gap between drawbar and cage (0 = closed), `s` spring length at x = 0.
All parts print without supports in PETG. STEP files leave out the engraving, which only the STLs carry.
"""

import json
import sys
from math import cos, pi, sin, sqrt
from pathlib import Path

import cadquery as cq
from cadquery import Vector

HERE = Path(__file__).resolve().parent

# Lee Spring LC 026E 14 M, music wire, ground ends. Values and tolerances from its product page and the catalogue.
SPRING = dict(part="Lee Spring LC 026E 14 M", od=9.14, id=7.82, wire=0.66, free=50.80, free_tol=1.58, rate=0.3678,
              rate_tol=0.10, solid=7.06, solid_tol=0.05, load_at_solid=15.57,
              url="https://www.leespring.com/product/compression-spring-lc026e14m-music-wire")

STROKE = 23.0  # drawbar travel with the cage on the front wall: the hard limit on spring force
S_MIN = 31.5  # spring length with the wheel screwed home against the rod: the highest preload
HALF, WALL, CAR = 11.0, 8.7, 8.4  # half widths: housing, channel, carriages
BASE, FLOOR, LEDGE, TOP = -10.6, -6.6, -5.4, 0.9  # underside, floor, side ledges the cage slides on, wall tops
RAIL = 6.2  # inner face of the rails; the wheel turns between them
TRAY, WINDOW, REAR = 10.0, 42.0, 4.0  # cage: clamp tray, spring window, rear wall
CAGE = TRAY + WINDOW + REAR
SHOULDER, TAIL = 4.0, 10.0  # drawbar: face that closes on the cage, clamp tray
CHANNEL = CAGE + SHOULDER + TAIL + STROKE
FRONT, BACK = 8.0, 10.0  # end walls
CAGE_Z, BAR_Z, DECK = -5.2, -3.3, -0.5  # undersides of cage and drawbar, face the lower washer sits on
RAIL_TOP, HEAD = 3.0, 5.2  # rail tops, top of the cage's rear wall and the drawbar's shoulder
ROD, ROD_GAP = 6.6, 0.3  # octagon across flats, clearance per side in the cage
BOSS, DISC, WHEEL_D = 1.6, 3.5, 11.6  # wheel: boss inside the spring, disc, diameter
ROD_END = S_MIN - BOSS  # from the spring seat
NUT2 = (ROD_END - 3.4, ROD_END - 1.6)  # M2 nut slot in the rod, from the spring seat
SCREW2 = 16.0  # M2 screw length
PINCH = (1.75, 5.0)  # M3 clamp screw: beside the axis so the line runs tangent to its shank, and in from the tray's end
SHEATH_D, SHEATH_DEPTH, LINE_D = 2.2, 8.0, 1.3  # for 2 mm OD, 1 mm ID sheath
SEAT = 2.0  # depth of the plug's recess: pull it this far to let go
MOUNT_Y = (-14.0, -CHANNEL + 14.0)
SET_MARKS, RESERVE_MARKS = (1.0, 3.0), (2, 5, 10, 15, 20)
M3, M2 = 3.4, 2.3


# ---------------------------------------------------------------- helpers
def box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, Vector(x0, y0, z0))


def cyl(p, q, d):
    v = Vector(*q) - Vector(*p)
    return cq.Solid.makeCylinder(d / 2, v.Length, Vector(*p), v)


def cone(p, q, d0, d1):
    v = Vector(*q) - Vector(*p)
    return cq.Solid.makeCone(d0 / 2, d1 / 2, v.Length, Vector(*p), v)


def along(points, y0, y1):
    """Prism along y from an (x, z) outline."""
    w = cq.Wire.makePolygon([Vector(x, y0, z) for x, z in points], close=True)
    return cq.Solid.extrudeLinear(w, [], Vector(0, y1 - y0, 0))


def octagon(af, y0, y1):
    r = af / 2 / cos(pi / 8)
    return along([(r * cos(pi / 8 + k * pi / 4), r * sin(pi / 8 + k * pi / 4)) for k in range(8)], y0, y1)


def hexagon(af, h, d=0.0):
    """Nut or its pocket: on z = 0, flats parallel to x, corners along +-x."""
    s = cq.Workplane("XY").polygon(6, af * 2 / sqrt(3)).extrude(h).val()
    return s.cut(cyl((0, 0, -1), (0, 0, h + 1), d)) if d else s


def turn(s, deg=-90):
    """z axis to the y axis: -90 points +z to +y."""
    return s.rotate(Vector(), Vector(1, 0, 0), deg)


def go(s, x=0.0, y=0.0, z=0.0):
    return s.translate(Vector(x, y, z))


def text(t, x, y, z, size, angle=0, depth=2.0):
    s = cq.Workplane("XY").text(t, size, depth, combine=False, halign="center", valign="center", kind="bold").val()
    return go(s.rotate(Vector(), Vector(0, 0, 1), angle), x, y, z)


def single(name, s):
    s = s.clean()
    if len(s.Solids()) != 1 or not s.isValid():
        raise RuntimeError(f"{name}: {len(s.Solids())} solids, valid {s.isValid()}")
    return s.Solids()[0]


def force(length):
    """Catalogue spring force at a spring length, N."""
    return SPRING["rate"] * (SPRING["free"] - length)


def length(newton):
    return SPRING["free"] - newton / SPRING["rate"]


# ---------------------------------------------------------------- printed parts
def pad(grow=0.0, y0=0.0, y1=1.0):
    """Section of the plug's pad, and of its recess: the 45 deg shoulders print without a bridge and hold it down."""
    w, lo, hi, c = 6.0 + grow, -5.0 - grow, 5.0 + grow, 3.0
    return along([(-w, lo), (w, lo), (w, hi - c), (w - c, hi), (-w + c, hi), (-w, hi - c)], y0, y1)


def housing(marks=True):
    back = -CHANNEL - BACK
    s = box(-HALF, HALF, back, FRONT, BASE, TOP).fuse(
        box(-HALF, HALF, 0, FRONT, BASE, 8.5), box(-HALF, HALF, back, -CHANNEL, BASE, HEAD)).clean()
    s = cq.Workplane(obj=s).edges("|Z").chamfer(0.8).val()
    cuts = [box(-WALL, WALL, -CHANNEL, 0, LEDGE, 40), box(-RAIL, RAIL, -CHANNEL, 0, FLOOR, 40),
            box(-3.3, 3.3, -1, FRONT + 1, -3.4, 40), pad(0.3, FRONT - SEAT, FRONT + 1),
            cyl((0, -CHANNEL + 1, 0), (0, -CHANNEL - 2.1, 0), LINE_D),
            cone((0, -CHANNEL + 0.01, 0), (0, -CHANNEL - 0.7, 0), 2.6, LINE_D),
            cyl((0, -CHANNEL - BACK + SHEATH_DEPTH, 0), (0, back - 1, 0), SHEATH_D),
            cone((0, back - 0.01, 0), (0, back + 0.6, 0), 3.3, SHEATH_D)]
    for y in MOUNT_Y:  # M3 button head, flush in the floor
        cuts += [cyl((0, y, BASE - 1), (0, y, FLOOR + 1), M3), cyl((0, y, FLOOR - 2.2), (0, y, FLOOR + 1), 6.4)]
    if marks:
        z = TOP - 0.5
        for r in SET_MARKS:  # cage front sits between these two at rest
            cuts.append(box(-HALF - 1, -WALL + 1, -r - 0.25, -r + 0.25, z, z + 2))
        for r in RESERVE_MARKS:  # travel left before the drawbar meets the rear wall
            x0 = -HALF - 1 if r in (2, 10, 20) else -WALL - 1.2
            cuts.append(box(x0, -WALL + 1, -CHANNEL + r - 0.25, -CHANNEL + r + 0.25, z, z + 2))
        cuts += [text("SERVO", 0, back + BACK / 2, HEAD - 0.5, 4.2), text("H", -7.2, FRONT / 2 - 0.5, 8.0, 4.6),
                 text("H", 7.2, FRONT / 2 - 0.5, 8.0, 4.6)]
    return single("housing", s.cut(*cuts))


def cage(marks=True):
    """Finger-line side. Origin at its front face; the spring seats on the rear wall at y = -TRAY - WINDOW."""
    seat = -TRAY - WINDOW
    s = box(-CAR, CAR, -CAGE, 0, CAGE_Z, RAIL_TOP).fuse(box(-CAR, CAR, -CAGE, seat, CAGE_Z, HEAD),
        along([(CAR - 0.5, RAIL_TOP), (CAR - 0.5, 0.7), (CAR + 1.8, RAIL_TOP)], seat, -TRAY)).clean()
    x, y = PINCH[0], -PINCH[1]
    cuts = [box(-RAIL, RAIL, seat, -TRAY, -40, 40), box(-RAIL, RAIL, -TRAY - 1, 1, DECK, 40),
            octagon(ROD + 2 * ROD_GAP, -CAGE - 1, seat + 1), cyl((x, y, -40), (x, y, 40), M3),
            go(hexagon(5.7, 2.61), x, y, CAGE_Z - 0.01)]
    if marks:
        z = RAIL_TOP - 0.5
        for n in range(5, 16):
            y, major = seat + length(n), n % 2 == 0
            cuts.append(box(RAIL - 1, RAIL + (1.5 if major else 0.9), y - 0.25, y + 0.25, z, z + 2))
            if major:
                cuts.append(text(str(n), RAIL + 2.75, y, z, 2.9, 90))
        cuts.append(text("N", RAIL + 2.75, seat + length(4.3), z, 2.9, 90))
    return single("cage", s.cut(*cuts))


def drawbar():
    """Servo-line side. Origin at the shoulder face that closes on the cage; the rod runs to +y."""
    end = REAR + ROD_END
    s = box(-CAR, CAR, -SHOULDER - TAIL, -SHOULDER, BAR_Z, RAIL_TOP).cut(
        box(-RAIL, RAIL, -40, -SHOULDER, DECK, 40)).fuse(
        box(-CAR, CAR, -SHOULDER, 0, BAR_Z, HEAD), octagon(ROD, -0.5, end)).clean()
    x, y = PINCH[0], -SHOULDER - TAIL + PINCH[1]
    n0, n1 = (REAR + v for v in NUT2)
    return single("drawbar", s.cut(
        cyl((0, end + 1, 0), (0, REAR + 8, 0), M2), cone((0, end + 0.01, 0), (0, end - 0.5, 0), 3.2, M2),
        box(-2.1, 2.1, n0, n1, -2.45, 40), cyl((x, y, -40), (x, y, 40), M3), go(hexagon(5.7, 2.01), x, y, BAR_Z - 0.01)))


def wheel():
    """Preload wheel. Origin on the spring seat; the boss with the M2 lock nut points to -y, the screw head to +y."""
    s = cyl((0, 0, 0), (0, DISC, 0), WHEEL_D).fuse(cyl((0, -BOSS, 0), (0, 0.5, 0), 7.2)).clean()
    flute = [(6.6 * cos(k * pi / 6), 6.6 * sin(k * pi / 6)) for k in range(12)]
    return single("wheel", s.cut(
        *[cyl((a, 0.8, b), (a, DISC + 1, b), 2.4) for a, b in flute], cyl((0, -9, 0), (0, 9, 0), M2),
        cyl((0, DISC - 2.1, 0), (0, DISC + 1, 0), 4.2), go(turn(hexagon(4.2, 1.71)), y=-BOSS - 0.01)))


def plug():
    """Hand-side sheath stop and quick release. Origin on the axis at y = 0 when seated."""
    s = box(-3, 3, 0.6, 7, -3.1, 3.1).fuse(pad(0, FRONT - SEAT, FRONT + 0.4), box(-6, 6, FRONT + 0.3, 14, -5, 16)).clean()
    grip = [cyl((-7, FRONT + 0.1, z), (7, FRONT + 0.1, z), 1.4) for z in (11.0, 13.4)]
    return single("plug", s.cut(
        *grip, cyl((0, 14 - SHEATH_DEPTH, 0), (0, 15, 0), SHEATH_D), cone((0, 14.01, 0), (0, 13.4, 0), 3.3, SHEATH_D),
        cyl((0, 0, 0), (0, 9, 0), LINE_D), cone((0, 0.59, 0), (0, 1.3, 0), 2.6, LINE_D)))


# ---------------------------------------------------------------- hardware envelopes and assembly
def clamp(y):
    """M3x6 with two washers round the line, in either tray. The nuts differ in height, see hardware()."""
    x, head = PINCH[0], 1.0
    ring = lambda z: cyl((x, y, z), (x, y, z + 0.5), 7).cut(cyl((x, y, z - 1), (x, y, z + 1), 3.2))
    return {"screw_M3x6": cyl((x, y, head - 6), (x, y, head), 2.95).fuse(cyl((x, y, head), (x, y, head + 3), 5.5)),
            "washer_low": ring(DECK), "washer_high": ring(head - 0.5)}


def assembly(c=2.0, x=0.0, s=S_MIN, marks=False, release=(0.0, 0.0)):
    """All parts of one module at cage gap c, spring gap x and spring length s at x = 0. release = plug pull, lift."""
    seat = -c - TRAY - WINDOW
    shoulder = seat - REAR - x
    wheel_y = seat + s - x
    parts = {"housing": housing(marks), "cage": go(cage(marks), y=-c), "drawbar": go(drawbar(), y=shoulder),
             "wheel": go(wheel(), y=wheel_y), "plug": go(plug(), y=release[0], z=release[1])}
    ycage, ybar = -c - PINCH[1], shoulder - SHOULDER - TAIL + PINCH[1]
    for n, y, z in (("cage", ycage, CAGE_Z + 2.6 - 2.4), ("drawbar", ybar, BAR_Z + 2.0 - 2.4)):
        parts |= {f"{n}_{k}": v for k, v in clamp(y).items()}
        parts[f"{n}_nut_M3"] = go(hexagon(5.5, 2.4, 3.0), PINCH[0], y, z)
    bear = wheel_y + DISC - 2.1  # the M2 head bears here
    parts["screw_M2x16"] = cyl((0, bear, 0), (0, bear - SCREW2, 0), 1.95).fuse(cyl((0, bear, 0), (0, bear + 2, 0), 3.8))
    parts["wheel_nut_M2"] = go(turn(hexagon(4.0, 1.6, 2.0)), y=wheel_y - BOSS + 0.1)
    # flats of this nut stand against the slot's sides
    parts["rod_nut_M2"] = go(turn(hexagon(4.0, 1.6, 2.0).rotate(Vector(), Vector(0, 0, 1), 30)),
                             y=shoulder + REAR + NUT2[1] - 1.6)
    parts["spring"] = cyl((0, seat, 0), (0, wheel_y, 0), SPRING["od"]).cut(
        cyl((0, seat - 1, 0), (0, wheel_y + 1, 0), SPRING["id"]))
    for i, y in enumerate(MOUNT_Y):
        parts[f"mount_M3x10_{i}"] = cyl((0, y, FLOOR - 2.2 - 10), (0, y, FLOOR - 2.2), 2.95).fuse(
            cyl((0, y, FLOOR - 2.2), (0, y, FLOOR - 0.55), 5.7))
    return parts


def lines(c=2.0, x=0.0):
    """Line and sheath envelopes. The line is drawn to the clamp screws; the wrap is left out."""
    bar = -c - CAGE - x - SHOULDER - TAIL + PINCH[1]
    z = DECK + 0.5 + 0.25
    end = -CHANNEL - BACK + SHEATH_DEPTH
    run = lambda p, q: cyl(p, q, 0.5)
    tube = lambda a, b: cyl((0, a, 0), (0, b, 0), 2.0).cut(cyl((0, a - 1, 0), (0, b + 1, 0), 1.0))
    return {"finger_line": run((0, -c - PINCH[1], z), (0, -c, 0)).fuse(run((0, -c, 0), (0, 40, 0))),
            "servo_line": run((0, bar, z), (0, bar - PINCH[1], 0)).fuse(run((0, bar - PINCH[1], 0), (0, end - 30, 0))),
            "finger_sheath": tube(14 - SHEATH_DEPTH, 40), "servo_sheath": tube(end - 30, end)}


PRINTED = dict(housing=housing, cage=cage, drawbar=drawbar, wheel=wheel, plug=plug)


def printed():
    """Parts in print orientation on z = 0."""
    out = {"housing": housing(), "cage": cage(), "drawbar": drawbar(), "wheel": turn(wheel(), -90), "plug": turn(plug(), -90)}
    for k, s in out.items():
        b = s.BoundingBox()
        out[k] = go(s, -(b.xmin + b.xmax) / 2, -(b.ymin + b.ymax) / 2, -b.zmin)
    return out


def limits():
    """What the geometry alone allows, with the catalogue tolerances."""
    sp, wall = SPRING, S_MIN - STROKE
    hi = lambda s: sp["rate"] * (1 + sp["rate_tol"]) * (sp["free"] + sp["free_tol"] - s)
    lo = lambda s: sp["rate"] * (1 - sp["rate_tol"]) * (sp["free"] - sp["free_tol"] - s)
    row = lambda s: dict(spring_mm=round(s, 2), nominal_N=round(force(s), 1), range_N=[round(lo(s), 1), round(hi(s), 1)])
    return dict(preload_wheel_home=row(S_MIN), drawbar_on_rear_wall_cage_on_front_wall=row(wall),
                solid_length_max_mm=round(sp["solid"] * (1 + sp["solid_tol"]), 2),
                left_before_solid_mm=round(wall - sp["solid"] * (1 + sp["solid_tol"]), 2))


def main():
    sys.path[:0] = [str(HERE.parents[1]), str(HERE.parents[1] / "digits")]
    from build_bench import export_step, write_stl

    for d in ("stl", "step"):
        (HERE / d).mkdir(exist_ok=True)
    out = {}
    for k, s in printed().items():
        m = write_stl(s, HERE / f"stl/{k}.stl")
        out[k] = dict(size_mm=[round(float(v), 1) for v in m.extents], cm3=round(m.volume / 1000, 2),
                      watertight=bool(m.is_watertight))
    step = {k: export_step({"body": fn(False) if k in ("housing", "cage") else fn()}, HERE / f"step/{k}.step")
            for k, fn in PRINTED.items()}
    step["module_at_rest"] = export_step({**assembly(), **lines()}, HERE / "step/module_at_rest.step")
    rep = dict(units="mm, N", spring=SPRING, stroke_mm=STROKE, limits=limits(),
               envelope_mm=dict(length=CHANNEL + BACK + 14, width=2 * HALF, height=16 - BASE, least_pitch=22, rack_pitch=28, axis_above_base=-BASE),
               mount_holes_from_front_wall_mm=[-v for v in MOUNT_Y], print=out, step=step)
    (HERE / "module.json").write_text(json.dumps(rep, indent=1) + "\n")
    print(json.dumps(rep, indent=1))


if __name__ == "__main__":
    main()
