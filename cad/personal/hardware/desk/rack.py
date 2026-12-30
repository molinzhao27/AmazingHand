"""Desk rack for ten Feetech STS3215-C001 tendon drives: two five-channel modules and a wiring tray.

Run:  python rack.py      writes stl/, step/, rack.step, rack.glb and rack.json
Units mm. X along the rack, +Y the way the sheaths leave, Z up, z = 0 on the desk, origin at the rack centre.
Dimensions marked S come from a supplier drawing or CAD file, I are inferred, D are design choices. Sources: README.md.
"""

import json
from concurrent.futures import ProcessPoolExecutor
from math import cos, degrees, pi, radians, sin
from pathlib import Path

import cadquery as cq

HERE = Path(__file__).resolve().parent

# ---- servo, measured from the shaft axis; z from the raised front face that the deck bolts to
S_GEAR, S_LEN, S_W = 10.11, 45.22, 24.72  # S shaft to gear end, length, width
S_SHOULDER = 1.5  # S case beside the shaft sits this far under the raised face (29 against 32 mm)
S_LABEL, S_LABEL_HALF = 1.1, 7.0  # S label pad above the raised face, half width
S_REAR = 32.0  # S raised face to raised face
S_HOLES = [(x, y) for x in (-10.25, 10.25) for y in (-8.3, -29.0)]  # S four front PA2.0 holes
S_SPLINE_D, S_SPLINE_H = 5.9, 3.4  # S 25T, height above the shoulder
HORN_D, HORN_T, HORN_BC = 20.0, 2.5, 14.0  # S 19.2 (Waveshare) to 20.0 (SO-ARM100)
HORN_TOP, HORN_TOP_TOL = 3.1, 0.3  # S above the raised face: 2.8 (SO-ARM100), 3.2 (Waveshare), 3.4 if it sits on the spline
PLUG = 8.0  # I how far a mated 5264 plug may stand off the rear face. Measure it

# ---- layout, D
N, PITCH = 5, 28.0
Z_RAISED, DECK = 47.0, 5.0
Z0 = Z_RAISED + DECK  # deck top
Z_SPOOL = Z_RAISED + HORN_TOP
SIDE_GAP, WALL = 0.43, 5.5
Y_REAR, Y_FRONT = -37.5, 39.0
FOOT, FOOT_T = 12.0, 3.0
BAY = 44.0  # between the modules, wall to wall
PILOT = 2.7  # M3 forms its own thread in PETG
FREE = 3.4  # M3 clearance

# ---- line and spools, D
LINE = 0.5
FLANGE_T, GROOVE, CONE, RIM, FLANGE_R = 5.6, 2.6, 2.5, 0.9, 10.0
SPOOL_H = FLANGE_T + GROOVE + CONE + RIM
Z_LINE = Z_SPOOL + FLANGE_T + GROOVE / 2
# port: line exit from the channel centre. The bench is drilled and routed to it, so a drum of another size moves its shaft instead.
# rear: back face of the rear keeper. view: hole in the cover over the knot.
KINDS = {
    "flex": dict(core=7.65, top=10.15, keeper=8.55, port=6.75, rear=12.4, view=14.3),
    "side": dict(core=3.0, top=5.5, keeper=3.9, port=3.25, rear=10.8, view=12.0),
}
for k in KINDS.values():
    k["pitch"] = k["core"] + LINE / 2
    k["shift"] = round(k["port"] - k["pitch"], 6)  # shaft from the channel centre
SLIT = 1.8  # keeper slot for the line

# ---- sheath stop, D
SHEATH, SHEATH_BORE, LINE_BORE = 2.0, 2.2, 1.2
SL_W, SL_L, SL_H, SL_Z, SCREW_X = 14.0, 10.0, 10.0, Z0 + 0.25, 6.5
COLLAR, COLLAR_D = 6.0, 5.6
BAR_Y, BAR_T, POCKET, BAR_H = 14.0, 3.5, 18.5, 10.6
GAP_MIN, GAP_MID, GAP_MAX = 2.0, 5.0, 8.5  # slider to the bar's rear wall
BAR_BOLT_Y = 26.5
COVER_T = 2.0

PORTS = ["index_flex", "middle_flex", "ring_flex", "little_flex", "thumb_flex",
         "index_side", "middle_side", "ring_side", "little_side", "thumb_side"]


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def rod(x, y, d, z0, z1):
    return cq.Workplane("XY").circle(d / 2).extrude(z1 - z0).translate((x, y, z0))


def rod_y(x, z, d, y0, y1):
    return cq.Workplane("XZ").circle(d / 2).extrude(-(y1 - y0)).translate((x, y0, z))


def turned(points):
    """Solid of revolution about Z from (r, z) points."""
    return cq.Workplane("XZ").polyline(points).close().revolve(360, (0, 0, 0), (0, 1, 0))


def at(wp, x=0.0, y=0.0, z=0.0):
    """Move without copying the geometry, so repeated parts stay shared in STEP and meshing."""
    return cq.Workplane(wp.val().moved(cq.Location((x, y, z))))


def merge(parts):
    out = parts[0]
    for p in parts[1:]:
        out = out.union(p)
    return out


def channels(n):
    return [(i - (n - 1) / 2) * PITCH for i in range(n)]


def half(n):
    """Outer face of the end wall."""
    return (n - 1) / 2 * PITCH + S_W / 2 + SIDE_GAP + WALL


def shafts(kind, n):
    return [x + KINDS[kind]["shift"] for x in channels(n)]


def walls(kind, n):
    """(side, outer face, inner face) of both end walls. The inner faces keep their gap to a shifted servo where it moves
    closer. In the rack the outer faces and feet stay put, so that wall gets thinner. The one-servo cell grows instead."""
    h, s = half(n), KINDS[kind]["shift"]
    left, right = min(s, 0.0), max(s, 0.0)
    grow = n == 1
    return [(-1, -h + left * grow, -h + WALL + left), (1, h + right * grow, h - WALL + right)]


def edges(n):
    """Lines midway between channels, ends included."""
    return [(i - n / 2) * PITCH for i in range(n + 1)]


def bar_bolts(n):
    e = edges(n)
    return [e[0] - 0.5, *(x + 1.75 for x in e[1:-1]), e[-1] + 0.5]


def screw_edges(kind, n):
    """Where keepers and covers bolt down, midway between shafts."""
    e = [x + KINDS[kind]["shift"] for x in edges(n)]
    return [e[0], e[-1]] if n < 3 else [e[1], e[-2]]


# ---------------------------------------------------------------- printed parts
def spool(kind):
    """z = 0 on the horn. The flexor takes M3x6 set screws from below, the small drum M3x6 heads from above."""
    k = KINDS[kind]
    c, top, z1 = k["core"], k["top"], FLANGE_T + GROOVE
    s = turned([(0, 0), (FLANGE_R - 0.4, 0), (FLANGE_R, 0.4), (FLANGE_R, FLANGE_T), (c, FLANGE_T), (c, z1),
                (top, z1 + CONE), (top, SPOOL_H), (0, SPOOL_H)])
    bolts = [(HORN_BC / 2 * cos(a), HORN_BC / 2 * sin(a)) for a in (0, pi / 2, pi, 3 * pi / 2)]
    if kind == "flex":
        s = s.cut(rod(0, 0, 6.6, -1, SPOOL_H + 1))  # driver way to the horn's centre screw
        for x, y in bolts:
            s = s.cut(rod(x, y, PILOT, -1, 3.8))
    else:
        s = s.cut(rod(0, 0, 6.6, -1, 2.8))  # room for the horn screw's head
        for x, y in bolts:
            s = s.cut(rod(x, y, FREE, -1, 4)).cut(rod(x, y, 6.2, 3.0, SPOOL_H + 1))
    for a in (45, 225):  # line rises in a notch and its knot sits in the pocket on top
        r = c + 0.15
        u, v = cos(radians(a)), sin(radians(a))
        s = s.cut(rod(r * u, r * v, 1.4, FLANGE_T + 0.6, SPOOL_H + 1))
        s = s.cut(rod((r - 0.3) * u, (r - 0.3) * v, 3.0, SPOOL_H - 1.4, SPOOL_H + 1))
    return s


def keeper(kind, front, n=N):
    """Half ring that reaches into every groove closer than two line diameters, so a slack line cannot climb out."""
    k, m = KINDS[kind], 1 if front else -1  # the rear half is drawn in front and turned round, so its x runs backwards
    x0, x1 = sorted(m * w[1] for w in walls(kind, n))
    lo, hi, y1 = Z_LINE - 0.8, Z_LINE + 3.1, 13.4 if front else k["rear"]
    body = box(x0, x1, 0.15, y1, lo, hi)
    if front:
        body = body.union(box(x0, x1, 10.8, y1, Z0, lo))  # strap under the lines ties the tongues together
    for x in edges(n):
        x = max(x0 + 3.2, min(x1 - 3.2, x + m * k["shift"]))
        body = body.union(box(x - 3.2, x + 3.2, 2.8, 10.8, Z0, lo))
    flare = Z_LINE + 1.5  # above this the bore opens at 45 deg, parallel to the spool's upper cone
    cut = turned([(0, lo - 1), (k["keeper"], lo - 1), (k["keeper"], flare),
                  (k["keeper"] + hi - flare + 0.5, hi + 0.5), (0, hi + 0.5)])
    for x in sorted(m * x for x in shafts(kind, n)):
        body = body.cut(cut.translate((x, 0, 0)))
        if front:
            body = body.cut(box(x + k["pitch"] - SLIT / 2, x + k["pitch"] + SLIT / 2, 0, y1 + 1, lo, hi + 1))
    for x in sorted(m * x for x in screw_edges(kind, n)):
        body = body.cut(rod(x, 6, FREE, Z0 - 1, hi + 1)).cut(rod(x, 6, 6.2, Z0 + 6, hi + 1))
    return body if front else body.rotate((0, 0, 0), (0, 0, 1), 180)


def frame(kind, n=N):
    s0, h = KINDS[kind]["shift"], half(n)
    sides = walls(kind, n)
    (_, x0, in0), (_, x1, in1) = sides
    rib = Z_RAISED - 12
    f = box(x0, x1, Y_REAR, Y_FRONT, Z_RAISED, Z0)
    f = f.union(box(in0, in1, S_GEAR + 0.24, S_GEAR + 3.24, rib, Z_RAISED))  # takes the line pull
    f = f.union(box(in0, in1, Y_FRONT - 3, Y_FRONT, Z_RAISED - 7, Z_RAISED))
    for x in edges(n)[1:-1]:
        f = f.union(box(x + s0 - 1.2, x + s0 + 1.2, Y_REAR, S_GEAR + 0.3, rib, Z_RAISED))
    window = [(-20, 40), (32, 40), (32, 34), (13, 15), (-1, 15), (-20, 34)]  # cables pass in front of the servos
    for s, out, inn in sides:
        def span(a, b, y0, y1, z0, z1):
            return box(*sorted((a, b)), y0, y1, z0, z1)
        w = span(inn, out, Y_REAR, Y_FRONT, 0, Z_RAISED)
        foot = (cq.Workplane("XZ").polyline([(out - s, 0), (out + s * FOOT, 0), (out + s * FOOT, FOOT_T),
                                             (out, FOOT_T + FOOT), (out - s, FOOT_T + FOOT)]).close()
                .extrude(Y_REAR - Y_FRONT).translate((0, Y_REAR, 0)))
        through = span(inn - s, out + s * FOOT, -40, 40, 0, 60)
        w = w.union(foot).cut(cq.Workplane("YZ").polyline(window).close().extrude(WALL * 4)
                              .translate((out - WALL * 2, 0, 0)).intersect(through))
        w = w.cut(span(out, out + s * (FOOT + 1), -11, 11, 4, 30))  # flat for a clamp
        for y in (-27, 27):
            w = w.cut(rod(out + s * 6.5, y, 4.5, -1, 30)).cut(rod(out + s * 6.5, y, 10, 4, 30))
        for y in (-30, 30) if abs(out - inn) > WALL - 0.01 else ():  # tray bolts, nut let into the inside face
            w = w.cut(cq.Workplane("YZ").circle(FREE / 2).extrude(2 * h + 40).translate((-h - 20, y, 26)).intersect(through))
            nut = cq.Workplane("YZ").polygon(6, 5.7 / cos(pi / 6)).extrude(2.6)
            w = w.cut(nut.translate((inn if s > 0 else inn - 2.6, y, 26)))
        f = f.union(w)
    for x in bar_bolts(n):
        x = max(-h + 4, min(h - 4, x))
        f = f.union(rod(x, BAR_BOLT_Y, 8, Z0 - 10.8, Z_RAISED + 1))
    for x in shafts(kind, n):
        f = f.cut(rod(x, 0, 21.2, Z_RAISED - 0.01, Z0 + 1))
        f = f.cut(box(x - 7.35, x + 7.35, -35, -6, Z_RAISED - 0.01, Z0 + 1))
        for dx, dy in S_HOLES:
            f = f.cut(rod(x + dx, dy, 2.4, Z_RAISED - 1, Z0 + 1)).cut(rod(x + dx, dy, 4.4, Z_RAISED + 2.2, Z0 + 1))
            if dy > -10:  # open the thin sliver between this pocket and the horn hole
                f = f.cut(box(*sorted((x + dx, x + dx * 0.72)), dy - 0.4, dy + 2.1, Z_RAISED + 2.2, Z0 + 1))
    for x in bar_bolts(n):
        f = f.cut(rod(x, BAR_BOLT_Y, PILOT, Z0 - 9.8, Z0 + 1))
    for x in screw_edges(kind, n):
        for y in (-20, -6, 6):  # cover, rear keeper, front keeper
            f = f.cut(rod(x, y, PILOT, Z_RAISED + 0.2, Z0 + 1))
    return f


def bar(kind, n=N):
    """Holds the sheath sliders. Everything drops in from above with the line still threaded."""
    x0, x1 = [w[1] for w in walls(kind, n)]
    bore = KINDS[kind]["port"]
    b = box(x0, x1, BAR_Y, Y_FRONT, Z0, Z0 + BAR_H)
    y0, y1 = BAR_Y + BAR_T, BAR_Y + BAR_T + POCKET
    for x in channels(n):
        m = x + bore - SCREW_X / 2
        b = b.cut(box(m - SL_W / 2 - 0.2, m + SL_W / 2 + 0.2, y0, y1, Z0 - 1, Z0 + BAR_H + 1))
        b = b.cut(box(x + bore - 1, x + bore + 1, BAR_Y - 1, y0 + 1, Z_LINE - 1.5, Z0 + BAR_H + 1))
        b = b.cut(box(m - 6.2, m + 6.2, y1 - 1, Y_FRONT + 1, Z0 + 1.6, Z0 + BAR_H + 1))
    for x in bar_bolts(n):
        b = b.cut(rod(x, BAR_BOLT_Y, FREE, Z0 - 1, Z0 + 20)).cut(rod(x, BAR_BOLT_Y, 6.0, Z0 + BAR_H - 3.4, Z0 + 20))
    for x in cover_front(n):
        b = b.cut(rod(x, BAR_BOLT_Y + 7.5, PILOT, Z0 + 1, Z0 + 20))
    return b


def cover_front(n):
    b = bar_bolts(n)
    return [b[0], b[-1]] if n < 3 else [b[1], b[-2]]


def slider():
    """Local frame: x = 0 on the line, rear face at y = 0, z as assembled. Ø2 sheath stops on a ledge."""
    m = -SCREW_X / 2
    s = box(m - SL_W / 2, m + SL_W / 2, 0, SL_L, SL_Z, SL_Z + SL_H).edges("|Y").chamfer(0.5)
    s = s.union(rod_y(0, Z_LINE, COLLAR_D, SL_L - 1, SL_L + COLLAR))
    s = s.cut(rod_y(0, Z_LINE, COLLAR_D + 2, SL_L + 1.6, SL_L + 4.4)
              .cut(rod_y(0, Z_LINE, COLLAR_D - 1.0, SL_L + 1, SL_L + 5)))  # zip tie groove
    s = s.cut(rod_y(0, Z_LINE, LINE_BORE, -1, SL_L)).cut(rod_y(0, Z_LINE, SHEATH_BORE, 3.5, SL_L + COLLAR + 1))
    mouth = cq.Workplane("XZ").circle(1.5).workplane(offset=-1.0).circle(LINE_BORE / 2).loft()
    s = s.cut(mouth.translate((0, 0, Z_LINE)))
    s = s.cut(box(-0.4, 0.4, SL_L + 0.8, SL_L + COLLAR + 1, Z_LINE - 5, Z_LINE + 5))  # collar can close
    return s.cut(rod_y(-SCREW_X, Z_LINE, PILOT, -1, SL_L + 1))


def cover(kind, n=N, first=None):
    (_, x0, _), (_, x1, _) = walls(kind, n)
    z = Z0 + BAR_H
    c = box(x0, x1, -24, Y_FRONT, z, z + COVER_T).edges("|Z").fillet(3)
    for x in screw_edges(kind, n):
        c = c.union(rod(x, -20, 7, Z0, z + 0.1)).cut(rod(x, -20, FREE, Z0 - 1, z + 9))
    for x in cover_front(n):
        c = c.cut(rod(x, BAR_BOLT_Y + 7.5, FREE, z - 1, z + 9))
    for i, x in enumerate(shafts(kind, n)):
        c = c.cut(rod(x, 0, KINDS[kind]["view"], z - 1, z + 9))  # see the knot and the zero mark
        if first:
            t = cq.Workplane("XY").text(str(first + i), 7, 1).translate((x, -13, z + COVER_T - 0.5))
            c = c.cut(t)
    return c


def tray():
    """Bridges the inner feet: bus adapter on posts, fused power split behind it, cables underneath."""
    w, z = BAY / 2 - 0.2, FOOT_T + FOOT + 0.6
    t = box(-w, w, -36, 36, z, z + 3)
    for s in (-1, 1):
        t = t.union(box(*sorted((s * w, s * (w - 3))), -36, 36, z, 32))
        for y in (-30, 30):
            t = t.cut(cq.Workplane("YZ").circle(FREE / 2).extrude(8).translate((s * w - 4, y, 26)))
    for x in (-14, 14):
        for y in (-18.5, 18.5):  # Waveshare Bus Servo Adapter (A): 42 x 33, Ø2.5 holes at 37 x 28
            t = t.union(rod(x, y + 13, 5.6, z + 2, z + 8)).cut(rod(x, y + 13, 2.1, z + 1, z + 9))
        for y in (-31, -14):
            t = t.cut(box(x - 5, x - 1.5, y, y + 2, z - 1, z + 4)).cut(box(x + 1.5, x + 5, y, y + 2, z - 1, z + 4))
    return t


# ---------------------------------------------------------------- bought parts, simplified
def servo():
    """STS3215 envelope from the Feetech and Waveshare drawings. Shaft at x = y = 0, z as assembled."""
    z, r = Z_RAISED, 11.3
    lo, hi = S_GEAR - S_LEN, S_GEAR
    body = box(-S_W / 2, S_W / 2, lo, hi, z - S_SHOULDER - 29, z - S_SHOULDER).edges("|Z and >Y").chamfer(4)
    pad = box(-S_W / 2, S_W / 2, lo, -5, z - S_REAR, z).cut(rod(0, 0, 2 * r, z - 40, z + 1))
    label = box(-S_LABEL_HALF, S_LABEL_HALF, -33.7, -r, z - 2, z + S_LABEL).cut(rod(0, 0, 2 * r, z - 4, z + 3))
    rear = box(-8.7, 8.7, -29.2, -17.4, z - S_REAR - 1.9, z - S_REAR + 1)
    s = merge([body, pad, label, rear, rod(0, 0, 6, z - 34.6, z - 20)])
    s = s.cut(box(-10, 10, -16.2, -11.6, z - S_REAR - 0.1, z - S_REAR + 6))  # the two sockets
    for x, y in S_HOLES:
        s = s.cut(rod(x, y, 1.6, z - 4.5, z + 1))
    return s.union(rod(0, 0, S_SPLINE_D, z - 3, z - S_SHOULDER + S_SPLINE_H))


def horn():
    z = Z_SPOOL
    b = rod(0, 0, HORN_D, z - HORN_T, z).union(rod(0, 0, 10.6, z - 4.4, z - HORN_T + 0.1))
    b = b.cut(rod(0, 0, S_SPLINE_D, z - 5, Z_RAISED - S_SHOULDER + S_SPLINE_H)).cut(rod(0, 0, 3.2, z - 5, z + 1))
    for a in (0, 90, 180, 270):
        b = b.cut(rod(7 * cos(radians(a)), 7 * sin(radians(a)), 3.0, z - 5, z + 1))
    return b


def horn_screws(kind):
    """Centre M3x6, then four M3x6: set screws flush under the horn, or heads on the small drum's flange."""
    z = Z_SPOOL
    out = [rod(0, 0, 5.8, z, z + 2.3).union(rod(0, 0, 2.9, z - 4.5, z + 0.1))]
    for a in (0, 90, 180, 270):
        x, y = 7 * cos(radians(a)), 7 * sin(radians(a))
        if kind == "flex":
            out.append(rod(x, y, 2.6, z - HORN_T, z + 3.5))
        else:
            out.append(rod(x, y, 2.9, z - 3, z + 3.1).union(rod(x, y, 5.7, z + 3, z + 5.4)))
    return merge(out)


def cap_screw(length, d=2.6, head=5.5, k=3.0):
    """M3 socket cap screw, head up, seat at z = 0. Shank drawn at minor diameter where it cuts its own thread."""
    return rod(0, 0, d, -length, 0.1).union(rod(0, 0, head, 0, k))


def jack():
    return rod_y(0, 0, 2.6, -20, 0.1).union(rod_y(0, 0, 5.5, 0, 3))


def tray_bolts():
    """M3x8 button heads from inside the tray into nuts let into the frame walls."""
    out = []
    for s in (-1, 1):
        for y in (-30, 30):
            b = cap_screw(8, d=2.9, k=1.7).rotate((0, 0, 0), (0, 1, 0), -90 * s)
            nut = (cq.Workplane("YZ").polygon(6, 5.5 / cos(pi / 6)).circle(1.5).extrude(2.4)
                   .translate((BAY / 2 + WALL - 2.5 if s > 0 else -BAY / 2 - WALL + 0.1, 0, 0)))
            out += [b.translate((s * (BAY / 2 - 3.2), y, 26)), nut.translate((0, y, 26))]
    return merge(out)


def adapter():
    z = FOOT_T + FOOT + 0.6 + 8
    b = box(-16.5, 16.5, -21, 21, z, z + 1.6).translate((0, 13, 0))
    for x in (-14, 14):
        for y in (-18.5, 18.5):
            b = b.cut(rod(x, y + 13, 2.5, z - 1, z + 3))
    return b.union(box(-11, 11, -14 + 13, 14 + 13, z + 1.5, z + 12))


# ---------------------------------------------------------------- module and rack
def module_parts(kind, n=N, gap=GAP_MID, first=1, names=None):
    """[(name, solid, colour group)] with the module centred on x = 0."""
    k, ch = KINDS[kind], channels(n)
    screws = screw_edges(kind, n)
    names = names or [f"{kind}{i + 1}" for i in range(n)]
    out = [("frame", frame(kind, n), "frame"), ("bar", bar(kind, n), "bar"), ("cover", cover(kind, n, first), "cover"),
           ("keeper_front", keeper(kind, True, n), "keeper"), ("keeper_rear", keeper(kind, False, n), "keeper")]
    sv, hn, hs, sp, sl = servo(), horn(), horn_screws(kind), spool(kind), slider()
    ys = BAR_Y + BAR_T + gap
    jk, line = jack(), rod_y(0, Z_LINE, LINE, 0, ys + 3.5)
    ring = turned([(k["core"], Z_LINE - 0.25), (k["core"] + LINE, Z_LINE - 0.25),
                   (k["core"] + LINE, Z_LINE + 0.25), (k["core"], Z_LINE + 0.25)])
    line = at(line, k["pitch"]).union(ring)
    sheath = rod_y(0, Z_LINE, SHEATH, ys + 3.5, ys + SL_L + COLLAR).cut(rod_y(0, Z_LINE, 1.0, ys, ys + 50))
    for x, nm in zip(ch, names):
        lx, x = x + k["port"], x + k["shift"]
        out += [(f"{nm}_servo", at(sv, x), "servo"), (f"{nm}_horn", at(hn, x), "metal"),
                (f"{nm}_horn_screws", at(hs, x), "screw"), (f"{nm}_spool", at(sp, x, 0, Z_SPOOL), "spool_" + kind),
                (f"{nm}_slider", at(sl, lx, ys), "slider"),
                (f"{nm}_jack", at(jk, lx - SCREW_X, ys + SL_L + 10 - gap, Z_LINE), "screw"),
                (f"{nm}_line", at(line, x), "line"), (f"{nm}_sheath", at(sheath, lx), "sheath")]
    bolts = [cap_screw(16).translate((x, BAR_BOLT_Y, Z0 + BAR_H - 3.4)) for x in bar_bolts(n)]
    bolts += [cap_screw(10).translate((x, y, Z0 + 6)) for x in screws for y in (-6, 6)]
    bolts += [cap_screw(16, k=1.7).translate((x, -20, Z0 + BAR_H + COVER_T)) for x in screws]
    bolts += [cap_screw(10, k=1.7).translate((x, BAR_BOLT_Y + 7.5, Z0 + BAR_H + COVER_T)) for x in cover_front(n)]
    out.append(("fasteners", merge(bolts), "screw"))
    return out


MODULE_X = half(N) + BAY / 2


def rack_parts():
    out = []
    for s, kind, first in ((-1, "flex", 1), (1, "side", 6)):
        for nm, wp, c in module_parts(kind, first=first, names=PORTS[first - 1:first + 4]):
            nm = nm if nm.split("_")[0] in {p.split("_")[0] for p in PORTS} else f"{kind}_{nm}"
            out.append((nm, at(wp, s * MODULE_X), c))
    return out + [("tray", tray(), "frame"), ("tray_bolts", tray_bolts(), "screw"), ("bus_adapter", adapter(), "board")]


def ports():
    out = {}
    y = BAR_Y + BAR_T + GAP_MID + SL_L + COLLAR
    for i, name in enumerate(PORTS):
        kind = "flex" if i < 5 else "side"
        x = (-MODULE_X if i < 5 else MODULE_X) + channels(N)[i % 5] + KINDS[kind]["port"]
        out[name] = {"xyz": [round(x, 3), y, round(Z_LINE, 3)], "direction": [0.0, 1.0, 0.0], "radius": KINDS[kind]["pitch"]}
    return out


FLIP = ((0, 0, 0), (1, 0, 0), 180)
STAND = ((0, 0, 0), (1, 0, 0), 90)
PRINTS = {  # stem: (solid, turn onto the bed, count for the ten-channel rack)
    "frame_flex": (lambda: frame("flex"), FLIP, 1),
    "frame_side": (lambda: frame("side"), FLIP, 1),
    "bar_flex": (lambda: bar("flex"), None, 1),
    "bar_side": (lambda: bar("side"), None, 1),
    "keeper_flex_front": (lambda: keeper("flex", True), FLIP, 1),
    "keeper_flex_rear": (lambda: keeper("flex", False), FLIP, 1),
    "keeper_side_front": (lambda: keeper("side", True), FLIP, 1),
    "keeper_side_rear": (lambda: keeper("side", False), FLIP, 1),
    "cover_flex": (lambda: cover("flex", first=1), FLIP, 1),
    "cover_side": (lambda: cover("side", first=6), FLIP, 1),
    "spool_flex": (lambda: spool("flex"), None, 5),
    "spool_side": (lambda: spool("side"), None, 5),
    "slider": (slider, STAND, 10),
    "tray": (tray, None, 1),
}
CELL = {  # one-servo first fit: the same functions with n = 1, not part of the rack count
    "cell_frame": (lambda: frame("flex", 1), FLIP, 1),
    "cell_bar": (lambda: bar("flex", 1), None, 1),
    "cell_keeper_front": (lambda: keeper("flex", True, 1), FLIP, 1),
    "cell_keeper_rear": (lambda: keeper("flex", False, 1), FLIP, 1),
    "cell_cover": (lambda: cover("flex", 1), FLIP, 1),
}


def on_bed(wp, turn):
    s = wp.val() if turn is None else wp.rotate(*turn).val()
    b = s.BoundingBox()
    return s.translate(cq.Vector(-(b.xmin + b.xmax) / 2, -(b.ymin + b.ymax) / 2, -b.zmin))


COLORS = {"frame": "3b4245", "bar": "59666a", "cover": "c9d0d1", "keeper": "8b999c", "spool_flex": "e2803a",
          "spool_side": "2f9c95", "slider": "f0ead9", "servo": "17191b", "metal": "c4c8cb", "screw": "8d9296",
          "line": "f6e04b", "sheath": "f7f7f4", "board": "1c5b45"}


def rgb(name, a=1.0):
    return [int(COLORS[name][i:i + 2], 16) / 255 for i in (0, 2, 4)] + [a]


def export_glb(parts, path):
    import numpy as np
    import trimesh as tm

    scene = tm.Scene()
    for name, wp, c in parts:
        pts, tri = wp.val().tessellate(0.06 if c not in ("servo", "frame") else 0.1, 0.35)
        m = tm.Trimesh(np.array([p.toTuple() for p in pts]) * 0.001, tri)
        m = tm.graph.smooth_shade(m, angle=0.5)
        metal = c in ("metal", "screw")
        m.visual = tm.visual.TextureVisuals(material=tm.visual.material.PBRMaterial(
            name=c, baseColorFactor=[*(round(255 * v ** 2.2) for v in rgb(c)[:3]), 255],  # glTF wants linear colour
            metallicFactor=0.75 if metal else 0.0, roughnessFactor=0.35 if metal else 0.6))
        scene.add_geometry(m, geom_name=name, node_name=name)
    scene.export(path, include_normals=True)
    return scene.bounds * 1000


def export_part(stem):
    make, turn, _ = {**PRINTS, **CELL}[stem]
    wp = make()
    assert len(wp.solids().vals()) == 1 and wp.val().isValid(), stem
    cq.exporters.export(cq.Workplane(on_bed(wp, None)), str(HERE / "step" / f"{stem}.step"))
    on_bed(wp, turn).exportStl(str(HERE / "stl" / f"{stem}.stl"), 0.02, 0.15)


def export_step(_):
    asm = cq.Assembly(name="desk_rack")
    for name, wp, c in rack_parts():
        asm.add(wp, name=name, color=cq.Color(*rgb(c)))
    asm.export(str(HERE / "rack.step"))


def main():
    for d in ("stl", "step"):
        (HERE / d).mkdir(exist_ok=True)
        for old in (HERE / d).glob(f"*.{d}"):
            old.unlink()
    with ProcessPoolExecutor(5) as pool:
        jobs = [pool.submit(export_step, 0), *(pool.submit(export_part, s) for s in {**PRINTS, **CELL})]
        bounds = export_glb(rack_parts(), HERE / "rack.glb")
        for j in jobs:
            j.result()
    data = {
        "units": "mm", "frame": "x along the rack, +y sheath exit, z up, z = 0 on the desk, origin at the rack centre",
        "glb": "rack.glb is the same frame in metres",
        "ports": ports(), "bounds_mm": [[round(float(v), 2) for v in b] for b in bounds],
        "bounds_note": "hardware only: each drawn sheath ends at its port, so start yours there",
        "sheath_mm": {"od": SHEATH, "id": 1.0, "line": LINE},
        "port_y_adjust_mm": [GAP_MIN - GAP_MID, GAP_MAX - GAP_MID],
        "servo_ids": {p: i + 1 for i, p in enumerate(PORTS)},
        "counts": {k: v[2] for k, v in PRINTS.items()},
        "first_fit_counts": {**{k: v[2] for k, v in CELL.items()}, "spool_flex": 1, "spool_side": 1, "slider": 1},
    }
    (HERE / "rack.json").write_text(json.dumps(data, indent=1) + "\n")
    print(json.dumps(data["bounds_mm"]), f"flexor turn for 31.4 mm {degrees(31.4 / KINDS['flex']['pitch']):.0f} deg")


if __name__ == "__main__":
    main()
