"""Solids for the four assist lines, in the hand frame at rest. Millimetres.

palm_10 gets four eyelets and a sheath block (unions) plus their holes (subtractions).
The four proximal links are replaced. A clamp bar and one M2 screw are new.
"""

from math import cos, degrees, pi, radians, sin

import cadquery as cq
import numpy as np
from cadquery import Edge, Solid, Vector, Wire

from digits import digit
from hardware.frames import LINKS
from hardware.wear.lips import bent, link
from palm import loc
from rig import apply

from .geometry import (
    BORE, EYE, FINGERS, HEEL, LIP_RHO, PORTS, STOP_Y,
)

# --- Eyelet
WALL = 1.2  # below the hole
HALF = 2.3
ROOT_IN = 0.6  # how far the boss reaches into the knuckle block
FRONT_V, BACK_V = -1.65, -8.6
RHO, MARGIN = 4.0, 8.0  # rounded entries, as in hardware/wear/lips.py
# --- Sheath block in the wrist window
SEAT_D = 2.3  # 2 x 1 mm PTFE
BLOCK_X, BLOCK_Z = 8.6, (-6.8, -1.4)
SPLIT_Z = -3.6
SHELF_Y = 6.2  # the bores are fully enclosed in front of this
SCREW_Y, SCREW_PILOT, PILOT_Z = 3.2, 1.6, -9.6
ACCESS_D = 4.4
BAR = (7.9, (0.5, 5.9), (-3.35, -0.9))
SHEATH_OD, SQUEEZE = 2.0, 0.2
# --- Proximal link
TROUGH = 1.2  # width of the lip at the tunnel
MOUTH = 0.11  # extra room towards the middle per mm of lip offset, because the braid arrives at an angle
FLARE = 2.2  # widening per mm of depth over the line's own drift, for a fully bent finger
POCKET_W, POCKET_L = digit.POCKET_W, digit.POCKET_L
INNER = 1.7  # inner side of the pocket, 0.85 mm from the main line's tunnel


def rod(a, b, d):
    v = Vector(*b) - Vector(*a)
    return Solid.makeCylinder(d / 2, v.Length, Vector(*a), v)


def box(x, y, z):
    (x0, x1), (y0, y1), (z0, z1) = (sorted(i) for i in (x, y, z))
    return Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, Vector(x0, y0, z0))


def one(name, shape):
    s = shape.clean().Solids()
    if len(s) != 1 or not s[0].isValid():
        raise ValueError((name, len(s), [i.isValid() for i in s]))
    return s[0]


def _turned_entry(c, inward, way):
    """Rounded mouth at c. `way` is where the line goes once outside."""
    inward, way = (np.asarray(v, float) / np.linalg.norm(v) for v in (inward, way))
    out = way @ -inward
    angle = degrees(np.arccos(out)) + MARGIN
    return bent(c, inward, way + inward * out, RHO, angle, RHO * sin(radians(angle)), BORE, lead=2.0)


def eyelet(a, n):
    """(boss, its hole) for one finger. The hole also passes through the old block."""
    k, spec = a.at[n], a.h.specs[n]
    y = lambda v: v - k.pivot
    top = -k.R - 0.2 + ROOT_IN
    low = k.eye_z - BORE - WALL
    drop = -k.R - 0.2 - low
    # Side view: 45 degree ramp at the back, so it prints with the wrist face down.
    side = [(BACK_V, top), (BACK_V, low + drop), (BACK_V + drop, low), (FRONT_V - 0.6, low),
            (FRONT_V, low + 0.6), (FRONT_V, top)]
    w = Wire.makePolygon([Vector(-HALF, y(v), z) for v, z in side], close=True)
    boss = Solid.extrudeLinear(w, [], Vector(2 * HALF, 0, 0))
    c = 0.7
    front = [(-HALF, top + 1), (HALF, top + 1), (HALF, low + c), (HALF - c, low), (-HALF + c, low), (-HALF, low + c)]
    w = Wire.makePolygon([Vector(x, y(BACK_V - 1), z) for x, z in front], close=True)
    boss = boss.intersect(Solid.extrudeLinear(w, [], Vector(0, 12, 0)))
    inv = np.linalg.inv(spec.frame)
    rear, mouth = (apply(inv, p) for p in a.eye(n))
    px, pz = PORTS[n]
    way = apply(inv, [px, HEEL, pz]) - rear
    along = (mouth - rear) / np.linalg.norm(mouth - rear)
    hole = rod(rear, mouth + along * 0.5, 2 * BORE).fuse(*_turned_entry(rear, along, way))
    # A shallow trumpet: the line leaves within about 20 degrees, sideways only.
    rho, wide = 2.0, radians(22)
    trumpet = (cq.Workplane("XY").moveTo(0, -rho * sin(wide)).lineTo(BORE, -rho * sin(wide))
               .radiusArc((BORE + rho * (1 - cos(wide)), 0), rho).lineTo(BORE + 0.35, 0.6).lineTo(0, 0.6).close()
               .revolve(360, (0, 0), (0, 1)).val())
    end = [mouth[0], y(FRONT_V), mouth[2]]
    hole = hole.fuse(trumpet.moved(cq.Location(Vector(*end))))
    place = loc(spec.frame)
    hole = one(n + " hole", hole).moved(place)
    return one(n + " eyelet", boss.moved(place).cut(hole)), hole


def seats(a):
    """(block, clamp bar, screw, access hole) at the wrist."""
    z0, z1 = BLOCK_Z
    rise = z1 - SPLIT_Z
    side = [(0, z0), (HEEL, z0), (HEEL, z1), (SHELF_Y + rise, z1), (SHELF_Y, SPLIT_Z), (0, SPLIT_Z)]
    w = Wire.makePolygon([Vector(-BLOCK_X, y, z) for y, z in side], close=True)
    block = Solid.extrudeLinear(w, [], Vector(2 * BLOCK_X, 0, 0))
    screw_hole = rod((0, SCREW_Y, 0), (0, SCREW_Y, PILOT_Z), SCREW_PILOT)
    cuts = [screw_hole]
    x, (y0, y1), (b0, b1) = BAR
    bar = box((-x, x), (y0, y1), (b0, b1))
    bar = cq.Workplane(obj=bar).edges("|Y and >Z").chamfer(0.5).val()
    bar_cuts = [rod((0, SCREW_Y, -9), (0, SCREW_Y, 3), 2.2)]
    # A sheath resting in its seat reaches this height. The groove sits SQUEEZE lower.
    groove = SPLIT_Z - SEAT_D / 2 + SHEATH_OD - SQUEEZE - SEAT_D / 2
    for n in FINGERS:
        px, pz = PORTS[n]
        cuts += [rod((px, -1, pz), (px, STOP_Y, pz), SEAT_D), rod((px, STOP_Y - 1, pz), (px, HEEL + 1, pz), 2 * BORE)]
        cuts += _turned_entry([px, HEEL, pz], [0, -1, 0], a.eye(n)[0] - np.array([px, HEEL, pz]))
        cuts.append(Solid.makeCone(SEAT_D / 2 + 0.35, SEAT_D / 2, 0.7, Vector(px, 0, pz), Vector(0, 1, 0)))
        bar_cuts.append(rod((px, -1, groove), (px, 9, groove), SEAT_D))
    head = cq.Workplane(obj=Solid.makeCylinder(1.9, 1.3, Vector(0, SCREW_Y, b1))).edges(">Z").fillet(0.5).val()
    key = cq.Workplane("XY", origin=(0, SCREW_Y, b1 + 0.6)).polygon(6, 1.3 / cos(pi / 6)).extrude(1).val()
    # Drawn at the pilot size inside the plastic, so it does not claim thread overlap.
    screw = head.cut(key).fuse(rod((0, SCREW_Y, b1 + 0.2), (0, SCREW_Y, b1 - 8), SCREW_PILOT))
    access = rod((0, SCREW_Y, 5.5), (0, SCREW_Y, 14), ACCESS_D)
    return (one("seats", block.cut(*cuts)), one("bar", bar.cut(*bar_cuts)), one("screw", screw),
            one("access", access), one("pilot", screw_hole))


def link_tools(a, n):
    """Lip, tunnel, knot pocket and tail hole, in the straight frame of the proximal link."""
    k, s = a.at[n], a.at[n].side
    ye, z = k.lip_y, -k.lip_z
    ku, ky, _ = k.knot
    u = s * k.lip_u
    # Open lip, seen from the side.
    cy, cz = k.lip_centre
    inner, outer = u - s * (TROUGH / 2 + MOUTH * k.lip_u), u + s * TROUGH / 2
    at = lambda y, zz: Vector(min(inner, outer), y, zz)
    r = LIP_RHO
    mid = at(cy - r * sin(pi / 4), cz + r * cos(pi / 4))
    edges = [Edge.makeLine(at(0, z + BORE), at(cy, z + BORE)), Edge.makeLine(at(cy, z + BORE), at(cy, cz + r)),
             Edge.makeThreePointArc(at(cy, cz + r), mid, at(cy - r, cz)),
             Edge.makeLine(at(ye, cz), at(ye, -k.R - 2)), Edge.makeLine(at(ye, -k.R - 2), at(0, -k.R - 2)),
             Edge.makeLine(at(0, -k.R - 2), at(0, z + BORE))]
    trough = Solid.extrudeLinear(Wire.assembleEdges(edges), [], Vector(TROUGH + MOUTH * k.lip_u, 0, 0))
    top = cz
    low = -k.R - 2
    wedge = Wire.makePolygon([Vector(x, ye - 1.8, zz) for x, zz in (
        (inner + s * 0.3, top), (inner, top), (inner - s * FLARE * k.slope * (top - low), low), (inner + s * 0.3, low))], close=True)
    trough = trough.fuse(Solid.extrudeLinear(wedge, [], Vector(0, 1.8, 0)))
    trough = trough.cut(digit._cyl_x(0, k.R - digit.DISC_INSET, -30, 30))  # leave the tongue whole
    trough = max(trough.Solids(), key=lambda i: i.Volume())
    end = np.array([s * ku, ky, z])
    start = np.array([u, cy, z])
    v = (end - start) / np.linalg.norm(end - start)
    tail = np.array([s * 3.7, ky + POCKET_L, z])
    out = np.array([s * 0.6, 0.8, 0])
    return [
        trough,
        rod(start - v * 0.4, end + v * 0.5, 2 * BORE),
        box((s * INNER, s * 14), (ky, ky + POCKET_L), (z - POCKET_W / 2, z + POCKET_W / 2)),
        rod(tail - out * 0.8, tail + out * 12, 2 * BORE),
    ]


def proximal(a, n):
    base = link(n, "proximal")
    shape = one(n + " proximal", base.cut(*link_tools(a, n)))
    return shape.moved(loc(a.h.neutral[LINKS[n][0]]))


def build(a):
    """name -> (op, bone, target, group, solid)"""
    out = {}
    for n in FINGERS:
        out[f"{n}_proximal"] = ("replace", LINKS[n][0], None, "link", proximal(a, n))
        boss, hole = eyelet(a, n)
        out[f"{n}_assist_eyelet"] = ("union", 0, "palm_10", "frame", boss)
        out[f"{n}_assist_hole"] = ("subtract", 0, "palm_10", "frame", hole)
    block, bar, screw, access, pilot = seats(a)
    out["assist_seats"] = ("union", 0, "palm_10", "frame", block)
    out["assist_screw_access"] = ("subtract", 0, "palm_10", "frame", access)
    out["assist_screw_pilot"] = ("subtract", 0, "palm_10", "frame", pilot)
    out["assist_sheath_clamp"] = ("add", 0, None, "carrier", bar)
    out["assist_clamp_screw"] = ("add", 0, None, "steel", screw)
    return out
