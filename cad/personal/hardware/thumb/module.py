"""Thumb opposition hinge at the CMC. Millimetres and degrees, hand frame at rest (q = 0).

    from hardware.thumb.module import build      # cad/personal on sys.path
    part = build("thumb")

Joint frame J used for all dimensions below: origin at the hinge centre, +Y along the first
metacarpal, +Z dorsal, +X inboard along the pin. Positive q swings +Y towards -Z (palmar).

  |x| <= 2.4         tongue of the carrier, turning on a 3 mm dowel pin
  2.7 < |x| <= 5.4   two ears of the fixed fork
  x = 7.6 .. 9.1     thumb flexor, beside the hinge and across the pin axis
  z = -7.6           opposition line, palmar of the pin
  z = +5.6           elastic return, a doubled cord over the tongue rim
"""

from math import cos, radians, sin, tan

import cadquery as cq
import numpy as np
from cadquery import Solid, Vector
from OCP.gp import gp_Trsf
from scipy.spatial import ConvexHull

from digits import digit
from mechanism import dimensions
from rig import Hand, NAMES, apply, transform

# --- Axis
PHI = 8.0  # roll of the axis about the metacarpal, from the horizontal perpendicular
OUTBOARD = 9.8  # hinge centre, measured from the anatomical CMC along the axis
Q_MIN, Q_MAX = 0.0, 36.0
REST_GAP, OUT_GAP = 0.25, 1.0  # deg to the hard stops beyond the limits
FIST = {"q": 28.0, "mcp_bench": 34.0, "ip": 64.0}  # outside fist with room for covers, see README

# --- Hinge
TONGUE, SIDE_GAP, HALF = 2.4, 0.3, 5.4  # half widths along the pin
R_TONGUE, R_EAR, RADIAL_GAP = 4.8, 6.2, 0.35
PIN_D, PIN_L, PIN_PRESS, PIN_RUN = 3.0, 10.0, 3.0, 3.2
TOP, BOTTOM, REAR = 7.6, -9.4, -9.0
DORSAL = 55.0  # polar angle of the rest stop, 0 = +Y, 90 = +Z
PALMAR = -90.0 - Q_MAX / 2  # fixed face of the outward stop

# --- Lines, J coordinates
BORE, BOSS, FLARE = 1.7, 2.1, 1.25  # diameter, wall radius, mouth radius
FLEX_FIXED = ((7.8, -8.6, 2.67), (7.7, -4.5, 1.4))
FLEX_MOVING = (8.2, 5.5, 0.0)
SIDE_FIXED = ((5.4, REAR, -7.6), (4.2, -2.6, -7.6))
SIDE_ANCHOR = (2.6, 8.5, -7.6)  # proximal wall of the stopper pocket
POCKET = (3.4, 4.2)
CORD, CORD_X = 1.2, 1.5
CORD_Z = R_TONGUE + CORD / 2 + 0.2
CLAMP_Y, TAIL_Y = 14.5, (17.5, 21.5)
SCREW_PILOT = 1.6

# --- Land for the palm strut
LAND = ((-3.0, 3.0), (-12.0, REAR + 0.2), (-4.6, 0.4))
ROOT = (0.0, -10.4, -2.1)

# --- Digit socket. Same pocket, bolts and position as the former palm socket
SOCKET_REAR, SOCKET_LIP, SOCKET_CLEAR, M2_LENGTH = -21.0, -8.65, 0.20, 16.0

# Straightest wrist lanes, hand frame. See README before swapping them.
LANES = {"flex": (-24.0, 11.4, 7.2), "side": (-24.0, 11.4, -7.2)}


# ---------------------------------------------------------------- frames
def frames(hand=None):
    """(J, unit axis, thumb digit). J is a 4x4 joint-to-hand transform at rest."""
    hand = hand or Hand()
    cmc = hand.frames("rest")[NAMES.index("thumb"), 0]
    bone, root = cmc[:3, 1], cmc[:3, 3]
    level = np.cross([0, 0, 1], bone)
    level /= np.linalg.norm(level)
    level *= np.sign(-level[0])
    axis = cos(radians(PHI)) * level + sin(radians(PHI)) * np.cross(level, bone)
    turn = np.column_stack([-axis, bone, np.cross(-axis, bone)])
    return transform(turn, root + OUTBOARD * axis), axis, dimensions(hand)["thumb"]


def swing(q, joint=None):
    """Hand-frame motion of everything on the carrier for a joint angle in degrees."""
    joint = frames()[0] if joint is None else joint
    c, s = cos(radians(q)), sin(radians(q))
    r = np.array([[1, 0, 0], [0, c, s], [0, -s, c]])
    return joint @ transform(r) @ np.linalg.inv(joint)


def location(matrix):
    t = gp_Trsf()
    t.SetValues(*np.asarray(matrix, float)[:3, :].ravel())
    return cq.Location(t)


# ---------------------------------------------------------------- solids
def box(x, y, z):
    return Solid.makeBox(x[1] - x[0], y[1] - y[0], z[1] - z[0], Vector(x[0], y[0], z[0]))


def rod(a, b, r):
    v = Vector(*map(float, b)) - Vector(*map(float, a))
    return Solid.makeCylinder(r, v.Length, Vector(*map(float, a)), v)


def disc(r, x0, x1):
    return Solid.makeCylinder(r, x1 - x0, Vector(x0, 0, 0), Vector(1, 0, 0))


def mouth(p, pole=(1, 0, 0)):
    # The poles have to stay clear of the bore, as in digit.py.
    return Solid.makeSphere(FLARE, Vector(*p), Vector(*pole), -90, 90, 360)


def sector(a0, a1, half=30.0):
    k = max(2, int((a1 - a0) // 20) + 2)
    pts = [(0.0, 0.0)] + [
        (90 * cos(radians(a)), 90 * sin(radians(a))) for a in np.linspace(a0, a1, k)
    ]
    w = cq.Wire.makePolygon([Vector(-half, y, z) for y, z in pts], close=True)
    return Solid.extrudeLinear(w, [], Vector(2 * half, 0, 0))


def hull(points):
    """Convex solid with one planar face per side."""
    p = np.unique(np.round(np.asarray(points, float), 6), axis=0)
    planes = {tuple(np.flatnonzero(np.abs(p @ e[:3] + e[3]) < 2e-4)): e for e in ConvexHull(p).equations}
    faces = []
    for ids, eq in planes.items():
        v = p[list(ids)]
        c = v.mean(0)
        u = v[np.argmax(np.linalg.norm(v - c, axis=1))] - c
        u /= np.linalg.norm(u)
        w = np.cross(eq[:3], u)
        order = np.argsort(np.arctan2((v - c) @ w, (v - c) @ u))
        ring = [Vector(*v[i]) for i in order]
        faces.append(cq.Face.makeFromWires(cq.Wire.makePolygon(ring, close=True)))
    return single("hull", Solid.makeSolid(cq.Shell.makeShell(faces)))


def section(x, y, z, c=1.6):
    """Chamfered rectangle in the plane Y = y."""
    (x0, x1), (z0, z1) = x, z
    return [
        (u, y, v)
        for u, v in [
            (x0 + c, z0), (x1 - c, z0), (x1, z0 + c), (x1, z1 - c),
            (x1 - c, z1), (x0 + c, z1), (x0, z1 - c), (x0, z0 + c),
        ]
    ]


def single(name, shape):
    shape = shape.clean() if name != "hull" else shape
    solids = shape.Solids()
    if len(solids) != 1 or not solids[0].isValid() or solids[0].Volume() <= 0:
        raise ValueError(f"{name}: expected one valid solid, got {len(solids)}")
    return solids[0]


def fixed_part():
    """Fork, both line eyelets, the elastic's loop bar and the land, in J."""
    front = sector(PALMAR, DORSAL)
    body = hull(section((-HALF, HALF), REAR, (BOTTOM, TOP), 1.2)
                + section((-HALF, HALF), R_EAR + 1, (BOTTOM, TOP), 1.2))
    a, b = map(np.array, SIDE_FIXED)
    body = body.fuse(rod(a, b + (b - a) * 0.2, BOSS), box((0, a[0]), (REAR, -2), (BOTTOM, -5.5)))
    body = body.cut(front.cut(disc(R_EAR, -HALF, HALF)))
    # Tongue and neck sweep, then an open slot that shows the elastic
    s = TONGUE + SIDE_GAP
    slot = box((-s, s), (-30, 30), (-30, 30))
    body = body.cut(disc(R_TONGUE + RADIAL_GAP, -s, s), front.intersect(slot),
                    box((-s, s), (-6.0, 9), (3.4, 20)))
    a, b = map(np.array, FLEX_FIXED)
    body = body.fuse(rod(a, b, BOSS), box((HALF - 0.6, a[0]), (a[1], b[1]), (0.2, 3.3)), box(*LAND))
    tools = [disc(PIN_PRESS / 2, -20, 20)]
    for a, b in (FLEX_FIXED, SIDE_FIXED):
        d = np.subtract(b, a) / np.linalg.norm(np.subtract(b, a))
        pole = (0, 0, 1) if a is SIDE_FIXED[0] else (1, 0, 0)
        tools += [rod(np.array(a) - 2 * d, np.array(b) + 2 * d, BORE / 2), mouth(a, pole), mouth(b, pole)]
    for x in (-CORD_X, CORD_X):
        tools.append(rod((x, REAR - 1, CORD_Z), (x, -5, CORD_Z), BORE / 2))
    tools.append(box((-CORD_X - 0.85, CORD_X + 0.85), (REAR - 1, REAR + 1.2), (CORD_Z - 0.85, CORD_Z + 0.85)))
    return single("fixed", body.cut(*tools))


def carrier_part(seat, d):
    """Tongue, stops, metacarpal beam and the digit socket, in J. seat: digit frame in J."""
    i = digit.base_interface(d.lengths, d.widths)
    half_w = i["tab_box_x"][1] + 1.7
    zs = (0.15 - (M2_LENGTH - 1.8) / 2, 0.15 + (M2_LENGTH - 1.8) / 2)
    block = [apply(seat, p) for y in (SOCKET_REAR, SOCKET_LIP) for p in section((-half_w, half_w), y, zs, 1.45)]
    rear = block[:8]
    a = section((-HALF, HALF), 0.0, (BOTTOM, TOP), 1.2)
    b = section((-HALF, HALF), 13.4, (BOTTOM, TOP), 1.2)
    c = section((-4.6, 8.6), 21.0, (-6.2, 8.2), 1.6)
    body = hull(a + b).fuse(hull(b + c), hull(c + rear), hull(block))
    # Shoulders share the space outside the ears with the fork by angle
    lo, hi = PALMAR + Q_MAX + OUT_GAP, DORSAL - REST_GAP
    body = body.intersect(sector(lo, hi))
    for x in ((-20, -TONGUE), (TONGUE, 20)):
        body = body.cut(disc(R_EAR + RADIAL_GAP, *x))
    body = body.fuse(disc(R_TONGUE, -TONGUE, TONGUE))
    # Flexor tube, open air at the pin axis, then to the digit's own tunnel
    p, e = np.array(FLEX_MOVING), apply(seat, [0, SOCKET_REAR, i["flexor_exit"][2]])
    m = p + (e - p) * 0.8
    body = body.fuse(rod(p, m, BOSS), box((HALF - 2.5, p[0]), (R_EAR + 0.6, 14), (-1.8, 1.8)))
    exit_ = apply(seat, i["flexor_exit"])
    line = (e - p) / np.linalg.norm(e - p)
    s = np.array(SIDE_ANCHOR)
    w, l = POCKET
    aim = np.array([SIDE_FIXED[1][0] - s[0], -8.5, 0.0])  # mean direction to the fixed eyelet
    aim /= np.linalg.norm(aim)
    tools = [
        disc(PIN_RUN / 2, -20, 20),
        rod(p - 2 * line, e, BORE / 2), mouth(p), mouth(e), rod(e, exit_, 1.25),
        rod(s - aim * 0.5, s + aim * 9, BORE / 2), mouth(s + aim * (s[1] - 2.6) / -aim[1], (0, 0, 1)),
        box((s[0] - w / 2, s[0] + w / 2), (s[1], s[1] + l), (-20, s[2] + w / 2)),
        # Elastic: flat tunnel on the tongue rim, clamp screw, window for the tails
        box((-CORD_X - 0.05, CORD_X + 0.05), (0, TAIL_Y[1]), (R_TONGUE, R_TONGUE + 1.6)),
        rod((0, CLAMP_Y, CORD_Z), (0, CLAMP_Y, 20), SCREW_PILOT / 2),
        box((-CORD_X - 0.05, CORD_X + 0.05), TAIL_Y, (R_TONGUE, 20)),
    ]
    pocket = digit.base_pocket(d.lengths, d.widths, SOCKET_CLEAR)
    relief = box((-2, 2), (-17.55, -12.95), (3, 11))
    return single("carrier", body.cut(*tools, *[t.moved(location(seat)) for t in (pocket, relief)]))


def socket_bolts(d):
    """Two M2x16 cap screws and nuts, digit frame. Plain envelopes without threads."""
    h = M2_LENGTH - 1.8
    z, out = 0.15 - h / 2, {}
    for j, (x, y) in enumerate(digit.base_interface(d.lengths, d.widths)["bolt_xy"]):
        head = Solid.makeCylinder(1.9, 1.1, Vector(x, y, z - 1.1))
        out[f"bolt{j}"] = head.fuse(Solid.makeCylinder(1.0, M2_LENGTH, Vector(x, y, z))).clean()
        out[f"nut{j}"] = (cq.Workplane("XY", origin=(x, y, z + h)).polygon(6, 4 / cos(radians(30)))
                          .circle(1.01).extrude(1.6).val())
    return out


# ---------------------------------------------------------------- interface
def line_paths(joint, seat, exit_z):
    """Callable q -> centre lines in the hand frame, wrist side first."""
    inside = apply(seat, [[0, SOCKET_REAR, exit_z], [0, digit.TAB_Y[0], exit_z]])
    moving = {"flex": np.vstack([FLEX_MOVING, inside]), "side": np.array([SIDE_ANCHOR])}
    fixed = {"flex": np.array(FLEX_FIXED), "side": np.array(SIDE_FIXED)}

    def paths(q=0.0):
        m = swing(q, joint) @ joint
        return {k: np.vstack([apply(joint, fixed[k]), apply(m, moving[k])]) for k in fixed}

    return paths


def build(name="thumb"):
    if name != "thumb":
        raise ValueError("This module only builds the thumb")
    joint, axis, d = frames()
    seat = np.linalg.inv(joint) @ d.frame
    place = location(joint)
    from hardware.wear.lips import loaded
    base = digit._solid("base", digit._base(digit.Dims(d.lengths, d.widths), loaded))
    metal = {k: v.moved(location(d.frame)) for k, v in socket_bolts(d).items()}
    # M2x4 set screw at its root diameter, so the cut threads do not count as interference
    metal["clamp_screw"] = rod((0, CLAMP_Y, CORD_Z - 0.1), (0, CLAMP_Y, CORD_Z + 3.9), 0.78).moved(place)
    exit_z = digit.base_interface(d.lengths, d.widths)["flexor_exit"][2]
    return {
        "fixed": fixed_part().moved(place),
        "root": apply(joint, ROOT),
        "axis": axis,
        "pivot": joint[:3, 3].copy(),
        "limits": [Q_MIN, Q_MAX],
        "moving": {"base": base.moved(location(d.frame)), "carrier": carrier_part(seat, d).moved(place)},
        "static_parts": {},
        "metal": metal,
        "static_metal": {"hinge_pin": disc(PIN_D / 2, -PIN_L / 2, PIN_L / 2).moved(place)},
        "entry": {"flex": apply(joint, FLEX_FIXED[0]), "side": apply(joint, SIDE_FIXED[0])},
        "paths": line_paths(joint, seat, exit_z),
    }
