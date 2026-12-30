"""Parametric tendon-driven finger / thumb core (CadQuery, mm).

    from digit import build_digit, pose_digit, base_interface, base_pocket, tendon_report
    parts = build_digit([44, 25, 22], [18, 16, 15], [14, 27, 9])   # dict[str, cq.Shape]

Frame: MCP pivot at the origin, +Y distal, +X towards the pinky, +Z dorsal. Every solid is returned
in the common STRAIGHT pose; all pivots lie on the Y axis, parallel to X. Flexion is about -X.

How a joint is split (joint radius R = half the finger height there, polar angles about the pivot):
  r < R      outer x layers = fork ears of the proximal-side part, centre layer = tongue of the
             distal-side part. Both are discs, so they never leave their own cylinder.
  r > R      shared by angle: the dorsal faces meet at EXT_STOP_GAP deg past straight (extension
             stop), the palmar bevels meet STOP_GAP deg past flex_max (flexion stop).
So the parts of one joint clear each other at every angle in 0..flex_max; check_digit.py re-checks
this, and all non-adjacent parts, on the solids.
"""

from math import acos, atan2, cos, hypot, pi, radians, sin, sqrt, tan

import cadquery as cq
from cadquery import Edge, Solid, Vector, Wire

SKIN = 1.2  # outer skin allowance per side, and at the fingertip
PIN_D = 2.0  # steel dowel pin
PIN_PRESS_D = 2.0  # fork ears: line to line in CAD, a press fit once printed (see README)
PIN_RUN_D = 2.2  # tongue bore: turns on the smooth pin
PIN_STOCK = (8, 10, 12, 14, 16, 18, 20)  # ISO 2338 / 8734 lengths
DISC_INSET = 0.05  # discs stay just inside the envelope; exact tangency breaks the booleans
PALMAR_FLAT = 0.3  # palmar face shaved this much, so discs get a ~4 mm wide first layer
SIDE_GAP = 0.3  # tongue to ear, each side
RADIAL_GAP = 0.35  # disc to socket
ASPECT, H_MIN = 0.86, 10.0  # height = ASPECT * core width, not below H_MIN
TONGUE = 0.45  # tongue width / core width
LINE_INSET = 2.0  # line centres sit this far inside the dorsal / palmar surface at the pivots
CHANNEL_D = 1.7  # flexor and elastic tunnels
STOPPER_Y, POCKET_L, POCKET_W = 3.5, 4.2, 3.4  # flexor stopper pocket in the distal part
GROOVE_W = 2.0  # line groove around the tongue
DORSAL_SPLIT = 40.0  # deg from +Z towards +Y
EXT_STOP_GAP = 1.0  # deg of hyperextension before the dorsal faces touch
STOP_GAP = 1.0  # deg past flex_max before the palmar bevels touch
SET_SCREW_PILOT = 1.6  # M2 set screw, only pinches the elastic. Must differ from CHANNEL_D (degenerate mesh)
FLEX_MAX = {3: (90.0, 100.0, 75.0), 2: (75.0, 85.0)}

TAB_Y = (-16.0, -8.0)  # rectangular tab; fork ears from here to the MCP pivot
BOLT_Y, BOLT_D, BOLT_EDGE = -12.0, 2.2, 2.7  # M2 clearance, distance from the tab side
TAB_CHAMFER = 1.0


# ---------------------------------------------------------------- dimensions
class Dims:
    """Everything derived from the inputs. Index j is both joint j and the segment distal of it."""

    def __init__(self, lengths, widths, flex_max=None):
        n = len(lengths)
        if n not in (2, 3) or len(widths) != n:
            raise ValueError("need 2 or 3 lengths and as many widths")
        if any(b > a for a, b in zip(widths, widths[1:])):
            raise ValueError("widths must not grow towards the tip")
        self.n = n
        self.flex_max = tuple(flex_max or FLEX_MAX[n])
        self.piv = [0.0]
        for length in lengths[:-1]:
            self.piv.append(self.piv[-1] + length)
        self.tip = sum(lengths) - SKIN
        self.W = [w - 2 * SKIN for w in widths]
        if min(self.W) < 9.9:
            raise ValueError("core narrower than 9.9 mm: outer width must be at least 12.3 mm")
        self.R = [max(H_MIN, ASPECT * w) / 2 for w in self.W]
        self.t = [TONGUE * w for w in self.W]
        self.line_r = [r - LINE_INSET for r in self.R]
        self.beta = [f / 2 for f in self.flex_max]
        self.pin_len = [max(p for p in PIN_STOCK if p <= w) for w in self.W]
        for j in range(n):  # room between the palmar bevels, or for the flexor pocket and tip wall
            bevel = lambda i: self.R[i] * tan(radians(self.beta[i] + STOP_GAP))
            if j + 1 < n:
                spare = self.piv[j + 1] - self.piv[j] - bevel(j) - bevel(j + 1) - 3.0
            else:
                pocket_end = self.line_r[j] * tan(radians(self.beta[j] + STOP_GAP)) + STOPPER_Y + POCKET_L
                spare = self.tip - self.piv[j] - max(pocket_end, bevel(j)) - 3.0
            if spare < 0:
                raise ValueError(f"segment {j} is {-spare:.1f} mm too short for its width and range")


def names(n):
    return ("proximal", "middle", "distal") if n == 3 else ("proximal", "distal")


# ---------------------------------------------------------------- solid helpers
def _cyl_x(y, r, x0, x1, z=0.0):
    return Solid.makeCylinder(r, x1 - x0, Vector(x0, y, z), Vector(1, 0, 0))


def _rod(p, q, d):
    v = Vector(*q) - Vector(*p)
    return Solid.makeCylinder(d / 2, v.Length, Vector(*p), v)


def _box(x0, x1, y0, y1, z0, z1):
    return Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, Vector(x0, y0, z0))


def _prism_x(yz, half=30.0):
    w = Wire.makePolygon([Vector(-half, y, z) for y, z in yz], close=True)
    return Solid.extrudeLinear(w, [], Vector(2 * half, 0, 0))


def _sector(y, a0, a1):
    """Prism over polar angles a0..a1 about the pivot (deg, 0 = +Y, 90 = +Z)."""
    k = max(2, int((a1 - a0) // 20) + 2)
    angs = [radians(a0 + (a1 - a0) * i / (k - 1)) for i in range(k)]
    return _prism_x([(y, 0.0)] + [(y + 200 * cos(a), 200 * sin(a)) for a in angs])


def _section(y, w, h):
    """Core cross-section: rounded dorsal edges, 45 deg palmar edges (they print without support)."""
    a, b, rc, c = w / 2, h / 2, 0.30 * w, 0.17 * w
    p = b - PALMAR_FLAT
    k = rc * (1 - sqrt(0.5))
    v = lambda x, z: Vector(x, y, z)
    return Wire.assembleEdges([
        Edge.makeLine(v(-a + c, -p), v(a - c, -p)),
        Edge.makeLine(v(a - c, -p), v(a, -p + c)),
        Edge.makeLine(v(a, -p + c), v(a, b - rc)),
        Edge.makeThreePointArc(v(a, b - rc), v(a - k, b - k), v(a - rc, b)),
        Edge.makeLine(v(a - rc, b), v(-a + rc, b)),
        Edge.makeThreePointArc(v(-a + rc, b), v(-a + k, b - k), v(-a, b - rc)),
        Edge.makeLine(v(-a, b - rc), v(-a, -p + c)),
        Edge.makeLine(v(-a, -p + c), v(-a + c, -p)),
    ])


def _envelope(y0, w0, h0, y1, w1, h1, back, front):
    """Straight taper through (y0, w0, h0) and (y1, w1, h1), extrapolated to back..front."""
    at = lambda y, a, b: a + (b - a) * (y - y0) / (y1 - y0)
    return Solid.makeLoft(
        [_section(y, at(y, w0, w1), at(y, h0, h1)) for y in (back, front)], True)


def _fuse(*s):
    return s[0].fuse(*s[1:]).clean()


# ---------------------------------------------------------------- joint halves
# Each half is the envelope minus the other half's region, so nothing is fused or trimmed near-tangent.
def _child_side(d, j, env):
    """Distal-side part at joint j: tongue, socket for the ears, stop faces, line groove."""
    y, R, t = d.piv[j], d.R[j], d.t[j]
    a0, a1 = -90 + d.beta[j] + STOP_GAP, 90 - DORSAL_SPLIT - EXT_STOP_GAP
    part = env.cut(_sector(y, a1, a0 + 360).cut(_cyl_x(y, R - DISC_INSET, -30, 30)))
    for s in (-1, 1):
        part = part.cut(_cyl_x(y, R + RADIAL_GAP, *sorted((s * t / 2, s * 25))))
    floor = d.line_r[j] - CHANNEL_D / 2
    ring = _cyl_x(y, R + 1, -GROOVE_W / 2, GROOVE_W / 2).cut(_cyl_x(y, floor, -GROOVE_W, GROOVE_W))
    return part.cut(ring.cut(_sector(y, a0, a1))).cut(_cyl_x(y, PIN_RUN_D / 2, -30, 30))


def _parent_side(d, j, env, *, extension_deg=-EXT_STOP_GAP):
    """Proximal-side part at joint j: fork ears with chamfered rims, slot, stop faces."""
    y, R, half = d.piv[j], d.R[j], d.t[j] / 2 + SIDE_GAP
    # The distal face always ends at (90 - DORSAL_SPLIT - EXT_STOP_GAP).
    # An inclined MCP seat can advance only the opposing face in the base.
    a0 = 270 - d.beta[j] - 360
    a1 = 90 - DORSAL_SPLIT - EXT_STOP_GAP - extension_deg
    c, w, re = 0.8, d.W[j] / 2, R - DISC_INSET
    keep = _cyl_x(y, re, c - w, w - c)
    for s in (-1, 1):  # cone runs past the side face so the rim ends in a clean edge
        keep = keep.fuse(Solid.makeCone(re, re - 2 * c, 2 * c, Vector(s * (w - c), y, 0), Vector(s, 0, 0)))
    return env.cut(_sector(y, a0, a1).cut(keep)).cut(
        _cyl_x(y, R + RADIAL_GAP, -half, half)).cut(_cyl_x(y, PIN_PRESS_D / 2, -30, 30))


def _guide_y(d, j):
    """Where the flexor leaves the proximal part and enters the distal part, relative to pivot j."""
    r = d.line_r[j]
    out = max(sqrt((d.R[j] + RADIAL_GAP) ** 2 - r * r), 0.0)
    return -out, r * tan(radians(d.beta[j] + STOP_GAP))


def _channels(d, j, y_end, r_end):
    """Flexor and elastic tunnels of segment j with rounded mouths at both ends."""
    y0, r0 = d.piv[j], d.line_r[j]
    cuts = []
    for s in (-1, 1):
        cuts.append(_rod((0, y0, s * r0), (0, y_end, s * r_end), CHANNEL_D))
    return cuts


def _flare(y, z):
    # poles on X, off the tunnel: a seam or pole crossing the tunnel leaves the STL mesh open
    return Solid.makeSphere(1.25, Vector(0, y, z), Vector(1, 0, 0), -90, 90, 360)


# ---------------------------------------------------------------- parts
def _base(d, mouth=None):
    W, R = d.W[0], d.R[0]
    env = Solid.makeLoft([_section(y, W, 2 * R) for y in (TAB_Y[1] - 0.5, R)], True)
    part = _parent_side(d, 0, env)
    tab = cq.Workplane(obj=_box(-W / 2, W / 2, *TAB_Y, PALMAR_FLAT - R, R)).edges("|Y").chamfer(TAB_CHAMFER)
    tab = tab.val().cut(_cyl_x(0, R + RADIAL_GAP, -d.t[0] / 2 - SIDE_GAP, d.t[0] / 2 + SIDE_GAP),
                        _sector(0, 270 - d.beta[0], 360))
    part = _fuse(part, tab)
    r = d.line_r[0]
    bx = W / 2 - BOLT_EDGE
    gy = _guide_y(d, 0)[0]
    return part.cut(
        _rod((0, TAB_Y[0] - 1, -r), (0, 0, -r), CHANNEL_D),
        _rod((0, TAB_Y[0] - 1, r), (0, 0, r), CHANNEL_D),
        mouth(d, 0, True, gy, -r) if mouth else _flare(gy, -r), _flare(gy, r), _flare(TAB_Y[0], -r),
        _box(-1.7, 1.7, TAB_Y[0] - 1, TAB_Y[0] + 3, r - 1.7, R + 1),  # seat for the elastic's knot
        *[_rod((s * bx, BOLT_Y, -R - 1), (s * bx, BOLT_Y, R + 1), BOLT_D) for s in (-1, 1)])


def _segment(d, j, screw_side, mouth=None):
    """Proximal or middle phalanx: tongue at joint j, fork at joint j + 1."""
    y0, y1 = d.piv[j], d.piv[j + 1]
    env = _envelope(y0, d.W[j], 2 * d.R[j], y1, d.W[j + 1], 2 * d.R[j + 1],
                    y0 - d.R[j] - 0.5, y1 + d.R[j + 1] + 0.5)
    part = _parent_side(d, j + 1, _child_side(d, j, env))
    (_, q), (p, _) = _guide_y(d, j), _guide_y(d, j + 1)
    r0, r1 = d.line_r[j], d.line_r[j + 1]
    r_at = lambda y: r0 + (r1 - r0) * (y - y0) / (y1 - y0)
    return part.cut(
        *_channels(d, j, y1, r1),
        *[_flare(y, r_at(y)) for y in (y0 + q, y1 + p)],
        *[mouth(d, j + fork, fork, y, -r_at(y)) if mouth else _flare(y, -r_at(y))
          for fork, y in ((False, y0 + q), (True, y1 + p))],
        _screw(*_clamp(d, j), screw_side))


def _clamp(d, j):
    """(y, z) of segment j's elastic clamp screw, straight frame."""
    y0, r0 = d.piv[j], d.line_r[j]
    ys = y0 + d.R[j] * tan(radians(DORSAL_SPLIT))
    if j == d.n - 1:
        return ys + 4.2, r0
    y1 = d.piv[j + 1]
    ys = (ys + y1) / 2
    return ys, r0 + (d.line_r[j + 1] - r0) * (ys - y0) / (y1 - y0)


def _screw(y, z, side):
    return _rod((0, y, z), (side * 20, y, z), SET_SCREW_PILOT)


def _distal(d, screw_side, mouth=None):
    j = d.n - 1
    y0, W, R = d.piv[j], d.W[j], d.R[j]
    k = 0.88  # width and height where the fingertip dome starts, relative to the joint
    ay = min(0.62 * W, 0.5 * (d.tip - y0))
    env = _envelope(y0, W, 2 * R, d.tip - ay, k * W, 2 * k * R, y0 - R - 0.5, d.tip - ay)
    rings = []
    for u in (0, 0.2, 0.4, 0.58, 0.73, 0.85, 0.94, 1.0):
        q = 0.990 * u
        f = k * sqrt(1 - q**1.92)  # taper under the pad without puncturing the skin
        rings.append(_section(d.tip - ay + u * ay, f * W, 2 * f * R).moved(
            cq.Location(Vector(0, 0, 0.36 * R * (k - f)))))
    env = env.fuse(Solid.makeLoft(rings, True)).clean()
    part = _child_side(d, j, env)
    r = d.line_r[j]
    q = y0 + _guide_y(d, j)[1]
    pocket = q + STOPPER_Y  # flexor stopper sits in this palmar pocket and bears on its proximal wall
    ye, _ = _clamp(d, j)  # elastic: blind tunnel, pinched here
    return part.cut(
        _rod((0, y0, -r), (0, pocket + 1, -r), CHANNEL_D), mouth(d, j, False, q, -r) if mouth else _flare(q, -r),
        _box(-POCKET_W / 2, POCKET_W / 2, pocket, pocket + POCKET_L, -R - 1, -r + 1.7),
        _rod((0, y0, r), (0, ye + 2, r), CHANNEL_D), _flare(y0 + r * tan(radians(DORSAL_SPLIT + 1)), r),
        _screw(ye, r, screw_side))


def _solid(name, shape):
    s = shape.clean().Solids()
    if len(s) != 1 or not s[0].isValid():
        raise RuntimeError(f"{name}: expected one valid solid, got {len(s)}")
    return s[0]


def step_link(shape):
    """Break the spherical tendon-mouth trims at their local centre plane.

    A periodic face with multiple inner loops can reopen with an inverted
    boundary after a STEP exchange. Keeping the centre meridian as an edge
    avoids that ambiguity. This is still one solid with the original bores.
    Don't call clean() here, as it would merge the periodic faces again.
    """
    local = shape.located(cq.Location())
    plane = cq.Face.makePlane(300, 300, (0, 45, 0), (1, 0, 0))
    a, b = local.split(plane).Solids()
    solids = a.fuse(b).Solids()
    if len(solids) != 1 or not solids[0].isValid():
        raise ValueError("Failed to split a link's STEP trims")
    return solids[0].moved(shape.location())


def build_digit(lengths, widths, rest, *, flex_max=None, screw_side=1, mouth=None):
    """Parts in the common straight frame. Keys: base, proximal, (middle,) distal, pin0, pin1(, pin2).

    rest: local flexion (deg) per joint. It does not change the solids: the rest curve comes from
    line tension, so rest is only checked against the joint range here and used by pose_digit().
    screw_side: +1 / -1, the X side the elastic's set screws are reached from.
    """
    d = Dims(lengths, widths, flex_max)
    if len(rest) != d.n or any(not 0 <= a <= m for a, m in zip(rest, d.flex_max)):
        raise ValueError(f"rest must be {d.n} angles within 0..{d.flex_max}")
    parts = {"base": _base(d, mouth)}
    for j, name in enumerate(names(d.n)):
        parts[name] = _segment(d, j, screw_side, mouth) if j < d.n - 1 else _distal(d, screw_side, mouth)
    parts = {k: _solid(k, v) for k, v in parts.items()}
    for j in range(d.n):
        h = d.pin_len[j] / 2
        parts[f"pin{j}"] = _cyl_x(d.piv[j], PIN_D / 2, -h, h)
    return parts


# ---------------------------------------------------------------- pose, palm interface
def pose_digit(parts, lengths, angles):
    """Flex a straight digit. pinJ rides with the fork (proximal-side part) of joint J."""
    order = names(len(lengths))
    piv = [sum(lengths[:j]) for j in range(len(lengths))]

    def place(s, upto):  # apply the most distal rotation first
        for j in reversed(range(upto)):
            s = s.rotate(Vector(0, piv[j], 0), Vector(1, piv[j], 0), -angles[j])
        return s

    out = {}
    for k, s in parts.items():
        if k.startswith("pin"):
            out[k] = place(s, int(k[3:]))
        else:
            out[k] = place(s, 0 if k == "base" else order.index(k) + 1)
    return out


def base_interface(lengths, widths, flex_max=None):
    """Numbers the palm needs, in the digit frame."""
    d = Dims(lengths, widths, flex_max)
    W, R, r = d.W[0], d.R[0], d.line_r[0]
    return {
        "tab_box_x": (-W / 2, W / 2), "tab_box_y": TAB_Y, "tab_box_z": (PALMAR_FLAT - R, R),
        "bolt_xy": [(-(W / 2 - BOLT_EDGE), BOLT_Y), (W / 2 - BOLT_EDGE, BOLT_Y)], "bolt_d": BOLT_D,
        "flexor_exit": (0.0, TAB_Y[0], -r), "elastic_exit": (0.0, TAB_Y[0], r),
        "knuckle_radius": R, "palmar_clear_from_y": -R * tan(radians(d.beta[0])),
        "pin_axis_access_d": PIN_D + 1.0,
        "clamp_screws_yz": {k: _clamp(d, j) for j, k in enumerate(names(d.n))},
    }


def base_pocket(lengths, widths, clearance=0.2, bolt_len=40.0):
    """Tool to subtract from the palm: pocket for the tab, both M2 holes, both line exits."""
    i = base_interface(lengths, widths)
    (x0, x1), (y0, y1), (z0, z1), c = i["tab_box_x"], i["tab_box_y"], i["tab_box_z"], clearance
    tool = _box(x0 - c, x1 + c, y0 - c, y1 + 0.5, z0 - c, z1 + c)
    rods = [_rod((x, y, -bolt_len / 2), (x, y, bolt_len / 2), BOLT_D) for x, y in i["bolt_xy"]]
    rods += [_rod((0, y0 - 15, p[2]), (0, y0 + 1, p[2]), 2.5)
             for p in (i["flexor_exit"], i["elastic_exit"])]
    return _solid("pocket", _fuse(tool, *rods))


def skin_zone(lengths, widths, part, flex_max=None):
    """Region a rigid cover on `part` (or, for "base", the palm shell) may fill around the joints.

    Intersect each cover with it: neighbouring covers and cores then clear each other over the
    joint range, because they are split by the same discs and stop planes as the core.
    """
    d = Dims(lengths, widths, flex_max)
    i = ("base", *names(d.n)).index(part)  # part i holds the tongue of joint i-1 and the fork of i
    zone = _box(-24, 24, -60 if i == 0 else d.piv[i - 1] - 24, 24 + (d.piv[i] if i < d.n else d.tip), -24, 24)
    if i > 0:
        y, b = d.piv[i - 1], d.beta[i - 1]
        zone = zone.cut(_sector(y, 90 - DORSAL_SPLIT - EXT_STOP_GAP, 270 + b + STOP_GAP))
        zone = zone.cut(_cyl_x(y, d.R[i - 1] + RADIAL_GAP, -30, 30))
    if i < d.n:
        y, b = d.piv[i], d.beta[i]
        zone = zone.cut(_sector(y, -90 - b, 90 - DORSAL_SPLIT).cut(_cyl_x(y, d.R[i] - DISC_INSET, -30, 30)))
        slot = d.t[i] / 2 + SIDE_GAP  # the tongue sweeps through here
        zone = zone.cut(_cyl_x(y, d.R[i] + RADIAL_GAP, -slot, slot))
    return _solid("zone", zone)


# ---------------------------------------------------------------- line kinematics (frictionless)
def _span(p, q, r_wrap):
    """Taut length from p to q outside a circle about the pivot, and the line's moment arm."""
    chord = hypot(q[0] - p[0], q[1] - p[1])
    arm = abs(p[0] * q[1] - p[1] * q[0]) / chord if chord > 1e-9 else hypot(*p)
    a, b = hypot(*p), hypot(*q)
    ang = (atan2(p[1], p[0]) - atan2(q[1], q[0])) % (2 * pi)  # p to q over the dorsal side
    if r_wrap <= 0:
        return chord, arm
    wrap = ang - acos(min(1, r_wrap / a)) - acos(min(1, r_wrap / b))
    if wrap <= 0:
        return chord, arm
    return sqrt(a * a - r_wrap**2) + sqrt(b * b - r_wrap**2) + r_wrap * wrap, r_wrap


def _turn(p, deg):
    c, s = cos(radians(deg)), sin(radians(deg))
    return p[0] * c + p[1] * s, -p[0] * s + p[1] * c


def flexor_guides(d, j, theta):
    """(y, z) of the flexor's two guide points about pivot j, in the proximal-side part's frame."""
    p, q = _guide_y(d, j)
    return (p, -d.line_r[j]), _turn((q, -d.line_r[j]), theta)


def flexor_at(d, j, theta):
    return _span(*flexor_guides(d, j, theta), 0.0)


def elastic_at(d, j, theta, cord_d=1.0):
    r = d.line_r[j]
    p = _guide_y(d, j)[0]
    q = _turn((r * tan(radians(DORSAL_SPLIT + 1)), r), theta)
    return _span((p, r), q, r - CHANNEL_D / 2 + cord_d / 2)


def tendon_report(lengths, widths, rest, flexor_n=2.0, flex_max=None):
    """Per joint: what the elastic must do to hold `rest` against flexor_n newtons on the flexor.

    elastic_n_at_rest is the elastic tension that balances the joint at its rest angle;
    k_min_n_per_mm is the elastic stiffness below which that balance is unstable (the flexor's
    moment arm grows as the joint bends). No friction, gravity or skin stiffness.
    """
    d = Dims(lengths, widths, flex_max)
    rows = []
    for j in range(d.n):
        th, h = rest[j], 0.5
        (l0, _), (l1, af), (lm, _) = (flexor_at(d, j, x) for x in (0, th, d.flex_max[j]))
        (e0, _), (e1, ae), (em, _) = (elastic_at(d, j, x) for x in (0, th, d.flex_max[j]))
        need = flexor_n * af / ae
        slope = lambda t: flexor_n * flexor_at(d, j, t)[1] / elastic_at(d, j, t)[1]
        dn = (slope(th + h) - slope(th - h)) / (elastic_at(d, j, th + h)[0] - elastic_at(d, j, th - h)[0])
        rows.append({
            "joint": j, "rest_deg": th, "flex_max_deg": d.flex_max[j],
            "flexor_arm_mm": round(af, 2), "elastic_arm_mm": round(ae, 2),
            "flexor_travel_rest_mm": round(l0 - l1, 2), "flexor_travel_full_mm": round(l0 - lm, 2),
            "elastic_stretch_rest_mm": round(e1 - e0, 2), "elastic_stretch_full_mm": round(em - e0, 2),
            "elastic_n_at_rest": round(need, 2), "k_min_n_per_mm": round(max(dn, 0), 3),
        })
    return rows
