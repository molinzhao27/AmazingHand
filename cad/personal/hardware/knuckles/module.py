"""Spreading knuckles for the four long fingers (CadQuery, mm).

    from hardware.knuckles.module import build      # cad/personal on sys.path
    k = build("index")                              # see README.md for the returned dict

Each knuckle is one printed clevis, fused to the palm at `root`, and one printed finger base that
turns on a 2 mm dowel about the base frame's dorsal axis, PIVOT mm behind the MCP pin.

Working frame: the digit frame of digits/digit.py (MCP pin at the origin, +Y distal, +Z dorsal), but
sideways u = side * x, so +u is OUTWARD for every finger (index and middle to the thumb, ring and
little to the little-finger side) and positive q swings the fingertip to +u. v = y + PIVOT is
measured from the pivot. Layers, dorsal to palmar:

    top plate (fixed)     thrust face, dowel press fit, play screw, window over the elastic's knot
    tongue (base)         dowel running fit, stop faces on its rear edge
    lower plate (fixed)   round thrust disc, dowel press fit in a floored bore
    flexor (open air)     crosses the spread axis here, so the curl line keeps its length
"""

from dataclasses import dataclass
from functools import lru_cache
from math import cos, pi, radians, sin, tan

import cadquery as cq
import numpy as np
from cadquery import Solid, Vector, Wire
from OCP.gp import gp_Trsf

from digits import digit as dg
from mechanism import dimensions
from hardware.anchors import knot_y, extension_limit

NAMES = ("index", "middle", "ring", "little")

GAP = 0.20  # thrust gap, each face of the tongue; the play screw takes it up
DISC_R = 4.6  # lower plate, round about the pivot
DISC_GAP = 0.30  # disc to its socket in the base
NECK = 4.1  # half width of the lower plate behind the disc, clear of the lugs' rear corners
FLEX_AIR = 1.0  # flexor centre line to the lower plate
WALL_V = -5.0  # front wall of the clevis, which is also the stop
BLOCK = 3.6  # depth of the block behind that wall
FUNNEL = 6.8  # taper from the block to the brace land (prints wrist end down)
LAND_RISE = 5.6  # land above the block's palmar face, 3.4 mm clear of the line entries
LAND = (9.0, 7.0)  # width, height of the brace land
STOP_MARGIN = 0.5  # deg past each limit before the stop faces meet
TOP_FRONT = 5.5  # v where the top plate ends
TOP_T = (5.2, 2.8)  # its thickness at the wall and at the front
PIN_FLOOR = 0.6  # under the dowel, with a DRIFT_D hole to push it out again
DRIFT_D = 1.0
PULL_D, CORD_D = 1.3, 1.7  # tunnels: 0.5 braid, elastic cord up to 1.2
POCKET = (3.4, 2.8)  # knot pockets, width and length; knot or crimp up to 3.2 across
KNOT_WALL = 2.6  # what a lug knot bears on
EDGE = 8.0  # that bevel: u + z = R + EDGE
CLAMP_V = -7.1  # M2 grub that pinches the return cord
PLAY_V = -3.1  # M2 grub that presses the tongue onto the lower plate
PILOT, KEY_D = dg.SET_SCREW_PILOT, 2.2  # M2 thread, and the bore the screw and its key pass


@dataclass(frozen=True)
class Spec:
    side: int  # outward is side * X
    limits: tuple  # deg, positive outward
    pivot: float  # distance behind the MCP pin
    arm: float  # pull line and return cord, sideways from the pivot
    pin: int  # dowel length
    edge: bool  # at the side of the hand: bevel the outward dorsal corner to follow the skin


# Ranges reproduce the approved spread pose: fan(spread) - fan(rest) = 12.5 / 3.9 / 2.3 / 11.8 deg.
SPECS = {
    "index": Spec(-1, (0.0, 12.5), 12.4, 7.2, 12, True),
    "middle": Spec(-1, (0.0, 4.0), 13.2, 7.8, 12, False),
    "ring": Spec(1, (0.0, 3.0), 12.8, 7.2, 12, False),
    "little": Spec(1, (0.0, 12.0), 12.1, 6.9, 10, True),
}


# ---------------------------------------------------------------- helpers
def _loc(m):
    t = gp_Trsf()
    t.SetValues(*np.asarray(m[:3, :], float).ravel())
    return cq.Location(t)


def _poly(pts):
    return Wire.makePolygon([Vector(*p) for p in pts], close=True)


def _octagon(hw, z0, z1, y, top, low):
    """Section normal to Y with 45 deg corners, always 8 points in the same order."""
    return _poly([(u, y, z) for u, z in (
        (-hw + low, z0), (hw - low, z0), (hw, z0 + low), (hw, z1 - top),
        (hw - top, z1), (-hw + top, z1), (-hw, z1 - top), (-hw, z0 + low))])


class Geometry:
    """Levels shared by the two printed parts, in the digit frame."""

    def __init__(self, name, digit_spec):
        self.name, self.k = name, SPECS[name]
        self.d = d = dg.Dims(digit_spec.lengths, digit_spec.widths)
        self.P, self.s = self.k.pivot, self.k.side
        self.W, self.R, self.r = d.W[0], d.R[0], d.line_r[0]
        self.half = self.k.arm + 1.7  # half width of the lugs
        self.tongue = max(self.k.arm - 0.2, self.W / 2 - 0.1)
        lo, hi = -self.r + FLEX_AIR, self.R
        self.zl0 = lo  # lower plate, palmar face
        self.zt = hi - 0.5 * (hi - lo - GAP)  # tongue, palmar face
        self.zl1 = self.zt - GAP
        self.z2 = self.R + GAP  # top plate, palmar face
        self.pin0 = self.zl0 + PIN_FLOOR
        self.bottom = -self.r - 2.2  # palmar face of the fixed block
        self.land = self.bottom + LAND_RISE

    def y(self, v):
        return v - self.P

    def box(self, u0, u1, v0, v1, z0, z1):
        x0, x1 = sorted((self.s * u0, self.s * u1))
        return Solid.makeBox(x1 - x0, v1 - v0, z1 - z0, Vector(x0, self.y(v0), z0))

    def plan(self, uv, z0, z1):
        """Prism along Z from a (u, v) outline."""
        w = _poly([(self.s * u, self.y(v), z0) for u, v in uv])
        return Solid.extrudeLinear(w, [], Vector(0, 0, z1 - z0))

    def cyl(self, radius, z0, z1, u=0.0, v=0.0):
        return Solid.makeCylinder(radius, z1 - z0, Vector(self.s * u, self.y(v), z0), Vector(0, 0, 1))

    def bore(self, dia, u, z, v0, v1):
        return Solid.makeCylinder(dia / 2, v1 - v0, Vector(self.s * u, self.y(v0), z), Vector(0, 1, 0))

    def flare(self, u, v, z, radius=1.25):
        return Solid.makeSphere(radius, Vector(self.s * u, self.y(v), z), Vector(1, 0, 0), -90, 90, 360)

    def top(self, v):
        a, b = TOP_T
        return self.z2 + a + (b - a) * (v - WALL_V) / (TOP_FRONT - WALL_V)

    def turn(self, shape, q):
        """Swing a moving part by q (deg, positive outward)."""
        return shape.rotate(Vector(0, -self.P, 0), Vector(0, -self.P, 1), -self.s * q)

    def turn_uv(self, u, v, q):
        a = radians(q)
        return u * cos(a) + v * sin(a), -u * sin(a) + v * cos(a)


# ---------------------------------------------------------------- moving base
def _tongue(g):
    """Plate on the pivot. Its rear edge is the rest stop on the inner half, the spread stop outside."""
    lo, hi = g.k.limits[0] - STOP_MARGIN, g.k.limits[1] + STOP_MARGIN
    face = lambda u, q: (WALL_V + u * sin(radians(q))) / cos(radians(q))
    h, f = g.tongue, 4.9
    taper = max(h - g.W / 2, 0) + 0.2
    outline = [(-h, face(-h, lo)), (-1.7, face(-1.7, lo)), (-1.2, -4.0), (1.2, -4.0),
               (1.7, face(1.7, hi)), (h, face(h, hi)), (h, f), (h - taper, f + taper),
               (-h + taper, f + taper), (-h, f)]
    t = g.plan(outline, g.zt, g.R)
    # Bevel the stop faces to clear the fillets at the plate roots.
    c, bevels = 0.75, []
    for q, u0, u1 in ((lo, -h - 1, -1.2), (hi, 1.2, h + 1)):
        along = Vector(g.s * (u1 - u0), face(u1, q) - face(u0, q), 0)
        back = Vector(g.s * sin(radians(q)), -cos(radians(q)), 0)  # out of the stop face
        for z, down in ((g.R, 1), (g.zt, -1)):
            e = Vector(g.s * u0, g.y(face(u0, q)), z)
            up = Vector(0, 0, down)
            tri = [e + back * 0.5 + up * 0.5, e + back * 0.5 - up * (c + 0.5), e - back * (c + 0.5) + up * 0.5]
            bevels.append(Solid.extrudeLinear(Wire.makePolygon(tri, close=True), [], along))
    return t.cut(*bevels)


def _base(g):
    from hardware.wear.lips import loaded
    d, h = g.d, g.half
    pal = dg.PALMAR_FLAT - g.R
    # Ears as in digits/digit.py, but 45 deg dorsal corners: this part prints dorsal side down.
    top = 0.30 * g.W * (2 - 2**0.5)
    ears = Solid.makeLoft([_octagon(g.W / 2, pal, g.R, y, top, 0.17 * g.W)
                           for y in (g.y(1.0), g.R)], True)
    v0, v1 = -0.6, KNOT_WALL - 0.6 + POCKET[1] + 1.0
    taper = h - g.W / 2 + 0.2
    lugs = g.plan([(-h, v0), (h, v0), (h, v1), (h - taper, v1 + taper), (-h + taper, v1 + taper), (-h, v1)],
                  pal, g.R)
    side_edges = [e for e in lugs.Edges() if abs(e.Center().z - pal) < 1e-6 or abs(e.Center().z - g.R) < 1e-6]
    side_edges = [e for e in side_edges if abs(abs(e.Center().x) - h) < 1e-6]
    dorsal = [e for e in side_edges if e.Center().z > 0]
    lugs = lugs.chamfer(1.0, None, [e for e in side_edges if e.Center().z < 0])
    lugs = lugs.chamfer(2.0, None, [e for e in lugs.Edges() if any(e.Center().sub(o.Center()).Length < 1e-3 for o in dorsal)])
    body = ears.fuse(lugs).clean()
    body = body.cut(g.cyl(DISC_R + DISC_GAP, -30, g.zt))  # socket for the lower plate
    body = body.fuse(_tongue(g)).clean()
    part = dg._parent_side(d, 0, body, extension_deg=extension_limit(g.name, 0))  # ears, slot, flexion and extension stops, pin 0 bore

    slot = dg._guide_y(d, 0)[0]  # y where both finger lines leave
    knot1 = knot_y(g.name, d) + g.P  # elastic's knot pocket, front wall
    zr, pw, pl = -g.r, POCKET[0] / 2, POCKET[1]
    mouth = DISC_R + DISC_GAP
    tools = [
        g.cyl(dg.PIN_RUN_D / 2, -30, 30),
        g.bore(dg.CHANNEL_D, 0, zr, 1.0, g.P),  # flexor
        g.flare(0, mouth, zr), loaded(d, 0, True, slot, zr),
        g.bore(dg.CHANNEL_D, 0, g.r, knot1 - 0.5, g.P),  # elastic that straightens the finger
        g.flare(0, slot + g.P, g.r),
        g.box(-pw, pw, knot1 - pl, knot1, g.r - 1.7, g.R + 1),
    ]
    for u, dia in ((g.k.arm, PULL_D), (-g.k.arm, CORD_D)):
        kv = KNOT_WALL + v0
        tools += [g.bore(dia, u, zr, v0 - 2, kv + 0.5), g.flare(u, v0, zr, dia / 2 + 0.35),
                  g.box(u - pw, u + pw, kv, kv + pl, -g.R - 1, zr + 1.7)]
    return part.cut(*tools)


# ---------------------------------------------------------------- fixed clevis
def _fixed_solid(g):
    h = g.half + 0.2
    rear = WALL_V - BLOCK
    zt = g.top(WALL_V)
    # block and its funnel to the brace land
    block = Solid.extrudeLinear(_octagon(h, g.bottom, zt, g.y(rear), 2.6, 1.2), [], Vector(0, BLOCK, 0))
    funnel = Solid.makeLoft([
        _octagon(LAND[0] / 2, g.land, g.land + LAND[1], g.y(rear - FUNNEL), 1.2, 1.2),
        _octagon(h, g.bottom, zt, g.y(rear), 2.6, 1.2)], True)
    # top plate: wedge in side view, rounded front corners in plan
    w = g.tongue
    side = _poly([(-w, g.y(WALL_V - 0.5), g.z2), (-w, g.y(TOP_FRONT), g.z2),
                  (-w, g.y(TOP_FRONT), g.top(TOP_FRONT)), (-w, g.y(WALL_V - 0.5), g.top(WALL_V - 0.5))])
    top = Solid.extrudeLinear(side, [], Vector(2 * w, 0, 0))
    c = 2.6
    top = top.intersect(g.plan([(-w, -8), (w, -8), (w, TOP_FRONT - c), (w - c, TOP_FRONT),
                                (-w + c, TOP_FRONT), (-w, TOP_FRONT - c)], -30, 30))
    low = g.cyl(DISC_R, g.zl0, g.zl1).fuse(g.box(-NECK, NECK, WALL_V - 0.5, 0, g.zl0, g.zl1))
    guide = g.box(-2.7, 2.7, WALL_V - 0.5, -1.6, g.bottom, g.zl0 + 0.5)
    e = 0.6  # 45 deg fillets where the plates meet the wall
    fillets = []
    for z, sgn, hw in ((g.z2, -1, w), (g.zl1, 1, NECK)):
        tri = _poly([(-hw, g.y(WALL_V - 0.1), z - sgn * 0.1), (-hw, g.y(WALL_V - 0.1), z + sgn * e),
                     (-hw, g.y(WALL_V), z + sgn * e), (-hw, g.y(WALL_V + e), z), (-hw, g.y(WALL_V + e), z - sgn * 0.1)])
        fillets.append(Solid.extrudeLinear(tri, [], Vector(2 * hw, 0, 0)))
    solid = funnel.fuse(block, top, low, guide, *fillets).clean()
    if g.k.edge:
        a, b = g.R + EDGE, 30
        tri = _poly([(g.s * u, -40, z) for u, z in ((a - b, b), (b, b), (b, a - b))])
        solid = solid.cut(Solid.extrudeLinear(tri, [], Vector(0, 60, 0))).clean()
    return solid


def _entry(raw, g, u, z):
    """Where a line's axis meets the funnel on the wrist side."""
    probe = raw.intersect(g.bore(0.02, u, z, -40, WALL_V - 1))
    return probe.BoundingBox().ymin


def _fixed(g, start=5.0):
    from hardware.wear.lips import entry, bent
    raw = _fixed_solid(g)
    zr, a = -g.r, g.k.arm
    ye = {k: _entry(raw, g, u, zr) for k, u in (("flex", 0), ("side", a), ("return", -a))}
    v = {k: y + g.P for k, y in ye.items()}
    def guide(kind, u):
        at = np.array([g.s * u, ye[kind], zr])
        c, axis, toward, bore, r, angle, depth = entry(g, raw, kind, dimensions()[g.name].frame, at)
        arc, lead = bent(c, axis, toward, r, angle, depth, bore, lead=1.0, first=start)
        return arc.fuse(lead)

    exit_v = -1.6
    tools = [
        g.cyl(dg.PIN_PRESS_D / 2, g.pin0, 30),
        g.cyl(DRIFT_D / 2, -30, g.pin0 + 0.5),
        g.box(-1.9, 1.9, 2.4, 9, g.z2 - 1, 30),  # window over the elastic's knot
        g.bore(dg.CHANNEL_D, 0, zr, -40, 0), g.flare(0, exit_v, zr), guide("flex", 0),
        g.bore(PULL_D, a, zr, -40, 0), g.flare(a, WALL_V, zr, 1.0), guide("side", a),
        g.bore(CORD_D, -a, zr, -40, 0),
        g.cyl(PILOT / 2, zr, 30, -a, CLAMP_V), g.cyl(KEY_D / 2, zr + 5.2, 30, -a, CLAMP_V),
        g.cyl(PILOT / 2, g.z2 - 1, 30, 0, PLAY_V),
    ]
    return raw.cut(*tools), {k: (0 if k == "flex" else a if k == "side" else -a, x, zr) for k, x in v.items()}


# ---------------------------------------------------------------- hardware envelopes
def _grub(g, u, v, z0, length):
    """M2 cup-point set screw, plain cylinder at the pilot size so it does not claim thread overlap."""
    s = g.cyl(PILOT / 2, z0, z0 + length, u, v)
    key = (cq.Workplane("XY", origin=(g.s * u, g.y(v), z0 + length - 1.0))
           .polygon(6, 0.9 / cos(pi / 6)).extrude(1.5).val())
    return s.cut(key)


@lru_cache(maxsize=None)
def _local(name):
    g = Geometry(name, dimensions()[name])
    fixed, entry = _fixed(g, 8.0 if name == "index" else 5.0)
    base = dg._solid(name + " base", _base(g))
    fixed = dg._solid(name + " fixed", fixed)
    cord = 1.2
    metal = {
        "pivot_pin": g.cyl(dg.PIN_D / 2, g.pin0, g.pin0 + g.k.pin),
        "return_clamp": _grub(g, -g.k.arm, CLAMP_V, -g.r + cord / 2 - 0.25, 4.0),
        "play_screw": _grub(g, 0, PLAY_V, g.R + 0.02, 5.0),
    }
    return g, fixed, base, metal, entry


def local_paths(g, entry, q):
    """Taut centre lines in (u, v, z): palm entry, fixed exit, base mouth, base exit or knot."""
    v0 = -0.6
    slot = -(((g.R + dg.RADIAL_GAP) ** 2 - g.r**2) ** 0.5) + g.P
    out = {}
    for key, u, exit_v, inside in (("flex", 0.0, -1.6, (DISC_R + DISC_GAP, slot)),
                                   ("side", g.k.arm, WALL_V, (v0, v0 + KNOT_WALL)),
                                   ("return", -g.k.arm, WALL_V, (v0, v0 + KNOT_WALL))):
        start = entry[key] if key != "return" else (u, CLAMP_V, -g.r)
        pts = [start, (u, exit_v, -g.r)]
        pts += [(*g.turn_uv(u, v, q), -g.r) for v in inside]
        out[key] = np.array(pts, float)
    return out


# ---------------------------------------------------------------- public interface
def build(name):
    """One knuckle in world personal-hand millimetres at rest (q = 0). See README.md for the keys."""
    spec = dimensions()[name]
    g, fixed, base, metal, entry = _local(name)
    frame = np.asarray(spec.frame, float)
    place = _loc(frame)

    def world(uvz):
        p = np.atleast_2d(np.asarray(uvz, float))
        xyz = np.column_stack([g.s * p[:, 0], p[:, 1] - g.P, p[:, 2]])
        return xyz @ frame[:3, :3].T + frame[:3, 3]

    def curves(q):
        return {k: world(p) for k, p in local_paths(g, entry, q).items()}

    def paths(q=0.0):
        c = curves(q)
        return {"flex": c["flex"], "side": c["side"]}

    root = (0.0, WALL_V - BLOCK - FUNNEL + 2.0, g.land + LAND[1] / 2)
    return {
        "name": name,
        "fixed": fixed.moved(place),
        "root": tuple(world(root)[0]),
        # Right-handed: +q about this vector is outward, no further sign for ring and little.
        "axis": tuple(-g.s * frame[:3, 2]),
        "pivot": tuple(world((0, 0, 0))[0]),
        "limits": list(g.k.limits),
        "moving": {"base": base.moved(place)},
        "static_parts": {},
        "metal": {},
        "static_metal": {k: s.moved(place) for k, s in metal.items()},
        "entry": {k: tuple(world(entry[k])[0]) for k in ("flex", "side")},
        "paths": paths,
        # Extras the parent may ignore.
        "return_path": lambda q=0.0: curves(q)["return"],
        "frame": frame,
    }
