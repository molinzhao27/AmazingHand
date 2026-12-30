"""Load seat for the thumb swing at 36 deg. Millimetres, joint frame J of hardware.thumb.module.

J: origin on the hinge pin, +X inboard along the pin, +Y along the metacarpal, +Z dorsal.
Polar angles are about the pin, 0 = +Y and -90 = palmar. Outward swing lowers the angle.

A bottle in the grip pushes the thumb further out and also twists it about its own bone. The
carrier has a blunt ridge that settles into a shallow V under the fixed fork. The outboard flank
faces the push squarely, so it takes both without sideways play. The V is backed by a buttress to
the side of the heel. Both flanks contain the radial direction, so the whole seat closes at once.

    carrier()        replacement for thumb_carrier
    support()        add to palm_10
    trough(), rim()  then remove from palm_10
"""

import json
from math import cos, radians, sin, tan

import cadquery as cq
import numpy as np
from cadquery import Vector
from scipy.spatial import ConvexHull

from digits import digit
from hardware.bridge import PLATE
from hardware.frames import ASM, PORTS
from hardware.thumb import module as M
from rig import apply

SEAT_GAP = 0.25  # deg past 36 before the faces meet, 0.04 mm at the middle of the seat
FIXED_FACE = M.PALMAR
MOVING_FACE = M.PALMAR + M.Q_MAX + SEAT_GAP

# Outline of both faces: x along the pin, radius from the pin. The outer edge follows the skin
# about 2 mm below it. The outboard end reaches past the fork, where most of the load lands.
INNER = 6.7
FACE = ((-7.7, INNER), (-7.7, 7.4), (-7.0, 8.2), (-5.8, 9.5), (-2.2, 12.0), (0.2, 13.0), (4.9, 13.2), (4.9, INNER))

# The V: apex position along the pin and depth behind the radial plane, flank angle
APEX_X, APEX, FLANK = -0.8, -1.6, 27.0
LINE_ROOM = 1.6  # radius kept open around the tendon runs
ROOT_CONE = 1.3  # chamfer at the root of the tongue, and the matching cut on both ear rims
RIM_START = 9.0  # deg from the seat plane where the ear cut begins, clear of the ear root
RELIEF = (0.3, 105.0, 290.0, 2.6)  # inboard side of the tongue: depth, polar angles, boss kept around the pin
EAR_FLAT = M.R_EAR - M.SIDE_GAP - ROOT_CONE  # radius of the flat left on the ears

# Buttress on the thumb side of the heel, hand frame. Stays 1 mm clear of the line ports.
HEEL = ((-26.4, -10.0), (-27.3, -7.5), (-27.5, 1.0))  # x, z just inside the heel's side
HEEL_HIGH = ((-26.9, -2.0), (-26.9, 5.0))
HEEL_Y = (1.5, 10.8)


def rise(x):
    """How far the V stands ahead of the radial plane at x, toward the carrier."""
    return APEX + abs(x - APEX_X) * tan(radians(FLANK))


def on_face(x, r, off=0.0, angle=FIXED_FACE):
    """Point at radius r in the radial plane, moved `off` mm toward the carrier."""
    a = radians(angle)
    return np.array([x, r * cos(a) - off * sin(a), r * sin(a) + off * cos(a)])


def hull(points):
    """Convex solid. Like M.hull, but only merges facets that are flat to 1e-6 mm."""
    p = np.unique(np.asarray(points, float).round(9), axis=0)
    p = p[ConvexHull(p).vertices]
    faces = []
    for ids, eq in {tuple(np.flatnonzero(abs(p @ e[:3] + e[3]) < 1e-6)): e for e in ConvexHull(p).equations}.items():
        v = p[list(ids)]
        c = v.mean(0)
        u = v[0] - c
        w = np.cross(eq[:3], u)
        ring = [Vector(*v[i]) for i in np.argsort(np.arctan2((v - c) @ w / np.linalg.norm(w), (v - c) @ u / np.linalg.norm(u)))]
        faces.append(cq.Face.makeFromWires(cq.Wire.makePolygon(ring, close=True)))
    return M.single("hull", cq.Solid.makeSolid(cq.Shell.makeShell(faces)))


def ahead(angle, r=(0.0, 25.0), x=(-15.0, 15.0), top=12.0):
    """Everything on the carrier side of the V."""
    line = [(x[0], rise(x[0])), (APEX_X, APEX), (x[1], rise(x[1])), (x[1], top), (x[0], top)]
    return hull([on_face(u, rr, off, angle) for u, off in line for rr in r])


def line_room(radius=LINE_ROOM):
    """All five tendon runs of the thumb side near the fork, and the rounded thumb ports."""
    back = np.linalg.inv(M.frames()[0])
    place = M.location(back)
    guides = {n: json.loads((ASM / "guide_paths.json").read_text())[n] for n in ("index", "middle", "thumb")}
    out = []
    for key, (x, z) in PORTS.items():
        if x > 0:
            continue
        n, kind = key.split("_")
        port, mouth = np.array([x, PLATE, z]), np.array(guides[n]["entry"][kind])
        d = (mouth - port) / np.linalg.norm(mouth - port)
        end = mouth + 0.3 * d if n == "thumb" else port + 30 * d
        out += [M.rod(port - 0.5 * d, end, radius).moved(place), M.rod((x, -1, z), (x, PLATE + 1, z), 1.3).moved(place)]
        if n == "thumb":  # generous room for the rounded lip of the port
            out.append(M.rod(port - 5.0 * d, port + 5.0 * d, 3.0).moved(place))
    return out


def cone(side, grow=0.0):
    """Ring that fills the corner between the tongue's side (at +-2.4) and the shoulder."""
    x0, r1 = M.TONGUE - 0.3, M.R_EAR + M.RADIAL_GAP + 0.3
    c = ROOT_CONE + 0.6 + grow
    ring = cq.Wire.makePolygon([Vector(side * x0, r1, 0), Vector(side * (x0 + c), r1, 0), Vector(side * x0, r1 - c, 0)], close=True)
    return cq.Solid.revolve(ring, [], 360, Vector(0, 0, 0), Vector(1, 0, 0))


def fork_voids():
    """Openings of the present fork that the added material must not fill."""
    s = M.TONGUE + M.SIDE_GAP
    tools = [M.disc(M.R_TONGUE + M.RADIAL_GAP, -s, s), M.disc(M.PIN_PRESS / 2, -20, 20),
             # Dowel, 12 mm clamp jaw and the turning shoulder outside the ears
             M.disc(M.R_EAR + M.RADIAL_GAP, -30, -M.HALF)]
    for a, b in (M.FLEX_FIXED, M.SIDE_FIXED):
        d = np.subtract(b, a) / np.linalg.norm(np.subtract(b, a))
        tools.append(M.rod(np.array(a) - 2 * d, np.array(b) + 2 * d, M.BORE / 2))
        # A cylinder over each rounded mouth. Trimmed spheres do not survive a STEP file
        tools += [M.rod(np.array(e) - M.FLARE * d, np.array(e) + M.FLARE * d, M.FLARE) for e in (a, b)]
    return tools


# ---------------------------------------------------------------- solids in J
def support_j():
    joint = M.frames()[0]
    face = [on_face(x, r, off) for x, r in FACE for off in (0.0, max(0.0, rise(x)) + 0.5)]
    # Under the fork: same outline carried straight back to its rear wall
    rear = [(x, M.REAR - 0.2, z) for x, z in
            ((-7.7, -4.5), (-7.7, -7.4), (-7.0, -8.4), (-5.8, -9.8), (-2.2, -12.3), (0.2, -13.4), (4.9, -13.6), (4.9, -7.0))]
    block = hull(face + rear)
    neck = [(x, y, z) for y in (M.REAR + 0.8, M.REAR - 1.0) for x, z in
            ((-7.7, -7.4), (-7.0, -8.4), (-5.8, -9.8), (-2.2, -12.3), (0.2, -13.4), (4.9, -13.6),
             (4.9, 1.5), (-7.0, 1.5), (-7.7, 0.8))]
    back = np.linalg.inv(joint)
    heel = [apply(back, (x, y, z)) for x, z in HEEL for y in HEEL_Y]
    # Two dorsal gussets carry the pull. The channel between them is for threading the elastic.
    outer = [(x, y, z) for y in (M.REAR + 0.8, M.REAR - 1.0) for x, z in ((-7.4, -2.0), (-7.4, 5.6), (-6.4, 6.6), (-3.1, 6.6), (-3.1, -2.0))]
    high = [apply(back, (x, y, z)) for x, z in HEEL_HIGH for y in HEEL_Y]
    inner = [(x, y, z) for x in (3.1, 4.6) for y, z in ((M.REAR + 0.8, -2.0), (M.REAR + 0.8, 6.6), (-14.0, -4.0), (-14.0, 4.5))]
    # Thicker back wall for the inboard ear, which the tongue pushes sideways. Above the flexor eyelet
    wall = [(x, y, z) for x, y0, y1, z0, z1 in ((3.1, -8.8, 1.0, 3.5, 7.4), (6.2, -8.8, 1.0, 3.5, 7.4), (7.2, -7.8, 0.0, 3.9, 6.4))
            for y in (y0, y1) for z in (z0, z1)]
    body = block.fuse(hull(neck + heel), hull(outer + high), hull(inner), hull(wall))
    # Straight way in for both elastic ends, open to the back of the hand
    thread = M.box((-M.CORD_X - 1.2, M.CORD_X + 1.2), (-30, M.REAR + 1.0), (M.CORD_Z - 1.2, 20))
    body = body.cut(ahead(FIXED_FACE), thread, M.disc(3.2, 5, 9), *fork_voids(), *line_room())
    return M.single("seat support", body)


def trough_j():
    """Clears the V out of the fork's old stop. Stays outside the 6.2 mm ears."""
    return M.single("trough", ahead(FIXED_FACE, (M.R_EAR + 0.05, 18.0), (-9.0, 6.4), 4.0))


def rim_j(side):
    """Chamfer on one ear, front part only, so the tongue can have a stronger root."""
    gap = M.SIDE_GAP + M.RADIAL_GAP
    return M.single("rim", cone(side, gap).intersect(M.sector(M.PALMAR + RIM_START, M.DORSAL + 2)))


def carrier_j():
    joint, _, d = M.frames()
    seat = np.linalg.inv(joint) @ d.frame
    base = M.carrier_part(seat, d)
    face = [on_face(x, r, off, MOVING_FACE) for x, r in FACE for off in (APEX - 0.2, 3.0)]
    back = [(x, y, z) for x, y, z in
            ((-5.3, 13.0, -7.8), (-4.4, 13.0, -9.0), (4.4, 13.0, -9.0), (5.3, 13.0, -7.8), (5.3, 13.0, -3.0), (-5.3, 13.0, -1.0))]
    pad = hull(face + back)
    root = [cone(e).intersect(M.sector(MOVING_FACE + 14, M.DORSAL - M.REST_GAP)) for e in (1, -1)]
    # Fixed side of the V as the carrier sees it at 36 deg, off both the old shoulder and the pad
    fixed = hull([on_face(x, r, off, MOVING_FACE) for x in (-14.0, 14.0) for r in (0.0, 25.0) for off in (-9.0, 6.0)]).cut(ahead(MOVING_FACE))
    fixed = fixed.cut(M.disc(M.R_EAR + 0.2, -20, 20))
    pad = pad.cut(fixed, M.disc(M.R_EAR + M.RADIAL_GAP, -20, 20))
    s, (w, l) = np.array(M.SIDE_ANCHOR), M.POCKET
    aim = np.array([M.SIDE_FIXED[1][0] - s[0], -8.5, 0.0])
    aim /= np.linalg.norm(aim)
    pad = pad.cut(
        M.rod(s - aim * 0.5, s + aim * 9, M.BORE / 2), M.mouth(s + aim * (s[1] - 2.6) / -aim[1], (0, 0, 1)),
        M.box((s[0] - w / 2, s[0] + w / 2), (s[1], s[1] + l), (-20, s[2] + w / 2)),
        digit.base_pocket(d.lengths, d.widths, M.SOCKET_CLEAR).moved(M.location(seat)))
    depth, lo, hi, boss = RELIEF
    behind = M.disc(8.0, M.TONGUE - depth, M.TONGUE + 0.1).intersect(M.sector(lo, hi)).cut(M.disc(boss, 0, 5))
    return M.single("carrier", base.cut(fixed, behind).fuse(pad, *root))


# ---------------------------------------------------------------- hand frame at rest
def placed(shape):
    return shape.moved(M.location(M.frames()[0]))


def carrier():
    return placed(carrier_j())


def support():
    return placed(support_j())


def trough():
    return placed(trough_j())


def rim(side):
    return placed(rim_j(side))


def parts():
    return {"thumb_carrier": carrier(), "thumb_seat_support": support(), "thumb_seat_trough": trough(),
            "thumb_seat_rim_inboard": rim(1), "thumb_seat_rim_outboard": rim(-1)}
