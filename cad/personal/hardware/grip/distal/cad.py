"""Fingertip link with the shallower bend tunnel. Everything else is digits.digit._distal."""

import cadquery as cq

from digits import digit
from hardware.frames import LINKS
from hardware.parts import Part
from hardware.wear import lips
from palm import loc

from . import route

GROOVE_END = 195  # polar angle from +Y. The line needs up to 215, the elastic lies below 165


def body(d, j, side):
    """The current distal link before its flexor cuts: envelope, joint half, elastic, screw."""
    W, R, r, y0 = d.W[j], d.R[j], d.line_r[j], d.piv[j]
    k = 0.88
    ay = min(0.62 * W, 0.5 * (d.tip - y0))
    env = digit._envelope(y0, W, 2 * R, d.tip - ay, k * W, 2 * k * R, y0 - R - 0.5, d.tip - ay)
    rings = []
    for u in (0, 0.2, 0.4, 0.58, 0.73, 0.85, 0.94, 1.0):
        f = k * (1 - (0.990 * u) ** 1.92) ** 0.5
        rings.append(digit._section(d.tip - ay + u * ay, f * W, 2 * f * R).moved(
            cq.Location(cq.Vector(0, 0, 0.36 * R * (k - f)))))
    env = env.fuse(cq.Solid.makeLoft(rings, True)).clean()
    ye = digit._clamp(d, j)[0]
    return digit._child_side(d, j, env).cut(
        digit._rod((0, y0, r), (0, ye + 2, r), digit.CHANNEL_D),
        digit._flare(y0 + r * digit.tan(digit.radians(digit.DORSAL_SPLIT + 1)), r),
        digit._screw(ye, r, side))


def flexor_tools(d, j):
    """Groove past the pin, tunnel, rounded mouth and stopper pocket."""
    y0, R = d.piv[j], d.R[j]
    b, z = route.BORE_D / 2, route.LINE_Z
    # Palmar half only. The elastic keeps its own groove floor on the dorsal side.
    ring = digit._cyl_x(y0, R + 1, -digit.GROOVE_W / 2, digit.GROOVE_W / 2).cut(
        digit._cyl_x(y0, route.FLOOR, -digit.GROOVE_W, digit.GROOVE_W))
    groove = ring.cut(digit._sector(y0, -90 + route.STOP_FACE, GROOVE_END))
    roof_y = (z - b) * digit.tan(digit.radians(route.STOP_FACE))
    pocket = y0 + route.pocket_y(d)
    arc, *lead = lips.bent([0, y0 + route.mouth_y(), -z], [0, 1, 0], [0, 0, -1],
                           route.RHO, route.ARC, route.lip_depth(), bore=b, lead=2.0)
    return [groove, digit._rod((0, y0 + roof_y, -z), (0, pocket + 1, -z), route.BORE_D),
            arc.fuse(*lead),
            digit._box(-digit.POCKET_W / 2, digit.POCKET_W / 2, pocket, pocket + digit.POCKET_L,
                       -R - 1, -z + digit.POCKET_W / 2)]


def former_tools(d, j):
    """The committed link's flexor cuts, to prove that nothing else differs."""
    r, y0 = d.line_r[j], d.piv[j]
    pocket, w = y0 + route.pocket_y(d), digit.POCKET_W / 2
    return [digit._rod((0, y0, -r), (0, pocket + 1, -r), digit.CHANNEL_D),
            lips.loaded(d, j, False, y0 + digit._guide_y(d, j)[1], -r),
            digit._box(-w, w, pocket, pocket + digit.POCKET_L, -d.R[j] - 1, -r + 1.7)]


def side_of(n):
    return -1 if n in ("index", "middle") else 1


def link(n):
    """One solid in the straight digit frame."""
    d = route.dims(route.kin(), n)
    return digit._solid(f"{n}_distal", body(d, 2, side_of(n)).cut(*flexor_tools(d, 2)))


def at_rest(n, shape):
    """Same placement as hardware.parts.finger_parts."""
    s = route.kin().specs[n]
    posed = digit.pose_digit({"distal": shape}, s.lengths, s.rest)["distal"]
    return Part(f"{n}_distal", posed.moved(loc(s.frame)), "link", LINKS[n][2])
