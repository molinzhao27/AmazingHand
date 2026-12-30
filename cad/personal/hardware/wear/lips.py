"""Rounded lips in place of the spherical mouths. Shared cutters for the ten-tendon assembly and witness coupons.

A sphere on a bore leaves two sharp rims. Here the bore instead curves away as a tube
bent on radius RHO + bore toward the side the line pulls to, so the lip is a true arc
that leaves the bore without a step. The straight bore stays, for the straight finger.

Use hardware.wear.trial after hardware.build to compare guide shapes.
"""

from math import cos, radians, sin, tan

import cadquery as cq
import numpy as np

from digits import digit
from hardware.bridge import PLATE
from hardware.frames import PORTS
from hardware.knuckles import module as kn
from mechanism import dimensions
from rig import apply

BORE = digit.CHANNEL_D / 2
# Lip radius and the arc it is carried through, for each kind of finger mouth.
# The swinging base has under 3 mm of bore, so its fork arc cannot start any deeper.
TONGUE, FORK = (0.8, 88.0), ((1.6, 55.0), (1.6, 62.0), (1.6, 55.0))
HEEL, ENTRY, MARGIN = (
    4.0,
    4.0,
    8.0,
)  # palm lips: radius, and arc beyond the nominal turn


def bent(c, inward, toward, rho, angle, depth, bore=BORE, lead=0.0, first=5.0):
    """Tube that leaves the bore `depth` inside c and bends by angle toward the load.

    It starts a few degrees into the arc. A start tangent to the bore gives coincident
    surfaces, and the cut can then leave the bore's plug behind as a loose solid.
    """
    c, inward, toward = (np.asarray(v, float) for v in (c, inward, toward))
    inward = inward / np.linalg.norm(inward)
    toward = toward - inward * (toward @ inward)
    toward /= np.linalg.norm(toward)
    R, a = rho + bore, radians(angle)
    mid = c + depth * inward + R * toward
    b = radians(first)
    s = mid - R * cos(b) * toward - R * sin(b) * inward
    out_of = -inward * cos(b) + toward * sin(b)
    face = cq.Face.makeFromWires(
        cq.Wire.makeCircle(bore, cq.Vector(*s), cq.Vector(*out_of))
    )
    hinge = np.cross(-inward, toward)
    arc = cq.Solid.revolve(
        face, angle - first, cq.Vector(*mid), cq.Vector(*(mid + hinge))
    )
    end = mid - R * cos(a) * toward - R * sin(a) * inward
    way = -inward * cos(a) + toward * sin(a)
    out = [arc]
    if lead:
        out.append(cq.Solid.makeCylinder(bore, lead, cq.Vector(*end), cq.Vector(*way)))
    return out


def lip_depth(d, j, fork):
    """Bore depth, from the drawn mouth centre, where the arc has to start.

    The arc then reaches the slanted stop face (or the slot) before it runs out.
    """
    rho, angle = FORK[j] if fork else TONGUE
    a = np.radians(np.linspace(0, angle, 200))
    p, q = digit._guide_y(d, j)
    beta = radians(d.beta[j] + (0 if fork else digit.STOP_GAP))
    z = d.line_r[j] + BORE + rho * (1 - np.cos(a))
    face = z * tan(beta)
    if fork:
        slot = np.sqrt(np.maximum((d.R[j] + digit.RADIAL_GAP) ** 2 - z**2, 0))
        face = np.maximum(face, slot)
    deep = face - (
        -p if fork else q
    )  # of the face behind the mouth centre, at this height
    return float(deep[-1] + rho * sin(a[-1]))


def tools(d, j, fork, y, z, back):
    rho, angle = FORK[j] if fork else TONGUE
    return bent(
        [0, y, z],
        back,
        [0, 0, -1],
        rho,
        angle,
        lip_depth(d, j, fork),
        lead=2.0,
        first=8.0 if d.n == 2 and j == 1 and not fork else 5.0,
    )


def link(name, part, rounded=True):
    """One finger link in the straight frame, as drawn or with rounded flexor mouths."""
    s = dimensions()[name]
    d = digit.Dims(s.lengths, s.widths)
    side = -1 if name in ("index", "middle", "thumb") else 1
    j = digit.names(d.n).index(part)
    last = j == d.n - 1
    mouth = loaded if rounded else None
    return digit._solid(
        part,
        digit._distal(d, side, mouth) if last else digit._segment(d, j, side, mouth),
    )


def loaded(d, j, fork, y, z):
    """Fork and tongue cutter with the tunnel's true slope, in the straight frame."""
    i = j - 1 if fork else j
    lean = 0.0
    if 0 <= i < d.n - 1:
        lean = (d.line_r[i] - d.line_r[i + 1]) / (d.piv[i + 1] - d.piv[i])
    back = np.array([0, 1, lean]) * (-1 if fork else 1)
    a, *rest = tools(d, j, fork, y, z, back)
    return a.fuse(*rest)


# The other six ports turn the line by less than 8 deg.
HEEL_KEYS = ("middle_flex", "thumb_side", "thumb_flex", "little_side")
# Past its port the middle line runs through a channel in the little finger's rail.
LEAD = {"middle_flex": 9.0}


def _entry_lip(h, n, kind):
    """Lip for a knuckle entry: center, inward, toward, bore, rho, angle, depth."""
    s = h.specs[n]
    g = kn.Geometry(n, s)
    raw = kn._fixed_solid(g)
    u, v, z = kn._local(n)[4][kind]
    at = np.array([g.s * u, g.y(v), z])
    return entry(g, raw, kind, s.frame, at)


def entry(g, raw, kind, frame, at):
    vertex = cq.Vertex.makeVertex(*at)
    normal = np.array(
        min(raw.Faces(), key=lambda f: f.distance(vertex))
        .normalAt(cq.Vector(*at))
        .toTuple()
    )
    x, zz = PORTS[f"{g.name}_{kind}"]
    back = apply(np.linalg.inv(frame), [x, PLATE, zz]) - at
    turn = np.degrees(np.arccos(-back[1] / np.linalg.norm(back)))
    toward = np.array([back[0], 0, back[2]]) / np.hypot(back[0], back[2])
    rho, angle, bore = (
        ENTRY,
        turn + MARGIN,
        (digit.CHANNEL_D if kind == "flex" else kn.PULL_D) / 2,
    )
    height = bore + rho * (1 - cos(radians(angle)))
    depth = -height * (toward @ normal) / normal[1] + rho * sin(radians(angle))
    return at, np.array([0, 1.0, 0]), toward, bore, rho, angle, depth


def heel_lip(interfaces, key):
    x, z = PORTS[key]
    c = np.array([x, PLATE, z], float)
    go = np.asarray(interfaces[key.split("_")[0]]["entry"][key.split("_")[1]]) - c
    turn = np.degrees(np.arccos(go[1] / np.linalg.norm(go)))
    toward = np.array([go[0], 0, go[2]]) / np.hypot(go[0], go[2])
    # thumb_flex pulls onto the 1 mm web to the next port, so its arc has to stay small.
    # The middle's arc ends along the line itself, so its lead follows the channel.
    rho, angle = (
        1.5 if key == "thumb_flex" else HEEL,
        turn + (0 if key in LEAD else MARGIN),
    )
    return c, np.array([0, -1.0, 0]), toward, 1.3, rho, angle, rho * sin(radians(angle))
