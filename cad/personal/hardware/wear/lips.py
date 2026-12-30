"""Rounded lips in place of the spherical mouths. A trial, applied without editing the hand.

A sphere on a bore leaves two sharp rims. Here the bore instead curves away as a tube
bent on radius RHO + bore toward the side the line pulls to, so the lip is a true arc
that leaves the bore without a step. The straight bore stays, for the straight finger.

python -m hardware.wear.lips      # trial parts of the four long fingers and heel, about 30 s
"""

import os
import sys
from concurrent.futures import ProcessPoolExecutor
from math import cos, radians, sin, tan
from unittest import mock

import cadquery as cq
import numpy as np

from digits import digit
from hardware.bridge import PLATE
from hardware.frames import BUILD, CARRIER, LINKS, NAMES, PORTS, Kinematics
from hardware.knuckles import module as kn
from hardware.parts import load_interfaces
from hardware.wear.solids import step_parts
from mechanism import dimensions
from rig import apply, transform

BORE = digit.CHANNEL_D / 2
# Lip radius and the arc it is carried through, for each kind of finger mouth.
# The swinging base has under 3 mm of bore, so its fork arc cannot start any deeper.
TONGUE, FORK = (0.8, 88.0), ((1.6, 55.0), (1.6, 62.0), (1.6, 55.0))
if os.environ.get("WEAR_SMALL_LIPS"):  # the trade-off case in README.md
    TONGUE, FORK = (0.5, 88.0), ((0.8, 55.0), (0.8, 65.0), (0.8, 55.0))
HEEL, ENTRY, MARGIN = 4.0, 4.0, 8.0  # palm lips: radius, and arc beyond the nominal turn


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
    face = cq.Face.makeFromWires(cq.Wire.makeCircle(bore, cq.Vector(*s), cq.Vector(*out_of)))
    hinge = np.cross(-inward, toward)
    arc = cq.Solid.revolve(face, angle - first, cq.Vector(*mid), cq.Vector(*(mid + hinge)))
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
    deep = face - (-p if fork else q)  # of the face behind the mouth centre, at this height
    return float(deep[-1] + rho * sin(a[-1]))


def tools(d, j, fork, y, z, back):
    rho, angle = FORK[j] if fork else TONGUE
    return bent([0, y, z], back, [0, 0, -1], rho, angle, lip_depth(d, j, fork), lead=2.0)


def link(name, part, rounded=True):
    """One finger link in the straight frame, as drawn or with rounded flexor mouths."""
    s = dimensions()[name]
    d = digit.Dims(s.lengths, s.widths)
    side = -1 if name in ("index", "middle", "thumb") else 1
    j = digit.names(d.n).index(part)
    last = j == d.n - 1
    make = lambda: digit._distal(d, side) if last else digit._segment(d, j, side)
    if not rounded:
        return digit._solid(part, make())
    old = digit._flare
    mid = (d.piv[j] + (d.piv[j + 1] if not last else d.tip)) / 2
    slope = 0.0 if last else (d.line_r[j] - d.line_r[j + 1]) / (d.piv[j + 1] - d.piv[j])

    def flare(y, z):
        if z > 0:  # the elastic's mouths are left alone
            return old(y, z)
        fork = y > mid
        back = np.array([0, 1, slope]) * (-1 if fork else 1)
        a, *rest = tools(d, j + fork, fork, y, z, back)
        return a.fuse(*rest)

    with mock.patch.object(digit, "_flare", flare):
        return digit._solid(part, make())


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
    vertex = cq.Vertex.makeVertex(*at)
    normal = np.array(min(raw.Faces(), key=lambda f: f.distance(vertex)).normalAt(cq.Vector(*at)).toTuple())
    x, zz = PORTS[f"{n}_{kind}"]
    back = apply(np.linalg.inv(s.frame), [x, PLATE, zz]) - at
    turn = np.degrees(np.arccos(-back[1] / np.linalg.norm(back)))
    toward = np.array([back[0], 0, back[2]]) / np.hypot(back[0], back[2])
    rho, angle, bore = ENTRY, turn + MARGIN, (digit.CHANNEL_D if kind == "flex" else kn.PULL_D) / 2
    height = bore + rho * (1 - cos(radians(angle)))
    depth = -height * (toward @ normal) / normal[1] + rho * sin(radians(angle))
    return at, np.array([0, 1.0, 0]), toward, bore, rho, angle, depth


def heel_lip(h, key):
    x, z = PORTS[key]
    c = np.array([x, PLATE, z], float)
    go = np.asarray(h.interfaces[key.split("_")[0]]["entry"][key.split("_")[1]]) - c
    turn = np.degrees(np.arccos(go[1] / np.linalg.norm(go)))
    toward = np.array([go[0], 0, go[2]]) / np.hypot(go[0], go[2])
    # thumb_flex pulls onto the 1 mm web to the next port, so its arc has to stay small.
    # The middle's arc ends along the line itself, so its lead follows the channel.
    rho, angle = 1.5 if key == "thumb_flex" else HEEL, turn + (0 if key in LEAD else MARGIN)
    return c, np.array([0, -1.0, 0]), toward, 1.3, rho, angle, rho * sin(radians(angle))


def knuckle(h, n, moving):
    """Swinging base or fixed clevis in the digit frame, with rounded bend-line mouths."""
    try:
        return _knuckle(h, n, moving, 5.0)
    except RuntimeError:  # index clevis: the kernel needs the arc to start a little later
        return _knuckle(h, n, moving, 8.0)


def _knuckle(h, n, moving, first):
    s = h.specs[n]
    g = kn.Geometry(n, s)
    old = kn.Geometry.flare
    slot = digit._guide_y(g.d, 0)[0] + g.P

    def flare(self, u, v, z, radius=1.25):
        if moving and u == 0 and z < 0 and abs(v - slot) < 1e-9:
            a, *rest = tools(g.d, 0, True, g.y(v), z, [0, -1, 0])
        elif not moving and v < kn.WALL_V - 1:
            at, inward, toward, bore, rho, angle, depth = _entry_lip(h, n, "side" if u else "flex")
            a, *rest = bent(at, inward, toward, rho, angle, depth, bore, lead=1.0, first=first)
        else:
            return old(self, u, v, z, radius)
        return a.fuse(*rest)

    with mock.patch.object(kn.Geometry, "flare", flare):
        return digit._solid(n, kn._base(g) if moving else kn._fixed(g)[0])


def heel(h, rounded=True):
    """Heel block of the STEP palm, y below 16 mm. Rounding only ever removes plastic."""
    block = cq.Solid.makeBox(70, 18, 40, cq.Vector(-35, -2, -20))
    shape = step_parts()["palm_10"][1].intersect(block)
    shape = max(shape.Solids(), key=lambda x: x.Volume())
    if not rounded:
        return shape
    cuts = []
    for key in HEEL_KEYS:
        c, inward, toward, bore, rho, angle, depth = heel_lip(h, key)
        cuts += bent(c, inward, toward, rho, angle, depth, bore, lead=LEAD.get(key, 0.3))
    return digit._solid("heel", shape.cut(*cuts))


def make(job):
    name, part = job
    from build_hand import Part

    h = Kinematics(load_interfaces())
    folder = BUILD / "wear/trial"
    folder.mkdir(parents=True, exist_ok=True)
    for old in folder.glob(f"{name}_{part}.*"):  # never check a stale part
        old.unlink()
    if part == "heel":
        a, b, frame, bone = heel(h, False), heel(h), np.eye(4), 0
    elif part in ("base", "clevis"):
        _, fixed, base, _, _ = kn._local(name)
        a, b = (base if part == "base" else fixed), knuckle(h, name, part == "base")
        frame, bone = h.specs[name].frame, CARRIER[name] if part == "base" else 0
    else:
        a, b = link(name, part, False), link(name, part)
        s = h.specs[name]
        j = digit.names(len(s.lengths)).index(part)
        bone = LINKS[name][j]
        frame = h.neutral[bone] @ transform(t=(0, -sum(s.lengths[:j]), 0))
    m = Part(f"{name}_{part}", "", b).mesh()
    m.export(folder / f"{name}_{part}.stl")
    m.apply_transform(frame)
    np.savez_compressed(folder / f"{name}_{part}.npz", v=m.vertices, f=m.faces, bone=bone)
    return name, part, a.Volume(), b.Volume(), m.is_volume


def main():
    parts = ("proximal", "middle", "distal", "base", "clevis")
    jobs = [("palm", "heel")] + [(n, p) for n in (sys.argv[1:] or NAMES[:4]) for p in parts]
    failed = 0
    with ProcessPoolExecutor(6) as pool:
        for f in [pool.submit(make, j) for j in jobs]:
            if f.exception():
                print("FAILED", f.exception(), flush=True)
                failed += 1
                continue
            n, p, a, b, ok = f.result()
            print(f"{n} {p}: {a:.1f} -> {b:.1f} mm3, closed mesh {ok}", flush=True)
    sys.exit(bool(failed))


if __name__ == "__main__":
    main()
