"""Self-setting spread lock for the four long fingers (CadQuery, mm).

    cd cad/personal && python -m hardware.grip.autolock.design     # rewrites stl/, step/, changes.json

Frame of ../../knuckles/module.py: u outward, v toward the fingertip from the spread dowel, z toward the
back of the hand. A strut hinged in the outer lug fills the gap between that lug and the clevis wall, so
the finger cannot be pushed outward. The spread line is tied to the strut's short arm, below the hinge.
Its first half millimetre swings the strut up in front of a recess in the wall. Only then does the lug move.
"""

import json
from functools import lru_cache
from math import cos, radians, sin, sqrt
from pathlib import Path

import cadquery as cq
import numpy as np
from cadquery import Solid, Vector, Wire

from hardware.frames import CARRIER
from hardware.knuckles import module as km
from mechanism import dimensions

HERE = Path(__file__).resolve().parent
NAMES = km.NAMES

HV, HZ = 2.6, -1.4  # hinge
PIN_D, PIN_L, PIN_RUN = 1.5, 4.0, 1.65  # steel dowel, pressed in the lug, free in the strut
OFFSET = 0.4  # strut centre plane, inward of the spread line
HALF = 1.0  # half width of the strut
SIDE = 0.15  # air each side of it
CZ = -1.7  # centre of the nose arc, a little palmar of the hinge, so load holds the strut down
Z0, Z1 = -2.7, -0.4  # strut, palmar and dorsal faces when set
LAND = -1.2  # the wall is solid palmar of this and recessed above it
LIFT = 16.0  # deg, strut fully raised
CLEAR = 0.10  # nose to wall with the finger on its rest stop
SIZES = (-0.2, -0.1, 0.0, 0.1, 0.2)  # strut lengths to choose from
EYE = 1.5
ARM = (1.7, 4.2)  # short arm, v
WIDE = (OFFSET + HALF, 1.5)  # its width inward and outward of the line; flush with the strut inside, to print flat
WIDE_Z = -2.85
LINE_D = 1.1
SPRING_V, SPRING_D, SPRING_TOP = 0.3, 3.3, 3.7  # pocket for a 3 mm compression spring


@lru_cache(maxsize=None)
def geometry(name):
    return km.Geometry(name, dimensions()[name])


def frame(name):
    return np.asarray(dimensions()[name].frame, float)


def centre(g):
    return g.k.arm - OFFSET


def swing(v, z, deg):
    """Raise a point of the strut about the hinge."""
    a, b, t = v - HV, z - HZ, radians(deg)
    return HV + a * cos(t) + b * sin(t), HZ - a * sin(t) + b * cos(t)


def nose_v(g):
    """v at which the nose stands CLEAR off the wall while the finger is on its rest stop."""
    q = radians(g.k.limits[0] - km.STOP_MARGIN)
    return (km.WALL_V + CLEAR + centre(g) * sin(q)) / cos(q)


def side(g, vz, u0, u1):
    """Prism along u from a (v, z) outline."""
    w = Wire.makePolygon([Vector(g.s * u0, g.y(v), z) for v, z in vz], close=True)
    return Solid.extrudeLinear(w, [], Vector(g.s * (u1 - u0), 0, 0))


def along_u(g, dia, v, z, u0, u1):
    return Solid.makeCylinder(dia / 2, u1 - u0, Vector(g.s * u0, g.y(v), z), Vector(g.s, 0, 0))


def _strut(g, size=0.0):
    c, a = centre(g), g.k.arm
    rho = HV - nose_v(g) + size
    arc = [(HV - sqrt(rho**2 - (z - CZ) ** 2), z) for z in np.linspace(Z0 + 0.25, Z1, 9)]
    low = max(km.dg.PALMAR_FLAT - g.R + 0.25, -g.r - 1.4)
    beam = side(g, [*arc, (HV, Z1), (HV, Z0), (arc[0][0] + 0.25, Z0)], c - HALF, c + HALF)
    eye = along_u(g, 2 * EYE, HV, HZ, c - HALF, c + HALF)
    neck = side(g, [(ARM[0], Z0 + 0.4), (ARM[1] - 0.2, HZ), (ARM[1], WIDE_Z), (ARM[1], WIDE_Z - 0.5),
                    (ARM[0], WIDE_Z - 0.5)], c - HALF, c + HALF)
    arm = side(g, [(ARM[0], WIDE_Z), (ARM[1], WIDE_Z), (ARM[1], low), (ARM[0], low)], a - WIDE[0], a + WIDE[1])
    s = beam.fuse(eye, neck, arm).clean()
    s = s.cut(along_u(g, PIN_RUN, HV, HZ, 0, 20), g.bore(LINE_D, a, -g.r, 0, 9))
    return s


def _pocket(g):
    """What the lug loses: strut and arm with their swing, line knot, spring and hinge pin."""
    c, a, pal = centre(g), g.k.arm, -g.R - 1
    u0, u1 = c - HALF - SIDE, c + HALF + SIDE
    back = [swing(ARM[0], z, LIFT) for z in (Z0, pal)]  # the arm lands on this face when fully raised
    out = [
        side(g, [(-2.2, Z0), (ARM[0], Z0), (HV, Z0 - 0.3), (HV + EYE + 0.3, Z0 - 0.3), (HV + EYE + 0.3, 0.4),
                 (-0.6, 0.9), (-2.2, 1.4)], u0, u1),
        side(g, [(ARM[0], Z0 + 0.15), back[0], back[1], (ARM[1] + 0.25, pal), (ARM[1] + 0.25, Z0 + 0.15)],
             a - WIDE[0] - 0.2, 20),
        g.box(a - 1.75, 20, ARM[1], 7.0, pal, -g.r + 1.7),
        g.cyl(SPRING_D / 2, Z1, SPRING_TOP, c, SPRING_V),
        along_u(g, PIN_D, HV, HZ, g.half - 0.2 - PIN_L, 20),
        along_u(g, 0.9, HV, HZ, 3.0, 6.0),  # to push the pin out again
    ]
    return out


def _fill(g):
    """Close the old knot pocket and carry the lug back over the spring."""
    a = g.k.arm
    old = g.box(a - 1.71, g.half, km.KNOT_WALL - 0.61, km.KNOT_WALL - 0.6 + km.POCKET[1] + 0.01, -3.0, -g.r + 1.71)
    h, b = g.half, 2.0
    w = [(5.0, 1.5), (h, 1.5), (h, g.R - b), (h - b, g.R), (5.0, g.R)]
    wire = Wire.makePolygon([Vector(g.s * u, g.y(-2.0), z) for u, z in w], close=True)
    return old, Solid.extrudeLinear(wire, [], Vector(0, 1.6, 0))


def _one(shape, label):
    solids = shape.Solids()
    if len(solids) != 1 or not solids[0].isValid():
        raise ValueError((label, [round(s.Volume(), 3) for s in solids]))
    return solids[0]


def place(name, shape):
    return shape.moved(km._loc(frame(name)))


def base(name):
    g = geometry(name)
    local = km._local(name)[2]
    return _one(place(name, local.fuse(*_fill(g)).clean().cut(*_pocket(g))), name + " base")


def strut(name, size=0.0, raised=False):
    g = geometry(name)
    s = _strut(g, size)
    if raised:
        s = s.rotate(Vector(0, g.y(HV), HZ), Vector(1, g.y(HV), HZ), -LIFT)
    return _one(place(name, s), name + " strut")


def pin(name):
    g = geometry(name)
    return place(name, along_u(g, PIN_D, HV, HZ, g.half - 0.2 - PIN_L, g.half - 0.2))


def recess(name):
    """Room in the clevis wall for the raised strut over the whole spread range. Subtract from the palm."""
    g = geometry(name)
    c, q = centre(g), radians(g.k.limits[1] + km.STOP_MARGIN)
    at = lambda u, v: (u * cos(q) + v * sin(q), -u * sin(q) + v * cos(q))
    v = nose_v(g) - max(SIZES) - 0.05
    deep = at(c + HALF, v)[1] - 0.3
    inner = min(at(c - HALF, v)[0] - 0.25, c - HALF - 0.25)
    inner = max(inner, km.NECK)
    return place(name, g.box(inner, g.half + 1.0, deep, km.WALL_V + 0.3, LAND, 2.2))


def solids():
    out = {}
    for n in NAMES:
        out[f"{n}_base"] = base(n), {"bone": CARRIER[n], "op": "replace"}
        out[f"{n}_strut"] = strut(n), {"bone": CARRIER[n], "op": "add"}
        out[f"{n}_strut_pin"] = pin(n), {"bone": CARRIER[n], "op": "add"}
    for n in NAMES:
        out[f"palm_strut_recess_{n}"] = recess(n), {"bone": 0, "op": "subtract", "target": "palm_10"}
    return out


def plate():
    """Every strut length lying on its inner side. Along x index to little, along y short to long."""
    out = []
    for i, n in enumerate(NAMES):
        g = geometry(n)
        for j, e in enumerate(SIZES):
            s = _strut(g, e).rotate(Vector(), Vector(0, 1, 0), -90 * g.s)  # u up
            b = s.BoundingBox()
            out.append(s.moved(cq.Location(Vector(12 * i - b.xmin, 16 * j - b.ymin, -b.zmin))))
    return out


def main():
    from hardware.knuckles.check import mesh_of

    for d in ("stl", "step"):
        (HERE / d).mkdir(exist_ok=True)
    changes = {}
    for name, (shape, entry) in solids().items():
        mesh_of(shape).export(HERE / "stl" / f"{name}.stl")
        cq.exporters.export(cq.Workplane(obj=shape), str(HERE / "step" / f"{name}.step"))
        changes[name] = {**entry, "stl": f"stl/{name}.stl"}
        print(f"{name:28s} {shape.Volume():9.2f} mm3", flush=True)
    import trimesh

    trimesh.util.concatenate([mesh_of(s) for s in plate()]).export(HERE / "stl/strut_sizes_plate.stl")
    old = json.loads((HERE.parent / "knuckles/changes.json").read_text())
    for k, v in old.items():  # the clevis ties are kept, the screw locks are not
        if k.startswith("palm_tie"):
            changes[k] = {**v, "stl": "../knuckles/" + v["stl"]}
    rows = [f"  {json.dumps(k)}: {json.dumps(v)}" for k, v in changes.items()]
    (HERE / "changes.json").write_text("{\n" + ",\n".join(rows) + "\n}\n")


if __name__ == "__main__":
    main()
