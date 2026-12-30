"""Standing rail coupons for the open palm: geometry, load plan and the bending sum.

    python rail.py      rewrites stl/ (three parts, print orientation, layers across the rail)

Units N, mm, MPa. The rail between foot and string hole is the palm's own octagon (../bridge.py, palm.beam).
"""

import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
RAILS = {"deep": (8.5, 9.9), "old": (8.5, 6.4)}      # width, depth. Loads bend the depth
COUPONS = {"deep_1": 1, "old_1": 3, "deep_2": 2}   # name: dots on the foot
LOADS_G = {"deep": (100, 200, 300), "old": (50, 100, 150)}
FOOT = (30.0, 14.0, 18.0)     # width, depth, height. The only clamped part
GAUGE = 100.0                 # foot face to string hole
HEAD = 18.0                   # past the string hole: skewer socket, carries no load
SKEWER, SOCKET = 3.4, 14.0
SIDE = 10.0                   # skewer A, beside the rail
SCALE_AT = 230.0              # foot face to paper
E_ACROSS, WALL, CORE = 1440.0, 1.7, 0.25   # what ../stiffness assumes
G = 9.80665e-3                # N per gram


def section(width, depth, wall=WALL, core=CORE, n=600):
    """Depth-wise second moment, with the sparse core counted at `core`."""
    x = (np.arange(n) + 0.5) / n * width / 2
    y = ((np.arange(n) + 0.5) / n * depth / 2)[:, None]
    cut = min(width, depth) / 4
    edge = np.minimum(np.minimum(width / 2 - x, depth / 2 - y), ((width + depth) / 2 - cut - x - y) / 2**0.5)
    return float((np.where(edge > 0, np.where(edge <= wall, 1.0, core), 0) * y**2).sum() * width * depth / n**2)


def spread_per_newton(inertia, E=E_ACROSS, scale_at=SCALE_AT):
    """Skewer B minus skewer A on the paper, mm per N. Clamp and foot rotation drop out."""
    return GAUGE**2 * (GAUGE / 3 + (scale_at - GAUGE) / 2) / (E * inertia)


def solid(kind, dots):
    import cadquery as cq

    sys.path.insert(0, str(HERE.parents[1]))
    from palm import beam

    w, d = RAILS[kind]
    up = lambda x, y, z, r, h: cq.Solid.makeCylinder(r, h, cq.Vector(x, y, z), cq.Vector(0, 0, 1))
    foot = cq.Workplane().box(*FOOT, centered=(True, True, False)).edges("|Z").chamfer(1.5).val()
    # palm.beam runs along y with its depth on z. Stand it up the way the palm is printed.
    rail = beam((0, FOOT[2] - 1, 0), (0, FOOT[2] + GAUGE + HEAD, 0), w, d).rotate(cq.Vector(), cq.Vector(1, 0, 0), 90)
    hole = cq.Solid.makeCylinder(1.2, 20, cq.Vector(-10, 0, FOOT[2] + GAUGE), cq.Vector(1, 0, 0))
    cuts = [hole, up(0, 0, FOOT[2] + GAUGE + HEAD - SOCKET, SKEWER / 2, 20), up(SIDE, 0, FOOT[2] - SOCKET, SKEWER / 2, 20)]
    cuts += [up(-12 + 4 * (i % 2), -3.5 + 7 * (i // 2), FOOT[2] - 0.8, 1.0, 2) for i in range(dots)]
    part = foot.fuse(rail).clean().cut(*cuts).clean()
    assert part.isValid() and len(part.Solids()) == 1
    return part.Solids()[0]


if __name__ == "__main__":
    (HERE / "stl").mkdir(exist_ok=True)
    for name, dots in COUPONS.items():
        part = solid(name.split("_")[0], dots)
        part.exportStl(str(HERE / f"stl/{name}.stl"), 0.02, 0.1)
        box = part.BoundingBox()
        print(name, [round(v, 2) for v in (box.xlen, box.ylen, box.zlen)], round(part.Volume()), "mm3")
