"""Throwaway knuckle ends of the four proximal links, two sabotaged controls, and trial versions of the slot wall. Millimetres.

    cd cad/personal && export HAND_OUT=/path/to/out     # existing cache, only read
    python -m hardware.grip.lip_trial.build             # stl/, manifest.json, about 10 s

Every solid is cut from the installed links in grip/kit/assembly.py. Nothing in the hand is changed. The STLs stand
as the links are printed, with the first-knuckle pin above x = y = 0.
"""

import json
from contextlib import contextmanager
from pathlib import Path

import numpy as np
import trimesh as tm

from hardware.assist import cad as acad
from hardware.assist.geometry import BORE, FINGERS, LINKS, Assist
from hardware.frames import ASM, write
from hardware.grip.first_print import build as first
from hardware.grip.kit import assembly as kit
from hardware.grip.knuckles.hand import manifold, mesh

HERE = Path(__file__).resolve().parent
TAIL = 23.0  # sample length beyond the lip face: 10 mm to clamp behind the knot pocket, short of the next joint
MOST = 0.25  # a wall thicker than this would make the slot narrower than its own tunnel
STRAP = 0.48  # three layers left under the tunnel of the weak control
SAMPLES = (*FINGERS, "index_no_wall", "index_weak")


def stand(a, n):
    """Hand frame to the bed: turned as printed, pin at x = y = 0, lowest point of the link on the bed."""
    row = json.loads((ASM / "hand_10.json").read_text())["parts"][f"{n}_proximal"]
    M = np.linalg.inv(np.array(row["print_to_hand"]))
    pin = (M @ a.h.neutral[LINKS[n][0]])[:3, 3]
    M[:2, 3] -= pin[:2]
    return M


def grounded(m, M):
    m = m.copy().apply_transform(M)
    lift = np.eye(4)
    lift[2, 3] = -m.bounds[0, 2]
    return m.apply_transform(lift), lift @ M


@contextmanager
def slot(add, lip_u):
    """acad's own slot with its inner face moved outwards by `add`. The constant is put back afterwards."""
    if not 0 <= add <= MOST:
        raise ValueError(add)
    old = acad.MOUTH
    acad.MOUTH = old - add / lip_u
    try:
        yield
    finally:
        acad.MOUTH = old


def version(a, add=0.0):
    """The first-print index coupon with a slot wall thicker by `add`. The line, lip, tunnel and main mouth stay."""
    with slot(add, a.at["index"].lip_u):
        link = mesh(first.solid_of(acad.proximal(a, "index")))
    return grounded(mesh(first.coupon(link, a)), stand(a, "index"))[0]


def sample(a, parts, name):
    """(mesh on the bed, hand-to-bed) of one throwaway sample."""
    n, _, fault = name.partition("_")
    k = a.at[n]
    m, M = grounded(parts[f"{n}_proximal"][2], stand(a, n))
    box = lambda x, y, z: first.block([k.side * v for v in x], y, z)
    solid = manifold(m) ^ box((-20, 20), (-20, k.lip_y + TAIL), (-1, 20))
    pin = (M @ a.h.neutral[LINKS[n][0]])[2, 3]
    floor = pin - k.lip_z - BORE
    if fault == "no_wall":  # nothing between the slot and the main line's mouth, up to the roof of the slot
        solid -= box((0.3, k.lip_u - 0.3), (k.lip_y - 2.6, k.lip_y + 0.1), (-1, floor + 0.3))
    if fault == "weak":  # the lip becomes a thin strap across a notch from below
        solid -= box((k.lip_u - 1.0, k.lip_u + 1.6), (-20, k.knot[1] - 1.5), (-1, floor - STRAP))
    solid = first.biggest(solid, 0.3)
    return mesh(solid.simplify(4e-3) if fault else solid), M  # the slicer throws away slivers left by the extra cuts


def main():
    a, parts = Assist(), kit.make(True)
    (HERE / "stl").mkdir(exist_ok=True)
    rows = {}
    for name in SAMPLES:
        m, M = sample(a, parts, name)
        path = HERE / "stl" / f"{name}.stl"
        m.export(path)
        again = tm.load_mesh(path)
        if not again.is_volume or again.body_count != 1:
            raise ValueError(name)
        rows[name] = {"stl": f"stl/{name}.stl", "sha256_16": first.digest(path), "volume_mm3": round(float(again.volume), 1),
                      "size_mm": again.extents.round(2), "hand_to_bed": M}
        print(name, rows[name]["volume_mm3"], rows[name]["size_mm"])
    write(HERE / "manifest.json", {"units": "mm", "status": "CAD only, nothing printed. Never fit a sample to the hand.",
                                   "source": "hardware/grip/kit/assembly.py make(seated=True)", "parts": rows})


if __name__ == "__main__":
    main()
