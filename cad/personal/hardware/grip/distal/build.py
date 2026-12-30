"""Export the four links: STEP and STL at rest in the hand frame, print STL, changes.json.

From cad/personal:  python -m hardware.grip.distal.build
"""

import json

import cadquery as cq
import numpy as np
import trimesh as tm

from digits import digit
from hardware.build import print_orientation
from hardware.frames import write
from hardware.parts import COLORS
from hardware.wear.solids import mesh as step_mesh

from . import cad, route

REST, PRINT, STEP = route.HERE / "stl", route.HERE / "print", route.HERE / "distal.step"


def save(mesh, path):
    path.parent.mkdir(exist_ok=True)
    mesh.export(path)
    back = tm.load_mesh(path)
    if not (back.is_watertight and back.is_volume and back.body_count == 1):
        raise ValueError(f"{path.name} is not one closed solid")
    if abs(back.volume - mesh.volume) > 5e-4 * mesh.volume:
        raise ValueError(f"{path.name} changed volume")
    return back


def main():
    parts = [cad.at_rest(n, cad.link(n)) for n in route.FINGERS]
    asm, info, changes = cq.Assembly(name="Bottle_distals"), {}, {}
    for p in parts:
        asm.add(digit.step_link(p.shape), name=p.name, color=cq.Color("#" + COLORS["link"]))
    asm.export(str(STEP))
    solids = cq.importers.importStep(str(STEP)).solids().vals()
    if len(solids) != len(parts):
        raise ValueError("Missing solid in the STEP")
    for p, s in zip(parts, solids, strict=True):
        dv = abs(p.shape.Volume(1e-7) - s.Volume(1e-7))
        dc = (p.shape.Center() - s.Center()).Length
        if not s.isValid() or dv > 0.01 or dc > 0.001:
            raise ValueError((p.name, "STEP round trip", dv, dc))
        step_mesh(p.name, s)
        m = p.mesh()
        rest = save(m, REST / f"{p.name}.stl")
        flat, T = print_orientation(p, m)
        flat = save(flat, PRINT / f"{p.name}.stl")
        info[p.name] = {
            "bone": p.bone,
            "volume_mm3": round(p.shape.Volume(1e-7), 4),
            "center_mm": np.round(p.shape.Center().toTuple(), 4),
            "bounds_mm": rest.bounds.round(3),
            "print_to_hand": T,
            "print_stl": f"print/{p.name}.stl",
            "print_size_mm": flat.extents.round(3),
            "step_volume_change_mm3": round(dv, 6),
        }
        changes[p.name] = {"bone": p.bone, "op": "replace", "stl": f"stl/{p.name}.stl"}
        print(p.name, info[p.name]["volume_mm3"], flat.extents.round(2), flush=True)
    write(route.HERE / "parts.json", {"units": "mm", "frame": "hand frame at rest", "parts": info})
    (route.HERE / "changes.json").write_text(json.dumps(changes, indent=2) + "\n")


if __name__ == "__main__":
    main()
