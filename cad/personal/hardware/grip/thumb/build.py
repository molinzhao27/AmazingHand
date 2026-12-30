"""Write the seat parts. Run from cad/personal: python -m hardware.grip.thumb.build   (about 20 s)

    stl/     rest frame of the hand, mm, for the integrator. palm_10_with_seat is the merged result
    print/   the two prints, standing as they should be printed
    step/    the same solids as CAD
    changes.json    what to do with each solid
"""

import json
from pathlib import Path
from types import SimpleNamespace

import cadquery as cq
import trimesh as tm

from build_hand import Part
from check_assembly import solid
from hardware.build import print_orientation, step_palm

from . import seat
from .scene import mesh, out

HERE = Path(__file__).resolve().parent
PALM = "palm_10"
OPS = {"thumb_carrier": {"bone": 13, "op": "replace"}, "thumb_seat_support": {"bone": 0, "op": "union", "target": PALM},
       **{f"thumb_seat_{k}": {"bone": 0, "op": "subtract", "target": PALM} for k in ("trough", "rim_inboard", "rim_outboard")}}


def merged(meshes, palm=None):
    """Palm with every listed change, in the listed order, as an integrator would apply it."""
    s = solid(mesh(PALM) if palm is None else palm)
    for n, c in OPS.items():
        if c.get("target") == PALM:
            s = s + solid(meshes[n]) if c["op"] == "union" else s - solid(meshes[n])
    if len(s.decompose()) != 1:
        raise ValueError("The changed palm is not one solid")
    return s


def merged_cad(shapes):
    palm = cq.Shape.importBrep(str(out() / f"hardware/parts/{PALM}.brep")).Solids()[0]
    for n, c in OPS.items():
        if c.get("target") == PALM:
            palm = palm.fuse(shapes[n]) if c["op"] == "union" else palm.cut(shapes[n])
    (palm,) = palm.clean().Solids()
    return palm


def save(m, path):
    path.parent.mkdir(exist_ok=True)
    m.export(path)
    again = tm.load_mesh(path)
    if not again.is_volume or abs(again.volume - m.volume) > 1e-3 * m.volume:
        raise ValueError((path.name, "does not survive the STL file"))
    return again


def step(shapes):
    (HERE / "step").mkdir(exist_ok=True)
    for name, s in shapes.items():
        path = HERE / "step" / f"{name}.step"
        cq.exporters.export(cq.Workplane(obj=s), str(path))
        (back,) = cq.importers.importStep(str(path)).solids().vals()
        if not back.isValid() or abs(back.Volume() - s.Volume()) > 0.05:
            raise ValueError((name, "STEP changed", back.Volume(), s.Volume()))


def main():
    shapes = seat.parts()
    meshes = {n: save(Part(n, "carrier", s).mesh(), HERE / f"stl/{n}.stl") for n, s in shapes.items()}
    palm = merged_cad(shapes)
    whole = save(Part(PALM, "frame", palm).mesh(), HERE / f"stl/{PALM}_with_seat.stl")
    twin = merged(meshes)
    apart = (solid(whole) - twin).volume() + (twin - solid(whole)).volume()
    if apart > 25:
        raise ValueError(("CAD and mesh results differ by mm3", apart))
    for name, kind, m in (("thumb_carrier", "carrier", meshes["thumb_carrier"]), (f"{PALM}_with_seat", "frame", whole)):
        save(print_orientation(SimpleNamespace(name=name, kind=kind), m)[0], HERE / f"print/{name}.stl")
    step({**shapes, f"{PALM}_with_seat": step_palm(palm)})
    (HERE / "changes.json").write_text(json.dumps({n: {**c, "stl": f"stl/{n}.stl"} for n, c in OPS.items()}, indent=1) + "\n")
    print({n: round(m.volume) for n, m in meshes.items()}, "palm", round(mesh(PALM).volume), "->", round(whole.volume), "CAD against mesh boolean", round(apart, 1), "mm3")


if __name__ == "__main__":
    main()
