"""Two small PETG trials cut from the finished ten-line palm. Run from cad/personal:

    python -m hardware.trials.trials        # about 10 s: STL, STEP and manifest.json

index_knuckle_foot  the palm's own index clevis and strut above y = CUT, on a clamp foot
thumb_heel          the palm's own heel corner with five ports and the thumb fork

Both keep the palm's coordinates and its print direction (wrist end on the bed, hand +Y up).
Everything above the cut is the palm solid from hand_10.step. Nothing in the joint is redrawn.
"""

import hashlib
import json
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh as tm

from hardware.frames import ASM, write
from hardware.knuckles.module import build as knuckle
from palm import box, rod
from rig import HERE

DEST = Path(__file__).resolve().parent
CUT = 60.0  # palm material above this height is untouched
FOOT_T = 5.0
FOOT_X, FOOT_Z = (-55.0, 3.0), (-13.5, 22.0)  # clear of both clamps beside the knuckle
EDGE_Z = -2.2  # desk edge: the lines leave the foot on the palm side of this groove
COLLAR = 5.0  # height of the flared strut root; it ends below the line entries at y = 70
LINE_D = 2.6  # same free bore as the palm's ports
HEEL_X, HEEL_Y = -14.4, 29.0

V = cq.Vector


def palm():
    asm = cq.Assembly.importStep(str(ASM / "hand_10.step"))
    child = next(c for c in asm.children if c.name == "palm_10")
    return child.obj.moved(child.loc).Solids()[0]


def approaches():
    guides = json.loads((ASM / "hand_10.json").read_text())["approach"]["guides"]
    return {k: np.array(g["path_mm"]) for k, g in guides.items()}


def single(shape):
    shape = shape.clean()
    if len(shape.Solids()) != 1 or not shape.isValid():
        raise ValueError(f"expected one valid solid, got {len(shape.Solids())}")
    return shape.Solids()[0]


def knuckle_crop(whole):
    """The strut and clevis above the cut, without the neighbouring middle knuckle."""
    # The stiff palm now links the two rails with a transverse rib.
    # Split that rib halfway between the index and middle clevis edges
    # (-17.48 and -14.27) before looking for the connected index part.
    inner, outer = -15.9, -58.
    cut = whole.intersect(box((inner+outer)/2, CUT + 20, 0, inner-outer, 40, 60))
    return max(cut.Solids(), key=lambda s: -s.Center().x)


def foot_lines(k):
    """Axes through the foot: the two pulls as in the palm, the cord tail straight on from its clamp."""
    runs = approaches()
    out = {n: runs["index_" + n][1:] for n in ("flex", "side")}
    a, b = k["return_path"](0.0)[:2]
    out["return"] = np.array([a - (b - a) / np.linalg.norm(b - a) * 40, a])
    return out


def section(shape, y):
    """x and z limits of a solid just above the height y."""
    b = shape.intersect(box(0, y + 0.01, 0, 200, 0.02, 200)).BoundingBox()
    return (b.xmin, b.xmax), (b.zmin, b.zmax)


def octagon(x, z, y, grow, c):
    (x0, x1), (z0, z1) = x, z
    dx, low, high = grow
    x0, x1, z0, z1 = x0 - dx, x1 + dx, z0 - low, z1 + high
    pts = [(x0 + c, z0), (x1 - c, z0), (x1, z0 + c), (x1, z1 - c), (x1 - c, z1), (x0 + c, z1), (x0, z1 - c), (x0, z0 + c)]
    return cq.Wire.makePolygon([V(u, y, v) for u, v in pts], close=True)


def index_foot(whole):
    top = knuckle_crop(whole)
    x, z = FOOT_X, FOOT_Z
    plate = box(sum(x) / 2, CUT - FOOT_T / 2 + 0.005, sum(z) / 2, x[1] - x[0], FOOT_T + 0.01, z[1] - z[0])
    plate = cq.Workplane(obj=plate).edges("|Y").fillet(5).val()
    # The strut loses the length that braced it in the palm, so its root flares into the foot.
    collar = cq.Solid.makeLoft([octagon(*section(top, CUT), CUT - 0.5, (3.0, 1.2, 4.0), 1.9),
                                octagon(*section(top, CUT + COLLAR), CUT + COLLAR, (0, 0, 0), 1.6)], True)
    tools = []
    for a, b in foot_lines(knuckle("index")).values():
        d = (b - a) / (b - a)[1]
        lo, hi = (a + d * (y - a[1]) for y in (CUT - FOOT_T - 1, CUT + COLLAR + 0.5))
        tools.append(rod(lo, hi, LINE_D))
        for y, r0, r1 in ((CUT - FOOT_T, 2.1, 1.3), (CUT - 0.8, 1.3, 2.1)):  # 45 degree mouths
            p = a + d * (y - a[1])
            tools.append(cq.Solid.makeCone(r0, r1, 0.8, V(*p), V(0, 1, 0)))
    groove = box(sum(x) / 2, CUT, EDGE_Z, x[1] - x[0] + 2, 0.8, 0.8)
    neighbours = collar.fuse(top)
    base = plate.cut(groove.cut(neighbours)).fuse(collar).cut(*tools)
    return single(base.fuse(top))


def thumb_heel(whole):
    piece = whole.intersect(box(HEEL_X - 50, HEEL_Y / 2, 0, 100, HEEL_Y, 100))
    return single(max(piece.Solids(), key=lambda s: s.Volume()))


def bed(shape):
    """Turn exactly as build.print_orientation turns the palm, then centre. Returns mesh and inverse."""
    vs, fs = shape.tessellate(0.02, 0.1)
    m = tm.Trimesh([v.toTuple() for v in vs], fs)
    m.merge_vertices()
    m.update_faces(m.nondegenerate_faces())
    t = tm.transformations.rotation_matrix(np.pi / 2, [1, 0, 0])
    b = m.copy().apply_transform(t).bounds
    t[:3, 3] = -np.r_[b.mean(0)[:2], b[0, 2]]
    m.apply_transform(t)
    if not m.is_volume or m.body_count != 1:
        raise ValueError("open or split mesh")
    return m, np.linalg.inv(t)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()[:16]


REUSED = {
    "index_splay_base": ("hardware/assembly/stl/index_splay_base.stl", "knuckle"),
    **{f"index_{k}": (f"hardware/assembly/stl/index_{k}.stl", "finger") for k in ("proximal", "middle", "distal")},
    "thumb_carrier": ("hardware/assembly/stl/thumb_carrier.stl", "thumb_carrier"),
}


def main():
    (DEST / "stl").mkdir(parents=True, exist_ok=True)
    whole = palm()
    parts = {"index_knuckle_foot": index_foot(whole), "thumb_heel": thumb_heel(whole)}
    asm, new = cq.Assembly(name="trials"), {}
    for name, shape in parts.items():
        mesh, back = bed(shape)
        path = DEST / "stl" / f"{name}.stl"
        mesh.export(path)
        asm.add(shape, name=name)
        new[name] = {"stl": path.relative_to(HERE).as_posix(), "sha256_16": digest(path),
                     "plate": "knuckle" if name.startswith("index") else "thumb_heel",
                     "volume_mm3": round(shape.Volume(), 1), "bed_size_mm": mesh.extents.round(2),
                     "print_to_hand": back}
    asm.export(str(DEST / "trials.step"))
    write(DEST / "manifest.json", {
        "units": "mm", "status": "CAD only, nothing printed",
        "frame": "hand: origin at the wrist, +Y to the fingers, +Z back of the hand, +X little finger",
        "palm_source": {"file": "hardware/assembly/hand_10.step", "sha256_16": digest(ASM / "hand_10.step")},
        "new_parts": new,
        "reused_parts": {n: {"stl": p, "sha256_16": digest(HERE / p), "plate": g} for n, (p, g) in REUSED.items()},
    })
    for n, p in new.items():
        print(n, p["volume_mm3"], p["bed_size_mm"])


if __name__ == "__main__":
    main()
