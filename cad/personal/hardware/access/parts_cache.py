"""Split the committed hand_10.step into checked per-part meshes (cache only, git-ignored).

    python -m hardware.access.parts_cache       # from cad/personal, once per new STEP

The audit reads the STEP, not the generator, so it sees what would really be printed.
"""

import hashlib
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ASM = HERE.parent / "assembly"
CACHE = HERE / ".cache"
TOL = 0.01  # mm, chord error of the probe meshes


def digest():
    return hashlib.sha256((ASM / "hand_10.step").read_bytes()).hexdigest()


def tessellate(name):
    """Closed mesh of one part. A few chord settings, since OCC leaves cracks at some of them."""
    import cadquery as cq
    import trimesh as tm

    for tol, angle in ((TOL, 0.15), (0.02, 0.1), (0.012, 0.12), (0.008, 0.1), (0.015, 0.2), (0.005, 0.08)):
        s = cq.Shape.importBrep(str(CACHE / f"{name}.brep"))  # fresh, or the old mesh is reused
        v, f = s.tessellate(tol, angle)
        m = tm.Trimesh([p.toTuple() for p in v], f, process=False)
        for digits in (6, 5, 4):
            w = m.copy()
            w.merge_vertices(digits_vertex=digits)
            w.update_faces(w.nondegenerate_faces())
            w.remove_unreferenced_vertices()
            if w.is_volume:
                np.savez(CACHE / f"{name}.npz", v=w.vertices, f=w.faces, volume=s.Volume(1e-7))
                return name
    # Last resort: the committed print file, put back in the hand frame.
    meta = json.loads((ASM / "hand_10.json").read_text())["parts"][name]
    w = tm.load_mesh(HERE.parents[1] / meta["stl"]).apply_transform(meta["print_to_hand"])
    vol = cq.Shape.importBrep(str(CACHE / f"{name}.brep")).Volume(1e-7)
    if not w.is_volume or abs(w.volume - vol) > 0.001 * vol:
        raise ValueError(name + " has no closed mesh")
    np.savez(CACHE / f"{name}.npz", v=w.vertices, f=w.faces, volume=vol)
    return name + " (print file)"


def build():
    import cadquery as cq

    CACHE.mkdir(exist_ok=True)
    parts = json.loads((ASM / "hand_10.json").read_text())["parts"]
    solids = cq.importers.importStep(str(ASM / "hand_10.step")).solids().vals()
    assert len(solids) == len(parts), (len(solids), len(parts))
    for (name, meta), s in zip(parts.items(), solids):
        off = np.linalg.norm(np.subtract(s.Center().toTuple(), meta["center_mm"]))
        assert off < 0.01 and abs(s.Volume(1e-7) - meta["volume_mm3"]) < 0.1, (name, off)
        s.exportBrep(str(CACHE / f"{name}.brep"))
    with ProcessPoolExecutor(6) as pool:
        done = list(pool.map(tessellate, parts))
    print("from print files:", [d for d in done if "(" in d])
    (CACHE / "source.sha256").write_text(digest())


def ready():
    p = CACHE / "source.sha256"
    return p.exists() and p.read_text() == digest()


if __name__ == "__main__":
    if not ready():
        build()
    print("cache ready", CACHE)
