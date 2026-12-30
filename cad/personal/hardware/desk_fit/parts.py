"""Builds every remote bench part from the live CAD sources in the rack frame (mm, z = 0 on the board).

No GLB or STEP is read, so a stale export cannot hide a clash. A part is keyed (unit, name). Pairs inside one unit are
validated by that unit's own checks and are skipped in fit.py.
"""

import cadquery as cq
import manifold3d as m3
import numpy as np
import trimesh as tm

from ..bench import bench as W
from ..desk import rack as K
from ..layout import board as B
from ..layout import paths as P
from ..layout import scene as C
from ..release import release as R
from ..relief import relief as G
from ..splay import module as S

LANES = dict(zip(P.keys, (float(v) for v in P.x)))
TOP = P.plate_top


def solid(mesh):
    """Mesh, possibly several overlapping closed pieces, to one manifold."""
    out = m3.Manifold()
    for q in mesh.split(only_watertight=False) if mesh.body_count > 1 else [mesh]:
        q = m3.Manifold(m3.Mesh(np.asarray(q.vertices, np.float32), np.asarray(q.faces, np.uint32)))
        if q.status() != m3.Error.NoError or q.volume() <= 0:
            raise ValueError(f"bad mesh {q.status()} {q.volume()}")
        out += q
    return out


def mesh(shape, at=(0, 0, 0)):
    shape = shape.val() if isinstance(shape, cq.Workplane) else shape
    v, f = shape.tessellate(0.02, 0.15)
    out = tm.Trimesh([p.toTuple() for p in v], f, process=False)
    out.merge_vertices(digits_vertex=5)
    out.update_faces(out.nondegenerate_faces())
    return out.apply_translation(at)


# ---------------------------------------------------------------- one job per unit, each run in its own process
def rack(kind):
    side, first = (-1, 1) if kind == "flex" else (1, 6)
    return {("rack", f"{kind}:{n}"): mesh(w, (side * K.MODULE_X, 0, 0)) for n, w, _ in
            K.module_parts(kind, first=first, names=K.PORTS[first - 1:first + 4])}


def tray(_):
    return {("rack", n): mesh(w) for n, w in (("tray", K.tray()), ("tray_bolts", K.tray_bolts()), ("bus_adapter", K.adapter()))}


def fixtures(_):
    """Board, shelf, pillars, combs, feet and fasteners exactly as layout/scene.py draws them, each its own unit."""
    return {(n, n): m for n, _, m in C.fixtures()}


def coupler(_):
    """One coupler in its own frame, joined at the 0 mark, with the gang release's lid."""
    return {("coupler", n): mesh(s) for n, s in G.coupler().items()}


def spring(_):
    """One spread module in its own frame, cage 2 mm off the front wall, gap closed."""
    return {("spring", n): mesh(s) for n, s in S.assembly().items()}


def relief(_):
    out = {("relief", n): mesh(s, (0, 0, TOP)) for n, s in {**G.fixed(), **G.moving()}.items()}
    for x in (-G.PILLAR_X, G.PILLAR_X):  # M4x70 through rail foot, shelf, pillar and board
        for y in (G.REAR_Y, G.FRONT_Y):
            out[("relief", f"m4x70_{x:.0f}_{y:.0f}")] = C.rod([x, y, TOP + 5 - 70], [x, y, TOP + 5], 1.95, 32)
    return out


def stand(_):
    at = (0, P.y_wrist, P.axis)
    parts = dict(adapter=W.adapter(), cap_little=W.cap(), cap_thumb=W.turned(W.cap(), 180), upright=W.upright(), base=W.base())
    return {("stand", n): mesh(s, at) for n, s in parts.items()}


JOBS = [(rack, "flex"), (rack, "side"), (tray, 0), (fixtures, 0), (coupler, 0), (spring, 0), (relief, 0), (stand, 0)]


def build(pool):
    """Meshes by (unit, name). fit.py turns them into solids in each of its processes."""
    out = {}
    for job in [pool.submit(f, a) for f, a in JOBS]:
        out |= job.result()
    return out


def sheaths(r):
    """The ten routed tubes between the coupler faces and the wrist adapter."""
    y = np.r_[P.y1, np.linspace(P.y1 + 0.5, P.y2 - 0.5, 160), P.y2]
    return {c: solid(C.tube(q, r, 24)) for c, q in zip(P.keys, P.paths(y, P.lift))}


def rod(a, b, d, n=48):
    """Cylinder, circumscribed so that facets never make a tool or line thinner than stated."""
    return solid(C.rod(np.asarray(a, float), np.asarray(b, float), d / 2 / np.cos(np.pi / n), n))
