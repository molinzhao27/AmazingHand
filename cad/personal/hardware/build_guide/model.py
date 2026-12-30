"""Solids, frames and line routes for the drawings. Everything comes from the committed design.

Solids are read from assembly/hand_10.step and moved as rigid bodies. No part is modelled here.
"""

import hashlib
import json
import sys
from functools import lru_cache
from pathlib import Path

import numpy as np
import trimesh as tm

HERE = Path(__file__).resolve().parent
HARDWARE = HERE.parent
sys.path.insert(0, str(HARDWARE.parent))

import cadquery as cq  # noqa: E402

from digits import digit  # noqa: E402
from hardware import cords  # noqa: E402
from hardware.anchors import knot_y  # noqa: E402
from hardware.frames import LINKS, Kinematics  # noqa: E402
from hardware.knuckles import module as knuckle  # noqa: E402
from hardware.thumb import module as thumb  # noqa: E402

STEP = HARDWARE / "assembly/hand_10.step"
DATA = json.loads((HARDWARE / "assembly/hand_10.json").read_text())
PARTS = DATA["parts"]
AUDIT = {r["name"]: r["detail"] for r in json.loads((HARDWARE / "access/audit.json").read_text())["rows"]}
CACHE = HERE / "out"
FINGERS = ("index", "middle", "ring", "little")
DIGITS = (*FINGERS, "thumb")

K = Kinematics()
SPEC = K.specs
DIMS = {n: digit.Dims(s.lengths, s.widths) for n, s in SPEC.items()}
KNUCKLE = {n: knuckle.Geometry(n, SPEC[n]) for n in FINGERS}
JOINT = thumb.frames()[0]  # thumb hinge frame


def digest():
    return hashlib.sha256(STEP.read_bytes()).hexdigest()


@lru_cache(None)
def solids():
    """The 67 STEP solids by name. The file keeps the order of hand_10.json, checked by centre."""
    shapes = cq.importers.importStep(str(STEP)).solids().vals()
    if len(shapes) != len(PARTS):
        raise ValueError("STEP and hand_10.json differ")
    for (name, info), s in zip(PARTS.items(), shapes):
        if np.abs(np.subtract(s.Center().toTuple(), info["center_mm"])).max() > 0.01:
            raise ValueError(name + " is not where hand_10.json puts it")
    return dict(zip(PARTS, shapes))


@lru_cache(None)
def meshes():
    file = CACHE / f"mesh_{digest()[:16]}.npz"
    if not file.exists():
        CACHE.mkdir(exist_ok=True)
        data = {}
        for name, s in solids().items():
            v, f = s.tessellate(0.03, 0.15)
            data[name + ".v"], data[name + ".f"] = np.array([p.toTuple() for p in v]), np.array(f)
        np.savez_compressed(file, **data)
    with np.load(file) as d:
        return {n: tm.Trimesh(d[n + ".v"], d[n + ".f"]) for n in PARTS}


def move(p, T):
    return np.asarray(p, float) @ T[:3, :3].T + T[:3, 3]


def shift(v):
    T = np.eye(4)
    T[:3, 3] = v
    return T


def pose(**changes):
    p = {n: v.copy() for n, v in K.rest.items()}
    for n, v in changes.items():
        p[n] = np.array(v, float)
    return p


# Straight in the hand. The index seat is pitched ten degrees, so its first joint reads 10 there.
STRAIGHT = dict(index=[0, 10, 0, 0], middle=[0, 0, 0, 0], ring=[0, 0, 0, 0], little=[0, 0, 0, 0])


def placed(name, p=None):
    m = meshes()[name].copy()
    if p is not None:
        m.apply_transform(K.transforms(p)[PARTS[name]["bone"]])
    return m


# ------------------------------------------------------------------ lines
@lru_cache(None)
def guides(n):
    """Line paths at rest from the knuckle or thumb generator. Cached, since that rebuilds the CAD."""
    k = hashlib.md5(digest().encode())
    for f in (knuckle, thumb, digit):
        k.update(Path(f.__file__).read_bytes())
    file = CACHE / f"guides_{n}_{k.hexdigest()[:12]}.json"
    if not file.exists():
        CACHE.mkdir(exist_ok=True)
        mod = thumb.build() if n == "thumb" else knuckle.build(n)
        out = {a: np.asarray(b).tolist() for a, b in mod["paths"](0.0).items()}
        if n != "thumb":
            out["return"] = np.asarray(mod["return_path"](0.0)).tolist()
        file.write_text(json.dumps(out))
    return {a: np.array(b) for a, b in json.loads(file.read_text()).items()}


def route(key, p=None):
    """One of the ten lines from the wrist face to its end stop, hand frame."""
    p = p or K.rest
    n, kind = key.split("_")
    heel = np.array(DATA["approach"]["guides"][key]["path_mm"])
    if p[n][0]:
        raise ValueError("The drawings use digits at rest sideways")
    out = [heel[:-1], guides(n)[kind]]
    if kind == "flex":
        out.append(cords.finger_path(K, n, p, K.world(p))[int(n != "thumb"):])
    return np.vstack(out)


def elastic(n, angles):
    """Dorsal cord in the digit frame, (y, z), from the knot in the base to its blind end."""
    d = DIMS[n]
    pts, clamps = [np.array([knot_y(n, d), d.line_r[0]])], []
    T = lambda q, j: _chain(n, angles, j, q)
    for j in range(d.n):
        r = d.line_r[j]
        a = np.array([digit._guide_y(d, j)[0], r])
        b = np.array(digit._turn((r * np.tan(np.radians(digit.DORSAL_SPLIT + 1)), r), angles[j]))
        floor = r - digit.CHANNEL_D / 2 + 0.5
        run = [a]
        ta, tb = np.arctan2(a[1], a[0]), np.arctan2(b[1], b[0])
        chord = abs(a[0] * b[1] - a[1] * b[0]) / np.linalg.norm(b - a)
        if chord < floor:
            s = np.arccos(min(1, floor / np.hypot(*a)))
            e = np.arccos(min(1, floor / np.hypot(*b)))
            run += [floor * np.array([np.cos(t), np.sin(t)]) for t in np.linspace(ta - s, tb + e, 9)]
        run.append(b)
        pts += [T(q, j) for q in run]
        y, z = digit._clamp(d, j)
        q = np.array([y - d.piv[j], z])
        clamps.append(T(np.array(digit._turn(q, angles[j])), j))
        if j == d.n - 1:
            pts.append(T(np.array(digit._turn(q + [2, 0], angles[j])), j))
    return np.array(pts), np.array(clamps)


def _chain(n, angles, j, q):
    """(y, z) about pivot j, in the frame of the part before it, to the digit frame."""
    q = np.asarray(q, float)
    for i in reversed(range(j)):
        q = np.array(digit._turn(q + [SPEC[n].lengths[i], 0], angles[i]))
    return q


def return_cord(n):
    return guides(n)["return"]


def thumb_elastic():
    """The two strands over the thumb hinge, hand frame, from the rear holes to the tail window."""
    out = []
    for s in (-1, 1):
        p = [(s * 1.5, -9, 5.6), (s * 1.5, -5, 5.6), (s * 0.93, 1, 5.62), (s * 0.93, 19.5, 5.62)]
        out.append(move(p, JOINT))
    return out


# ------------------------------------------------------------------ cuts
def section(name, plane, p=None, half=140):
    """Exact cut of one solid. `plane` maps drawing (u, v, 0) to hand mm. Returns [(outer, [holes])]."""
    T = np.asarray(plane, float)
    if p is not None:
        T = np.linalg.inv(K.transforms(p)[PARTS[name]["bone"]]) @ T
    face = cq.Face.makePlane(2 * half, 2 * half, tuple(T[:3, 3]), tuple(T[:3, 2]))
    inv = np.linalg.inv(T)
    out = []
    for f in face.intersect(solids()[name]).Faces():
        out.append((_loop(f.outerWire(), inv), [_loop(w, inv) for w in f.innerWires()]))
    return out


def _loop(wire, inv):
    pts = []
    edges = cq.Wire.assembleEdges(wire.Edges()) if len(wire.Edges()) > 1 else wire
    from OCP.BRepTools import BRepTools_WireExplorer
    from OCP.TopAbs import TopAbs_REVERSED

    ex = BRepTools_WireExplorer(edges.wrapped)
    while ex.More():
        e = cq.Edge(ex.Current())
        n = 2 if e.geomType() == "LINE" else 24
        q = [e.positionAt(t).toTuple() for t in np.linspace(0, 1, n)]
        if ex.Orientation() == TopAbs_REVERSED:
            q = q[::-1]
        if pts and np.linalg.norm(np.subtract(pts[-1], q[0])) > np.linalg.norm(np.subtract(pts[-1], q[-1])):
            q = q[::-1]
        pts += q
        ex.Next()
    return move(pts, inv)[:, :2]


@lru_cache(None)
def cropped(name, frame_key, lo, hi):
    """Mesh of a solid cut to a box in the frame of a digit or of the thumb hinge."""
    T = JOINT if frame_key == "joint" else SPEC[frame_key].frame if frame_key != "hand" else np.eye(4)
    file = CACHE / f"crop_{digest()[:12]}_{hashlib.md5(repr((name, frame_key, lo, hi)).encode()).hexdigest()[:10]}.npz"
    if not file.exists():
        b = cq.Solid.makeBox(*np.subtract(hi, lo), cq.Vector(*lo)).moved(thumb.location(T))
        v, f = solids()[name].intersect(b).tessellate(0.03, 0.15)
        np.savez_compressed(file, v=np.array([p.toTuple() for p in v]), f=np.array(f))
    with np.load(file) as d:
        return tm.Trimesh(d["v"], d["f"])
