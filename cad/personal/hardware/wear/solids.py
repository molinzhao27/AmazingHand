"""Meshes and clearance queries on the committed STEP, not on the CAD cache."""

import hashlib
import json
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache

import cadquery as cq
import igl
import numpy as np
import trimesh as tm

from hardware.frames import ASM, BUILD
from mechanism import dimensions
from rig import apply

REPAIRED = set()


@lru_cache(maxsize=None)
def step_parts():
    """name -> (row of Kinematics.transforms, solid) in the hand frame at rest."""
    info = json.loads((ASM / "hand_10.json").read_text())["parts"]
    solids = cq.importers.importStep(str(ASM / "hand_10.step")).solids().vals()
    if len(solids) != len(info):
        raise ValueError("STEP and manifest differ")
    for (name, m), s in zip(info.items(), solids, strict=True):
        if np.linalg.norm(np.subtract(s.Center().toTuple(), m["center_mm"])) > 0.01:
            raise ValueError(f"{name} is out of order in the STEP")
    return {n: (m["bone"], s) for (n, m), s in zip(info.items(), solids)}


def mesh(name, shape):
    """Same tessellation and vertex merge as the hand's own exports.

    ring_base does not mesh after its STEP round trip: the sphere at the bend line's
    entry loses a trim. A meridian through the finger's centre plane restores it.
    """
    from build_hand import Part

    try:
        return Part(name, "", shape).mesh()
    except ValueError:
        frame = dimensions()[name.split("_")[0]].frame
        plane = cq.Face.makePlane(300, 300, tuple(frame[:3, 3]), tuple(frame[:3, 0]))
        halves = shape.split(plane).Solids()
        whole = halves[0].fuse(*halves[1:]).Solids()
        if len(whole) != 1:
            raise
        REPAIRED.add(name)
        return Part(name, "", whole[0]).mesh()


def _build(name):
    bone, shape = step_parts()[name]
    m = mesh(name, shape)
    return name, bone, m.vertices, m.faces, name in REPAIRED


def cached_meshes(names, jobs=6):
    """Meshes of STEP parts, kept in out/ under the hash of the STEP file."""
    tag = hashlib.sha256((ASM / "hand_10.step").read_bytes()).hexdigest()[:12]
    folder = BUILD / "wear" / tag
    folder.mkdir(parents=True, exist_ok=True)
    missing = [n for n in names if not (folder / f"{n}.npz").exists()]
    if missing:
        with ProcessPoolExecutor(min(jobs, len(missing))) as pool:
            for n, bone, v, f, fixed in pool.map(_build, missing):
                np.savez_compressed(folder / f"{n}.npz", v=v, f=f, bone=bone, fixed=fixed)
    out = {}
    for n in names:
        with np.load(folder / f"{n}.npz") as z:
            out[n] = int(z["bone"]), tm.Trimesh(z["v"], z["f"], process=False)
            if z["fixed"]:
                REPAIRED.add(n)
    return out


class Clearance:
    """Distance from points on a line to the surfaces of a set of parts, by pose.

    Unsigned. A line that starts in air cannot enter a solid without a sample near zero.
    """

    def __init__(self, names):
        self.parts = {}
        for n, (b, m) in cached_meshes(names).items():
            tree = igl.AABB()
            tree.init(m.vertices, m.faces)
            self.parts[n] = b, m, tree

    def __call__(self, points, T):
        best = np.full(len(points), np.inf)
        who = np.full(len(points), "", dtype=object)
        for n, (b, m, tree) in self.parts.items():
            q = apply(np.linalg.inv(T[b]), points)
            near = np.all((q > m.bounds[0] - 1.5) & (q < m.bounds[1] + 1.5), axis=1)
            if not near.any():
                continue
            d = np.sqrt(tree.squared_distance(m.vertices, m.faces, q[near])[0])
            ids = np.flatnonzero(near)
            better = d < best[ids]
            best[ids[better]] = d[better]
            who[ids[better]] = n
        return best, who
