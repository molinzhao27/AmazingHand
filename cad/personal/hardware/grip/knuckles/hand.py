"""The current hand with changes.json applied, for the checks here. Reads the build cache, never writes it.

HAND_OUT names the cache when it is not cad/personal/out.
"""

import json
import os
from functools import lru_cache
from pathlib import Path

import manifold3d as mf
import numpy as np
import trimesh as tm

HERE = Path(__file__).resolve().parent
PERSONAL = HERE.parents[2]
OUT = Path(os.environ.get("HAND_OUT", PERSONAL / "out"))
CHANGES = json.loads((HERE / "changes.json").read_text())
GRIP = json.loads((HERE.parent / "target.json").read_text())
FINGERS = ("index", "middle", "ring", "little")


def manifold(m):
    s = mf.Manifold(mf.Mesh64(np.array(m.vertices, float), np.array(m.faces, np.uint64)))
    if s.status() != mf.Error.NoError:
        raise ValueError(s.status())
    return s


def mesh(s):
    m = s.to_mesh64()
    return tm.Trimesh(m.vert_properties[:, :3], m.tri_verts, process=False)


@lru_cache(maxsize=None)
def original():
    """name -> (group, bone, mesh), each checked against the committed manifest."""
    parts = json.loads((PERSONAL / "hardware/assembly/hand_10.json").read_text())["parts"]
    out = {}
    for name, p in parts.items():
        with np.load(OUT / "hardware/meshes" / f"{name}.npz") as f:
            m = tm.Trimesh(f["v"], f["f"], process=False)
        if abs(m.volume - p["volume_mm3"]) > max(0.05, 2e-3 * p["volume_mm3"]):
            raise ValueError(f"cached {name} is not the committed part")
        out[name] = p["group"], p["bone"], m
    return out


@lru_cache(maxsize=None)
def modified():
    out = dict(original())
    ops = {"union": {}, "subtract": {}}
    for name, c in CHANGES.items():
        m = tm.load_mesh(HERE / c["stl"])
        if not m.is_volume or m.body_count != 1:
            raise ValueError(f"{name} is not one watertight body")
        if c["op"] == "replace":
            group, bone, _ = out[name]
            if bone != c["bone"]:
                raise ValueError(f"{name} bone")
            out[name] = group, bone, m
        elif c["op"] == "add":
            if name in out:
                raise ValueError(f"{name} already exists")
            out[name] = "steel", c["bone"], m
        else:
            ops[c["op"]].setdefault(c["target"], []).append(manifold(m))
    for target in sorted({*ops["union"], *ops["subtract"]}):
        group, bone, m = out[target]
        s = mf.Manifold.batch_boolean([manifold(m), *ops["union"].get(target, [])], mf.OpType.Add)
        for cut in ops["subtract"].get(target, []):
            s = s - cut
        out[target] = group, bone, mesh(s)
    return out


def target_pose():
    return {n: np.array(a, float) for n, a in GRIP["angles_deg"].items()}


def cached():
    """Point the shared modules at OUT."""
    from hardware import build, frames, parts

    frames.BUILD, build.MODELS, parts.CACHE = OUT / "hardware", OUT / "hardware/meshes", OUT / "hardware/parts"
    return parts.load_interfaces()


def world_z(n):
    from .design import frame

    return frame(n)[:3, 2]


def driver(n, radius, length, screw, start=0.05):
    """Cylinder on the lock screw's axis, from `start` mm above its head toward the back of the hand."""
    from hardware.knuckles.check import rod

    from . import design as ds

    z, u = world_z(n), ds.lock_uv(n)
    head = ds.world(n, *u, ds.geometry(n).R - ds.DEPTH + ds.SCREW_L)
    return rod(head + z * start, head + z * length, 2 * radius)
