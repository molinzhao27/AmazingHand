"""Existing hand for the seat checks. Reads the committed manifest, poses and lines, and the mesh
cache of hardware.build. A fresh worktree has no cache, so the main checkout's is used read-only.
Set HAND_OUT to point somewhere else.
"""

import json
import os
import subprocess
from functools import cache
from pathlib import Path

import igl
import numpy as np
import trimesh as tm

from hardware.frames import ASM, Kinematics
from hardware.poses import presets
from hardware.thumb import module as M
from rig import HERE, NAMES

TARGET = json.loads((HERE / "hardware/grip/target.json").read_text())
PARTS = json.loads((ASM / "hand_10.json").read_text())["parts"]


@cache
def out():
    tries = [Path(p) for p in [os.environ.get("HAND_OUT")] if p] + [HERE / "out"]
    git = subprocess.run(["git", "rev-parse", "--path-format=absolute", "--git-common-dir"], cwd=HERE, capture_output=True, text=True)
    if git.returncode == 0:
        tries.append(Path(git.stdout.strip()).parent / "cad/personal/out")
    for p in tries:
        if (p / "hardware/meshes/palm_10.npz").exists():
            return p
    raise FileNotFoundError("No mesh cache. Run python -m hardware.build or set HAND_OUT")


@cache
def mesh(name):
    with np.load(out() / f"hardware/meshes/{name}.npz") as f:
        m = tm.Trimesh(f["v"], f["f"], process=False)
    if abs(m.volume - PARTS[name]["volume_mm3"]) > max(0.5, 2e-3 * m.volume):
        raise ValueError(f"Cached {name} does not match the committed manifest")
    return m


@cache
def hand():
    h = Kinematics()
    guides = json.loads((ASM / "guide_paths.json").read_text())
    lines = {n: {**h.interfaces[n], **guides[n]} for n in NAMES}
    poses = presets(h)
    poses["body"] = {n: np.array(v, float) for n, v in TARGET["angles_deg"].items()}
    return h, lines, poses


def shape(name, folder=Path(__file__).resolve().parent / "stl"):
    """A delivered part, in the rest frame."""
    return tm.load_mesh(folder / f"{name}.stl")


def signed(points, m):
    """Negative inside."""
    return igl.signed_distance(np.atleast_2d(points), m.vertices, m.faces)[0]


def grip_contacts():
    """Nearest point of each thumb link to the bottle and its push, joint frame at 36 deg."""
    h, _, poses = hand()
    T, back = h.transforms(poses["body"]), np.linalg.inv(M.frames()[0])
    c, a = np.array(TARGET["center_mm"]), np.array(TARGET["axis_down"])
    out_ = {}
    for n in ("thumb_proximal", "thumb_distal"):
        v = tm.transform_points(mesh(n).vertices, T[PARTS[n]["bone"]])
        r = v - c - np.outer((v - c) @ a, a)
        i = np.linalg.norm(r, axis=1).argmin()
        out_[n] = {"at": tm.transform_points(v[i : i + 1], back)[0], "push": back[:3, :3] @ r[i] / np.linalg.norm(r[i]),
                   "bottle_axis": back[:3, :3] @ a, "gap_mm": float(np.linalg.norm(r[i]) - TARGET["diameter_mm"] / 2)}
    return out_
