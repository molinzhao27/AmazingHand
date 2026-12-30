"""Geometry probes shared by audit.py. Hand frame, mm. Meshes come from the committed STEP."""

import json
import subprocess
import sys
from functools import lru_cache

import manifold3d as mf
import numpy as np

from hardware.frames import CARRIER, LINKS, Kinematics
from hardware.knuckles import module as kn
from hardware.thumb import module as th
from mechanism import dimensions

from .parts_cache import ASM, CACHE, ready

if not ready():  # own process: its worker pool must not re-import this module
    subprocess.run([sys.executable, "-m", "hardware.access.parts_cache"], check=True, timeout=300)
META = json.loads((ASM / "hand_10.json").read_text())["parts"]
FINGERS = ("index", "middle", "ring", "little")
DIGITS = (*FINGERS, "thumb")
K = Kinematics()
D = dimensions()
J = th.frames()[0]
G = {n: kn.Geometry(n, D[n]) for n in FINGERS}
EPS = 0.02  # mm3, below this an intersection is mesh noise


@lru_cache(None)
def solid(name):
    with np.load(CACHE / f"{name}.npz") as f:
        m = mf.Manifold(mf.Mesh(f["v"].astype(np.float32), f["f"].astype(np.uint32)))
        vol = float(f["volume"])
    assert abs(m.volume() - vol) < max(0.2, 0.006 * vol), (name, m.volume(), vol, m.status())
    return m


def move(m, T):
    return m.transform(np.asarray(T, float)[:3, :])


def owned(n):
    """Everything that belongs to one digit."""
    return [p for p in META if p.startswith(n + "_")]


def finger(n):
    """The finger as built on the bench: base, links, dowels, link screws."""
    return [f"{n}_base", *bench_links(n)]


def bench_links(n):
    return [p for p in owned(n) if "_link_" in p or META[p]["group"] in ("link", "pin")]


@lru_cache(None)
def _pose(key):
    return K.transforms(dict(key))


def placed(name, pose=None):
    if pose is None:
        return solid(name)
    key = tuple((n, tuple(map(float, pose[n]))) for n in DIGITS)
    T = _pose(key)
    return move(solid(name), T[META[name]["bone"]])


def tool(p, u, r, length, back=0.0, sides=48):
    """Round tool from p along u."""
    u = np.asarray(u, float) / np.linalg.norm(u)
    a = np.linalg.svd(u[None])[2][1:]
    if np.dot(np.cross(a[0], a[1]), u) < 0:
        a = a[::-1]
    T = np.eye(4)
    T[:3, :3] = np.column_stack([a[0], a[1], u])
    T[:3, 3] = np.asarray(p, float) - back * u
    return move(mf.Manifold.cylinder(length + back, r, r, sides), T)


def hits(probe, names, pose=None):
    out = {}
    for n in names:
        x = probe ^ placed(n, pose)
        if x.volume() > EPS:
            out[n] = x
    return out


def reach(p, u, r, length, names, pose=None):
    """[(distance along u at the first contact, part, overlap mm3, point)], nearest first."""
    u = np.asarray(u, float) / np.linalg.norm(u)
    rows = []
    for n, x in hits(tool(p, u, r, length), names, pose).items():
        v = np.asarray(x.to_mesh().vert_properties)[:, :3]
        s = (v - p) @ u
        rows.append((round(float(s.min()), 2), n, round(x.volume(), 2), v[s.argmin()].round(1).tolist()))
    return sorted(rows)


def slide(moving, u, dist, fixed, step=0.5, pose=None, turn=None):
    """Withdraw `moving` along u; the reverse is the insertion. Worst overlap per obstacle."""
    u = np.asarray(u, float) / np.linalg.norm(u)
    F = {n: placed(n, pose) for n in fixed}
    worst = {}
    for s in np.arange(0, dist + 1e-9, step):
        for m in moving:
            a = placed(m, pose)
            if turn is not None:
                a = move(a, turn)
            a = a.translate(tuple(s * u))
            ba = np.array(a.bounding_box())
            for n, b in F.items():
                bb = np.array(b.bounding_box())
                if (ba[:3] > bb[3:]).any() or (bb[:3] > ba[3:]).any():
                    continue
                x = a ^ b
                v = x.volume()
                if v > EPS and v > worst.get((m, n), (0,))[0]:
                    c = np.asarray(x.to_mesh().vert_properties)[:, :3].mean(0)
                    worst[m, n] = (round(v, 2), round(float(s), 2), c.round(1).tolist())
    return worst


def rest():
    return {n: np.array(v, float) for n, v in K.rest.items()}


def world(n, uvz):
    """Knuckle (u, v, z) to hand frame."""
    g = G[n]
    p = np.array([g.s * uvz[0], uvz[1] - g.P, uvz[2]])
    return D[n].frame[:3, :3] @ p + D[n].frame[:3, 3]


def axis(n, k):
    return D[n].frame[:3, k]


def link_frame(n, j, pose=None):
    return K.world(pose or K.rest)[LINKS[n][j]]


def center(name):
    return np.array(META[name]["center_mm"])
