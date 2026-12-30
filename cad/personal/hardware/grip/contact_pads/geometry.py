"""Shared geometry for the fourteen finger contact pads. Millimetres, degrees.

Pad frame, one per link, fixed to the bone: v runs from the link's own hinge to the fingertip, n points
out of the face that meets the bottle, u runs across it. Right-handed: seen from the glove side with the tip up, u is to the right. Fingers: u = -X, n = -Z (palm side).
Thumb: u = -Z, n = +X, because the bottle meets the thumb on its side, not on its pad.
"""
import json
import os
import sys
from pathlib import Path

import igl
import numpy as np
import trimesh as tm

HERE = Path(__file__).resolve().parent
CAD = HERE.parents[2]
sys.path.insert(0, str(CAD))
from hardware.frames import Kinematics
from hardware.poses import presets


def _cache():
    """Built meshes are not in git. A worktree borrows them, read only, from the main checkout."""
    for p in (os.environ.get("HAND_CACHE"), CAD / "out", "/Users/molin/AmazingHand/cad/personal/out"):
        if p and (Path(p) / "hardware/skin_rest.npz").exists():
            return Path(p)
    raise SystemExit("Set HAND_CACHE to the folder holding slim.npz and hardware/skin_*.npz (see hardware/REBUILD.md)")


CACHE = _cache()
KIN = Kinematics()
TARGET = json.loads((HERE.parent / "target.json").read_text())
POSES = {k: {n: np.asarray(a, float) for n, a in v.items()}
         for k, v in (presets(KIN) | {"bottle": TARGET["angles_deg"]}).items()}
CENTER = np.array(TARGET["center_mm"], float)
AXIS = np.array(TARGET["axis_down"]) / np.linalg.norm(TARGET["axis_down"])
RADIUS = TARGET["diameter_mm"] / 2
FILM = 0.12   # glove film
TAPE = 0.10   # double-sided tissue tape under the pad

# bone: name, contact point given for the bottle pose (hand frame)
CONTACT = {
    1: ("index_proximal", (-29.8, 116.9, -19.8)), 2: ("index_middle", (-33.1, 134.2, -33.2)),
    3: ("index_distal", (-33.8, 139.4, -48.9)), 4: ("middle_proximal", (-6.4, 115.4, -22.6)),
    5: ("middle_middle", (-7.6, 130.8, -45.7)), 6: ("middle_distal", (-8.0, 130.3, -57.0)),
    7: ("ring_proximal", (15.1, 113.4, -26.0)), 8: ("ring_middle", (14.1, 123.0, -41.1)),
    9: ("ring_distal", (13.1, 123.4, -57.3)), 10: ("little_proximal", (36.1, 105.9, -25.0)),
    11: ("little_middle", (35.4, 111.3, -30.6)), 12: ("little_distal", (34.0, 117.3, -43.8)),
    14: ("thumb_proximal", (-25.2, 72.4, -65.7)), 15: ("thumb_distal", (-20.2, 75.1, -70.9))}


def face(b):
    """Columns u, v, n in the bone frame."""
    return np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]], float) if b > 12 else np.diag([-1.0, 1, -1])


def to_pad(p, b, world):
    return (np.asarray(p) - world[b][:3, 3]) @ world[b][:3, :3] @ face(b)


def from_pad(p, b, world):
    return np.asarray(p) @ (world[b][:3, :3] @ face(b)).T + world[b][:3, 3]


def rigid():
    """Rigid parts by name: (bone, mesh at rest in the hand frame)."""
    manifest = json.loads((CAD / "hardware/assembly/hand_10.json").read_text())["parts"]
    out = {}
    for n, p in manifest.items():
        with np.load(CACHE / f"hardware/meshes/{n}.npz") as f:
            out[n] = (p["bone"], tm.Trimesh(f["v"], f["f"], process=False))
    return out


def skin(pose):
    """The approved outer shape. The bottle pose has no saved skin, so it is blended from the rest one."""
    with np.load(CACHE / f"hardware/skin_{'rest' if pose == 'bottle' else pose}.npz") as f:
        v, tri = f["v"], f["f"]
    if pose == "bottle":
        with np.load(CACHE / "slim.npz") as f:
            w = f["weights"]
        t = KIN.transforms(POSES[pose])
        t = np.concatenate([np.eye(4)[None], t[1:16]])
        v = np.einsum("vb,bij,vj->vi", w, t[:, :3], np.c_[v, np.ones(len(v))])
    return v, tri


def first_hit(v, tri, grid, above, top=30.0, low=True):
    """Height n where lines along n at each (u, v) cross the mesh: lowest above `above`, or highest if low is False."""
    t = v[tri]
    lo, hi = t.min(1), t.max(1)
    a, b = grid.min(0), grid.max(0)
    t = t[(hi[:, 2] > above) & (lo[:, 2] < top) & np.all((hi[:, :2] > a - 1e-6) & (lo[:, :2] < b + 1e-6), axis=1)]
    p, q, r = t[:, 0], t[:, 1], t[:, 2]
    den = (q[:, 1] - r[:, 1]) * (p[:, 0] - r[:, 0]) + (r[:, 0] - q[:, 0]) * (p[:, 1] - r[:, 1])
    ok = np.abs(den) > 1e-12
    p, q, r, den = p[ok], q[ok], r[ok], den[ok]
    out = np.full(len(grid), np.nan)
    for i, (x, y) in enumerate(grid + [1.3e-5, 1.7e-5]):
        l1 = ((q[:, 1] - r[:, 1]) * (x - r[:, 0]) + (r[:, 0] - q[:, 0]) * (y - r[:, 1])) / den
        l2 = ((r[:, 1] - p[:, 1]) * (x - r[:, 0]) + (p[:, 0] - r[:, 0]) * (y - r[:, 1])) / den
        k = (l1 >= 0) & (l2 >= 0) & (l1 + l2 <= 1)
        z = (l1 * p[:, 2] + l2 * q[:, 2] + (1 - l1 - l2) * r[:, 2])[k]
        z = z[z > above]
        if len(z):
            out[i] = z.min() if low else z.max()
    return out


def bottle_height(b, grid):
    """Height n of the 65 mm cylinder over the pad frame in the bottle pose, and cos(angle) between n and its normal."""
    w = KIN.world(POSES["bottle"])
    o = from_pad(np.c_[grid, np.zeros(len(grid))], b, w) - CENTER
    d = w[b][:3, :3] @ face(b)[:, 2]
    dp, op = d - (d @ AXIS) * AXIS, o - np.outer(o @ AXIS, AXIS)
    a, bb, c = dp @ dp, 2 * op @ dp, (op**2).sum(1) - RADIUS**2
    disc = bb**2 - 4 * a * c
    h = np.where(disc > 0, (-bb - np.sqrt(np.maximum(disc, 0))) / (2 * a), np.nan)
    x = op + h[:, None] * dp
    return h, -(x @ dp) / RADIUS


def signed(p, m):
    return igl.signed_distance(np.asarray(p, float), np.asarray(m.vertices, float), np.asarray(m.faces),
                               igl.SIGNED_DISTANCE_TYPE_FAST_WINDING_NUMBER)[0]


def plain(v):
    if isinstance(v, dict):
        return {str(k): plain(x) for k, x in v.items()}
    if isinstance(v, (list, tuple, np.ndarray)):
        return [plain(x) for x in v]
    if isinstance(v, (bool, np.bool_)):
        return bool(v)
    return round(float(v), 3) if isinstance(v, (float, np.floating)) else int(v) if isinstance(v, np.integer) else v
