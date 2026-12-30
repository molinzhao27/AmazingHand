"""Hand, bottle and motion shared by the pad builder and its checks. Read only.

Code and committed STLs come from this checkout. The large part and skin meshes come
from the build cache: cad/personal/out, or HAND_CACHE when this is a bare worktree.
"""
import json
import os
import sys
import tempfile
from pathlib import Path

import igl
import numpy as np
import trimesh as tm

HERE = Path(__file__).resolve().parent
CAD = HERE.parents[2]
CACHE = Path(os.environ.get("HAND_CACHE", CAD / "out")).resolve()
sys.dont_write_bytecode = True
if str(CAD) not in sys.path:
    sys.path.insert(0, str(CAD))

from hardware import frames  # noqa: E402

frames.BUILD = CACHE / "hardware"
from hardware.cords import routes  # noqa: E402
from hardware.frames import Kinematics  # noqa: E402
from hardware.poses import ROUTES, presets, route  # noqa: E402

BUILD = frames.BUILD
if not (BUILD / "meshes").is_dir():
    raise SystemExit(f"No part cache in {CACHE}. Set HAND_CACHE to a built cad/personal/out")
TARGET = json.loads((HERE.parent / "target.json").read_text())
KIN = Kinematics()
LINES = json.loads((CAD / "hardware/assembly/guide_paths.json").read_text())
for _n, _v in LINES.items():
    _v.update({k: v for k, v in KIN.interfaces[_n].items() if k not in _v})
POSES = presets(KIN)
CACHE_GRIP = Path(tempfile.gettempdir()) / "amazinghand_skin_grip.npz"
GRIP = {n: np.array(v, float) for n, v in TARGET["angles_deg"].items()}


def sd(p, m):
    return igl.signed_distance(np.asarray(p, float), np.asarray(m.vertices, float), np.asarray(m.faces),
                               igl.SIGNED_DISTANCE_TYPE_FAST_WINDING_NUMBER)[0]


def _npz(path):
    with np.load(path) as f:
        return tm.Trimesh(f["v"], f["f"], process=False)


def bodies():
    """{part name: (bone, mesh in assembled rest mm)}. The palm is the committed print."""
    manifest = json.loads((CAD / "hardware/assembly/hand_10.json").read_text())
    out = {}
    for n, p in manifest["parts"].items():
        if n == "palm_10":
            m = tm.load_mesh(CAD / p["stl"]).apply_transform(np.array(p["print_to_hand"]))
            if abs(m.volume - p["volume_mm3"]) > 5:
                raise SystemExit("palm STL does not match hand_10.json")
        else:
            m = _npz(BUILD / "meshes" / f"{n}.npz")
        out[n] = (p["bone"], m)
    return out


# Shapes the palm face is fitted to. The grip shape is not in the cache, see grip_skin.
B_SKINS = ("rest", "straight", "grip")


def skin_for(name):
    if name == "grip":
        f = CACHE_GRIP if CACHE_GRIP.exists() else grip_skin()
        return _npz(f)
    return _npz(BUILD / f"skin_{name}.npz")


def grip_skin():
    """Drape the approved skin over the hand in the bottle pose, 30 s. Kept in the system temp folder."""
    from hardware.cover import cover
    from surface import Skin
    manifest = json.loads((CAD / "hardware/assembly/hand_10.json").read_text())["parts"]
    b = bodies()
    g = cover(KIN, GRIP, [(n, p["group"], p["bone"], b[n][1]) for n, p in manifest.items()],
              Skin.read(KIN.hand, CACHE / "slim.npz"))
    np.savez_compressed(CACHE_GRIP, v=g.vertices, f=g.faces)
    return CACHE_GRIP


def bottle(p):
    """Signed distance from points to the infinite bottle cylinder, positive outside."""
    a = np.array(TARGET["axis_down"])
    a = a / np.linalg.norm(a)
    d = np.asarray(p, float) - TARGET["center_mm"]
    return np.linalg.norm(d - (d @ a)[:, None] * a, axis=1) - TARGET["diameter_mm"] / 2


P = json.loads((HERE / "params.json").read_text())


try:        # the finished assist design, when it is in this checkout or on PYTHONPATH
    from hardware.assist.geometry import Assist
    ASSIST = Assist(KIN)
except ImportError:
    ASSIST = None


def assist_routes(pose):
    """Four knuckle pulls: wrist window, eyelet under each knuckle base, then the first finger link.

    Exact routes come from hardware/assist. Without it, params.json keeps a copy of its fixed points, and the
    last point follows only the finger's spread, not its bend."""
    if ASSIST:
        return {k: np.asarray(v, float) for k, v in ASSIST.routes(pose).items()}
    a, T, w = P["assist"], KIN.transforms(pose), KIN.world(KIN.rest)
    out = {}
    for n, x in a["exit_x"].items():
        b = frames.CARRIER[n]
        end = w[b, :3, 3] - a["mcp_arm"][n] * w[b, :3, 2]
        out[n + "_assist"] = np.array([[x, a["exit_y"], a["exit_z"]], [x, 11.4, a["exit_z"]], *a["eyelet"][n],
                                       tm.transform_points([end], T[b])[0]])
    return out


def motion(steps):
    """Named poses along the four hand motions and into the bottle grip from three starts."""
    from hardware.frames import interpolate
    out = {}
    for r in ROUTES:
        for a, b, t, p in route(POSES, r, steps):
            out[f"{a}>{b} {t:.2f}"] = p
    for a in ("rest", "straight", "clear"):
        for t in np.linspace(0, 1, steps + 1)[1:]:
            out[f"{a}>grip {t:.2f}"] = interpolate(POSES[a], GRIP, t)
    return out


def dense(line, step=0.4, y_max=100):
    q = [a + (b - a) * np.linspace(0, 1, max(2, int(np.linalg.norm(b - a) / step) + 1))[:, None]
         for a, b in zip(line[:-1], line[1:])]
    q = np.concatenate(q)
    return q[q[:, 1] < y_max]


def thin(p, h):
    return p[np.unique(np.round(p / h).astype(int), axis=0, return_index=True)[1]]


def sweep(parts, poses, density=4):
    """Point clouds of everything that moves and of all fourteen line centres, over all poses."""
    s = {n: (b, m.sample(int(m.area * density), seed=1)) for n, (b, m) in parts.items() if b}
    move, line = [], []
    for p in poses.values():
        T = KIN.transforms(p)
        for b, q in s.values():
            q = tm.transform_points(q, T[b])
            move.append(q[(q[:, 1] < 100) & (q[:, 2] > -26)])
        line += [dense(v) for v in {**routes(KIN, LINES, p), **assist_routes(p)}.values()]
    return thin(np.concatenate(move), .4), thin(np.concatenate(line), .3)
