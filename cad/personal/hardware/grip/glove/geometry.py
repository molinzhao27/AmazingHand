"""Read the released hand and measure it the way a thin tight film would touch it.

Nothing here writes outside this folder. The released part meshes come from the read-only build cache:
    --cache DIR, or GLOVE_CACHE, or cad/personal/out, or the main checkout beside this worktree.
Hand frame, mm: X to the little finger, Y to the fingertips, Z to the back, wrist face at Y = 0.
"""
import twocores  # noqa: F401  isort: skip
import hashlib
import json
import os
import subprocess
import sys
from functools import lru_cache
from pathlib import Path

import numpy as np
import trimesh as tm
from scipy.spatial import ConvexHull

HERE = Path(__file__).resolve().parent
CAD = HERE.parents[2]
sys.path.insert(0, str(CAD))
sys.dont_write_bytecode = True
from hardware import parts as _parts  # noqa: E402
from hardware.cords import routes  # noqa: E402
from hardware.frames import CARRIER, JOINT_LIMITS, LINKS, Kinematics  # noqa: E402
from hardware.poses import ROUTES, presets, route  # noqa: E402
from rig import NAMES  # noqa: E402

LONG = NAMES[:4]


def cache_dir():
    given = [sys.argv[i + 1] for i, a in enumerate(sys.argv[:-1]) if a == "--cache"]
    tries = [Path(p) for p in given + [os.environ.get("GLOVE_CACHE", "")] if p] + [CAD / "out/hardware"]
    git = subprocess.run(["git", "rev-parse", "--path-format=absolute", "--git-common-dir"], cwd=HERE,
                         capture_output=True, text=True, timeout=10)
    if git.returncode == 0:
        tries.append(Path(git.stdout.strip()).parent / "cad/personal/out/hardware")
    for p in tries:
        if (p / "meshes/palm_10.npz").exists():
            return p
    raise SystemExit("No build cache with meshes/. Run `python -m hardware.build` or pass --cache DIR. Tried:\n  "
                     + "\n  ".join(map(str, tries)))


CACHE = cache_dir()
_parts.CACHE = CACHE / "parts"
KIN = Kinematics()
LINES = _parts.load_interfaces()
MANIFEST = json.loads((CAD / "hardware/assembly/hand_10.json").read_text())
TARGET = json.loads((CAD / "hardware/grip/target.json").read_text())


@lru_cache(None)
def poses():
    """The eight released poses and the fitted bottle wrap."""
    bottle = {n: np.array(v, float) for n, v in TARGET["angles_deg"].items()}
    KIN.validate(bottle)
    return {**presets(KIN), "bottle": bottle}


def path_poses(count=6):
    """Every released pose, the steps between them on the four routes, and rest to the bottle by way of a clear thumb."""
    from hardware.frames import interpolate
    p, out = poses(), {}
    legs = [(a, b, t, q) for r in ROUTES for a, b, t, q in route(p, r, count)]
    for a, b in (("rest", "clear"), ("clear", "bottle"), ("spread", "bottle")):
        legs += [(a, b, t, interpolate(p[a], p[b], t)) for t in np.linspace(0, 1, count + 1)]
    for a, b, t, q in legs:
        out.setdefault(tuple(np.concatenate(list(q.values())).round(3)), (f"{a}>{b} {t:.2f}", q))
    return list(out.values())


@lru_cache(None)
def part(name):
    with np.load(CACHE / "meshes" / f"{name}.npz") as f:
        return tm.Trimesh(f["v"], f["f"], process=False)


@lru_cache(None)
def bodies():
    """One rest-frame mesh per moving bone."""
    group = {}
    for n, p in MANIFEST["parts"].items():
        group.setdefault(p["bone"], []).append(part(n))
    return {b: tm.util.concatenate(v) for b, v in group.items()}


def check_cache():
    """The cache must be the released hand: same volumes as the manifest."""
    bad = {n: (part(n).volume, p["volume_mm3"]) for n, p in MANIFEST["parts"].items()
           if abs(part(n).volume / p["volume_mm3"] - 1) > 0.02}
    if bad:
        raise SystemExit(f"Cache does not match hand_10.json: {bad}")


def fingerprint():
    h = hashlib.sha256()
    for n in sorted(MANIFEST["parts"]):
        m = part(n)
        h.update(n.encode() + np.asarray(m.vertices).round(3).tobytes() + np.asarray(m.faces).astype("i4").tobytes())
    return h.hexdigest()


def girth(points2d):
    """Tape-measure girth: a tight film bridges every hollow."""
    p = np.unique(np.asarray(points2d).round(4), axis=0)
    return float(ConvexHull(p).area) if len(p) > 3 and np.ptp(p, axis=0).min() > 0.05 else 0.0


def cut(mesh, y, axes=(0, 2)):
    """Points where the plane Y = y cuts a mesh given in the cutting frame."""
    s = tm.intersections.mesh_plane(mesh, [0, 1, 0], [0, y, 0])
    return s.reshape(-1, 3)[:, list(axes)]


def in_link(mesh, bone):
    """Rest-frame mesh moved into the bone's own frame: origin at its hinge, Y along the bone, -Z palm side."""
    return mesh.copy().apply_transform(KIN.neutral_inv[bone])


@lru_cache(None)
def link(bone):
    return in_link(bodies()[bone], bone)


def signed(points, mesh):
    import igl
    return igl.signed_distance(np.asarray(points, float), np.asarray(mesh.vertices, float), np.asarray(mesh.faces),
                               igl.SIGNED_DISTANCE_TYPE_FAST_WINDING_NUMBER)[0]


def to_line(points, line):
    best = np.full(len(points), np.inf)
    for a, b in zip(line[:-1], line[1:]):
        v = b - a
        if v @ v > 1e-10:
            t = np.clip((points - a) @ v / (v @ v), 0, 1)
            best = np.minimum(best, np.linalg.norm(points - a - t[:, None] * v, axis=1))
    return best


def lines(pose):
    return routes(KIN, LINES, pose)


def plain(v):
    if isinstance(v, dict):
        return {str(k): plain(x) for k, x in v.items()}
    if isinstance(v, (list, tuple, np.ndarray)):
        return [plain(x) for x in v]
    if isinstance(v, (bool, np.bool_)):
        return bool(v)
    if isinstance(v, (float, np.floating)):
        return round(float(v), 3)
    return int(v) if isinstance(v, np.integer) else v
