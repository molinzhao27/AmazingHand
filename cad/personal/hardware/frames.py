"""Geometry shared by the ten-axis hand, STEP export and the visualizer.
Run as a module from cad/personal. All angles are degrees, distances mm.
An entry in a pose is [sideways angle, tab angle, PIP, DIP] or [swing, MCP, IP].
The bend values trace one intended path per digit; only one tendon drives them.
"""

import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .anchors import INDEX_STOP
from mechanism import dimensions
from rig import HERE, NAMES, Hand, apply, rx, transform

ROOT = Path(__file__).resolve().parent
BUILD = HERE / "out/hardware"
ASM = ROOT / "assembly"
# From the heel toward the fingers. Swapping the index and middle drives
# across the two columns keeps the lines on either side of the thumb fork.
PORTS = {
    "index_flex": (-24, 0),
    "middle_flex": (24, 7.2),
    "ring_flex": (24, 3.6),
    "little_flex": (24, 0),
    "thumb_flex": (-24, 7.2),
    "index_side": (-24, -3.6),
    "middle_side": (-24, 3.6),
    "ring_side": (24, -3.6),
    "little_side": (24, -7.2),
    "thumb_side": (-24, -7.2),
}
# Keep 1..15 in the same order as the outer shape. The thumb's
# metacarpal is joint carrier 13. The other four carriers occupy 16..19.
CARRIER = dict(zip(NAMES, [16, 17, 18, 19, 13]))
LINKS = {
    n: list(range(i * 3 + 1 + int(i == 4), i * 3 + 4)) for i, n in enumerate(NAMES)
}
JOINT_LIMITS = {n: np.array([75, 85] if n == "thumb" else [90, 100, 75]) for n in NAMES}


def write(path, data):
    path.parent.mkdir(exist_ok=True, parents=True)

    def plain(i):
        if isinstance(i, np.ndarray):
            return i.round(7).tolist()
        if isinstance(i, np.generic):
            return i.item()
        raise TypeError(type(i))

    path.write_text(json.dumps(data, indent=2, default=plain, allow_nan=False) + "\n")


def rotation(pivot, axis, angle):
    mat = Rotation.from_rotvec(np.array(axis) * np.deg2rad(angle)).as_matrix()
    return transform(mat, np.asarray(pivot) - mat @ pivot)


def interpolate(first, last, t):
    return {n: (1 - t) * np.asarray(first[n]) + t * np.asarray(last[n]) for n in NAMES}


class Kinematics:
    def __init__(self, interfaces=None):
        if interfaces is None:
            interfaces = json.loads((ROOT / "interfaces.json").read_text())
        self.interfaces = interfaces
        self.hand = Hand()
        self.specs = dimensions(self.hand)
        self.rest = {n: np.r_[0.0, spec.rest] for n, spec in self.specs.items()}
        self.curl = {n: np.r_[0.0, spec.curl] for n, spec in self.specs.items()}
        self.neutral = self.world(self.rest)
        self.neutral_inv = np.linalg.inv(self.neutral)
        self.flat_inv = np.linalg.inv(self.hand.frames("spread").reshape(-1, 4, 4))
        measured = self.hand.frames("rest").reshape(-1, 4, 4)
        if not np.allclose(measured, self.neutral[1:16], rtol=0, atol=0.0002):
            raise ValueError("A joint has moved away from the fitted rest skeleton")
        for n, m in interfaces.items():
            if not np.isclose(np.linalg.norm(m["axis"]), 1, atol=1e-6):
                raise ValueError(n + " has a non-unit axis")
        self.validate(self.rest)

    def side(self, n, q):
        m = self.interfaces[n]
        return rotation(m["pivot"], m["axis"], q)

    def validate(self, pose):
        if set(pose) != set(NAMES):
            raise ValueError("Provide exactly five digits")
        for name, angles in pose.items():
            low, high = self.interfaces[name]["limits"]
            q = np.asarray(angles)
            if q.shape != self.rest[name].shape or not np.isfinite(q).all():
                raise ValueError(f"{name} bad angles")
            if (
                not low - 1e-5 <= q[0] <= high + 1e-5
                or (name == 'index' and q[1] < INDEX_STOP - 1e-5)
                or np.any(q[1:] < -1e-5)
                or np.any(q[1:] > JOINT_LIMITS[name] + 1e-5)
            ):
                raise ValueError(
                    f"{name} command {angles} exceeds physical angle bounds"
                )

    def world(self, pose):
        # World frame at each hinge. A carrier must be moved about its
        # manufactured pivot, which need not pass through the MCP center.
        out = np.broadcast_to(np.eye(4), (20, 4, 4)).copy()
        for n, d in self.specs.items():
            side = self.side(n, pose[n][0])
            parent = side @ d.frame
            out[CARRIER[n]] = (
                parent if n != "thumb" else side @ self.hand.frames("rest")[4, 0]
            )
            for k, a, l in zip(LINKS[n], pose[n][1:], d.lengths, strict=True):
                out[k] = parent @ transform(rx(-a))
                parent = out[k] @ transform(t=(0, l, 0))
        return out

    def transforms(self, pose):
        self.validate(pose)
        return self.world(pose) @ self.neutral_inv

    def points(self, pose):
        w = self.world(pose)
        return {
            n: np.vstack(
                [w[ids, :3, 3], apply(w[ids[-1]], [0, self.specs[n].lengths[-1], 0])]
            )
            for n, ids in LINKS.items()
        }

    def pulls(self, pose):
        """Geometric pull vs tab-straight, no splay. No servo commands."""
        from digits.digit import Dims, flexor_at

        self.validate(pose)
        flex, side = {}, {}
        for n, d in self.specs.items():
            dims = Dims(d.lengths, d.widths)
            p = np.asarray(pose[n])
            table = np.asarray(self.interfaces[n]["pull_mm"])
            if (
                np.any(np.diff(table[:, 0]) <= 0)
                or p[0] < table[0, 0] - 1e-6
                or p[0] > table[-1, 0] + 1e-6
            ):
                raise ValueError(f"{n} splay outside sampled travel")
            side[n + "_side"] = float(np.interp(p[0], table[:, 0], table[:, 1]))
            delta = float(np.interp(p[0], table[:, 0], table[:, 2]))
            flex[n + "_flex"] = delta + sum(
                flexor_at(dims, j, 0)[0] - flexor_at(dims, j, a)[0]
                for j, a in enumerate(p[1:])
            )
        return {**flex, **side}

    def skin(self, skin, pose):
        w = self.world(pose)[1:16] @ self.flat_inv
        v = skin.mesh.vertices
        pos = v * skin.weights[:, 0, None]
        for mat, weights in zip(w, skin.weights[:, 1:].T):
            ids = weights > 0
            pos[ids] += weights[ids, None] * apply(mat, v[ids])
        m = skin.mesh.copy()
        m.vertices = pos
        return m
