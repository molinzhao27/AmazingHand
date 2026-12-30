"""Measured right-hand kinematics. Column frames in mm, wrist is the origin.

In dorsal view +X points toward the little finger, +Y distal, +Z dorsal.
The three thumb bones start at CMC. For the other digits they start at MCP.
"""

import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
NAMES = ("index", "middle", "ring", "little", "thumb")
POSES = ("spread", "easy", "rest", "relaxed", "curl")
AXES = np.eye(3)
X, Y, Z = AXES


def rx(a):
    return Rotation.from_rotvec(X * np.deg2rad(a)).as_matrix()


def ry(a):
    return Rotation.from_rotvec(Y * np.deg2rad(a)).as_matrix()


def rz(a):
    return Rotation.from_rotvec(Z * np.deg2rad(a)).as_matrix()


def transform(r=AXES, t=(0.0, 0.0, 0.0)):
    a = np.eye(4)
    a[:3, :3], a[:3, 3] = r, t
    return a


def apply(matrix, points):
    return np.asarray(points) @ matrix[:3, :3].T + matrix[:3, 3]


class Hand:
    def __init__(self, variant="slim", path=HERE / "profile.json"):
        self.config = json.loads(Path(path).read_text())
        self.variant = variant
        self.scale = self.config["length_scale"]
        self.factors = self.config["variants"][variant]
        self.sections = (
            np.asarray(self.config["palm"]["sections_y_left_right_back_pad"])
            * self.scale
        )
        self.digits = self.config["digits"]
        self.poses = self.config["poses"]
        self.roots = {
            n: np.array(d["root"]) * self.scale for n, d in self.digits.items()
        }
        self.lengths = {
            n: np.array(d["lengths"]) * self.scale for n, d in self.digits.items()
        }
        # Keep the measured knuckle and the three segment proportions.
        # The adjustment is in finished mm, independent of photo scale.
        ring = self.lengths["ring"]
        ring *= 1 - self.factors.get("ring_shortening_mm", 0.0) / ring.sum()
        self.widths = {
            n: np.array(d["widths"])
            * self.scale
            * self.factors["thumb" if n == "thumb" else "finger"]
            for n, d in self.digits.items()
        }

    def pose(self, p):
        if isinstance(p, str):
            return self.poses[p]
        if isinstance(p, dict):
            return p
        first, last, f = p
        return {
            n: (1 - f) * np.array(self.poses[first][n])
            + f * np.array(self.poses[last][n])
            for n in NAMES
        }

    def frames(self, p):
        """15 parent-to-world transforms, arranged [digit,bone,row,column]."""
        matrices = []
        params = self.pose(p)
        for n in NAMES:
            fan, roll, a, b, c = params[n]
            if n == "thumb":
                # First ray is oblique. Local X at the thumb points along
                # its hinge, so -Z (closing direction) points at the fingers.
                first = rz(-fan) @ rx(-a) @ ry(-roll)
            else:
                first = rz(-fan) @ ry(roll) @ rx(-a)
            bone = transform(first, self.roots[n])
            chain = [bone]
            for length, angle in zip(self.lengths[n], (b, c)):
                bone = bone @ transform(rx(-angle), Y * length)
                chain.append(bone)
            matrices.append(chain)
        return np.array(matrices)

    def landmarks(self, p):
        a = self.frames(p)
        return {
            n: np.vstack([m[:, :3, 3], apply(m[2], Y * self.lengths[n][2])])
            for n, m in zip(NAMES, a)
        }


if __name__ == "__main__":
    hand = Hand()
    for pose in POSES:
        print(pose)
        for n, v in hand.landmarks(pose).items():
            print(n, np.round(v, 1).tolist())
