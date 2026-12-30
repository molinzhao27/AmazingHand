"""Read the posed triangle parts exported by build_hand. No CAD dependency."""

import json
import numpy as np
import trimesh as tm
from rig import HERE, Hand


class Components:
    def __init__(self, hand=None):
        self.hand = hand or Hand()
        path = HERE / "out/parts"
        self.meta = json.loads((path / "labels.json").read_text())
        self.meshes = {
            name: tm.load(path / (name + ".ply"), process=False) for name in self.meta
        }
        self.inv = np.linalg.inv(self.hand.frames("rest")).reshape(-1, 4, 4)

    def transforms(self, pose):
        f = self.hand.frames(pose).reshape(-1, 4, 4)
        return np.concatenate([np.eye(4)[None], f @ self.inv])

    def placed(self, pose):
        transforms = self.transforms(pose)
        return {
            n: mesh.copy().apply_transform(transforms[self.meta[n]["bone"]])
            for n, mesh in self.meshes.items()
        }
