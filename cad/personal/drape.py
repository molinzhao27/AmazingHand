"""Local clearance correction to skinning near flexion creases.

An interpolated web may run through a bent link. Fit a fair surface over
the posed cores, leaving the design silhouette elsewhere. This kinematic
clearance envelope has no fabric constitutive model.
"""

import igl
import numpy as np
from scipy.sparse import csr_matrix, diags
from components import Components
from surface import Skin, HERE


def fair(mesh):
    e = mesh.edges_unique
    A = csr_matrix((np.ones(len(e)), e.T), shape=(len(mesh.vertices),) * 2)
    A = A + A.T
    return diags(1 / np.asarray(A.sum(axis=1)).ravel()) @ A


def fit(skin, components, pose, allowance=0.84):
    m = skin.at(pose)
    M = fair(m)
    original = m.vertices.copy()
    offset = np.zeros_like(original)
    supports = []
    for name, part in components.placed(pose).items():
        kind = components.meta[name]["kind"]
        if kind not in ("link", "palm") and not name.startswith("thumb_bolt"):
            continue
        if kind == "link":
            part = part.convex_hull
        mask = np.all(
            (original >= part.bounds[0] - 6) & (original <= part.bounds[1] + 6), axis=1
        )
        # The wrist is an open cuff terminating at the flat mounting plane.
        mask &= original[:, 1] > 2
        if kind == "palm":
            mask &= (original[:, 0] < -27) & (original[:, 1] > 32)
        if mask.any():
            supports.append(
                (
                    mask,
                    part,
                    allowance if name.endswith(("proximal", "middle")) else 0.48,
                )
            )
    for step in range(9):
        v = original + offset
        push = np.zeros_like(offset)
        for mask, part, margin in supports:
            dist, _, _, n = igl.signed_distance(
                v[mask],
                part.vertices,
                part.faces,
                igl.SIGNED_DISTANCE_TYPE_PSEUDONORMAL,
            )
            add = np.clip(margin - dist, 0, 1.5)
            push[mask] += n * add[:, None]
        if np.linalg.norm(push, axis=1).max() < 0.02:
            break
        target = offset + push
        w = np.clip(np.linalg.norm(push, axis=1) * 10, 0, 1)[:, None]
        for _ in range(23):
            offset = w * target + (1 - w) * 0.988 * (M @ offset)
        for _ in range(2):
            offset = 0.36 * offset + 0.64 * (M @ offset)
    m.vertices = original + offset
    return m


class Cover:
    """Three fitted shapes. Between them, interpolate offsets around the bone motion."""

    anchors = (0, 0.5, 1)

    def __init__(self, skin):
        self.skin = skin
        self.delta = []
        for u in self.anchors:
            r = np.load(HERE / f"out/skinfit_{u}.npz")["vertices"]
            self.delta.append(r - skin.vertices(("rest", "curl", u)))

    def at(self, u):
        mesh = self.skin.at(("rest", "curl", u))
        i = int(u > 0.5)
        f = 2 * u - i
        mesh.vertices += (1 - f) * self.delta[i] + f * self.delta[i + 1]
        return mesh


if __name__ == "__main__":
    c = Components()
    skin = Skin.read(c.hand, HERE / "out/slim.npz")
    for u in Cover.anchors:
        pose = ("rest", "curl", u)
        m = fit(skin, c, pose)
        print(
            pose,
            "max offset",
            np.linalg.norm(m.vertices - skin.vertices(pose), axis=1).max(),
            flush=True,
        )
        np.savez_compressed(HERE / f"out/skinfit_{u}.npz", vertices=m.vertices)
