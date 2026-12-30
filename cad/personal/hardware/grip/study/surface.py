"""Approximate rolling contacts on the physical foam pieces.

Use closest points on the triangulated surface of each cut pad in the fitted
pose and neighbouring surface normals. This keeps the U-shaped voids between
the pad legs. A set of probes shares a *single* compliance per pad.
"""

from itertools import product

import numpy as np

from ...frames import Kinematics, write
from ..kit.assembly import POSES, make
from ..sim.model import TARGET, rest_frames
from .fit import HERE, cylinder, unit


def nearest(vertices, edges, center, axis):
    p = vertices[edges[:, 0]]
    u = vertices[edges[:, 1]] - p
    d = p - center
    v = u - (u @ axis)[:, None] * axis
    f = -np.einsum("ij,ij->i", d, v) / np.maximum(np.einsum("ij,ij->i", v, v), 1e-12)
    q = p + u * np.clip(f, 0.0, 1.0)[:, None]
    w = q - center
    s = w - (w @ axis)[:, None] * axis
    k = np.einsum("ij,ij->i", s, s).argmin()
    return q[k], unit(s[k])


def probes(parts):
    hand = Kinematics()
    c, down, _ = cylinder(TARGET["fit_parameters"])
    T = hand.transforms(POSES["bottle"])
    frames = rest_frames()
    result = {}
    for name, (_, b, m) in parts.items():
        if not (name.startswith("pad_") or name == "palm_face"):
            continue
        mesh = m.copy().apply_transform(T[b])
        x, e = mesh.vertices, mesh.edges_unique
        p, radial = nearest(x, e, c, down)
        ctr = c + ((p - c) @ down) * down
        side = unit(np.cross(down, radial))
        w, r, _ = frames[b]
        ans = []
        # Offset cylinder in azimuth and tilt it in the axial plane.
        for k, l in sorted(
            product((0, -1, 1, -2, 2), repeat=2), key=lambda v: np.linalg.norm(v)
        ):
            z = unit(down + l * 0.14 * radial)
            q, n = nearest(x, e, ctr + 4 * k * side, z)
            local = (q - T[b, :3, 3]) @ T[b, :3, :3]
            v = (local - 1000 * w) @ r
            axis = n @ T[b, :3, :3] @ r
            if all(np.linalg.norm(a["p"] - v) > 0.95 for a in ans):
                ans.append({"p": v, "out": axis})
        result[b] = ans
    assert set(result) == set(range(16)) - {13}
    return result


if __name__ == "__main__":
    points = probes(make())
    write(HERE / "probes.json", points)
    print({k: len(v) for k, v in points.items()})
