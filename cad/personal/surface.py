"""Fitted outer envelope, in mm. A connected hand volume, not a solid print recommendation.

The surface is extracted once in the spread pose. Bend it with normalized
weights anchored to the same 15 frames as the rigid components.
"""

from dataclasses import dataclass
from pathlib import Path

import numpy as np
import trimesh as tm
from scipy.interpolate import PchipInterpolator
from scipy.sparse import csr_matrix, diags
from skimage.measure import marching_cubes

from rig import HERE, NAMES, Hand, apply


def smoothstep(t):
    t = np.clip(t, 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def mix(a, b, k):
    """Polynomial union with compact support, returns weight of b."""
    h = np.clip(0.5 + (a - b) * (0.5 / k), 0.0, 1.0)
    return a * (1 - h) + b * h - k * h * (1 - h), h


def gauss(x):
    return np.exp(-x * x)


def palm(hand, x, y, z):
    s = hand.scale
    t, l, r, back, pad = hand.sections.T
    # Evaluate just the varying axial coordinate, not a dense 3D spline.
    lo, hi, d, u = PchipInterpolator(t, np.array([l, r, back, pad]).T)(
        np.clip(y, 0, t[-1])
    ).T
    a = (hi - lo) * 0.5
    b = (u + d) * 0.5
    h = (x - (hi + lo) * 0.5) / a
    # Ulna side cups mildly. A small hollow between thenar and hypothenar
    # and two pads under the MCP row keep the fist from looking rectangular.
    cup = smoothstep(y / (80 * s))
    mid = (d - u) * 0.5 - cup * (
        np.clip(h, -1, 1) ** 2 * 3.6 + np.clip(h, -1, 1) * 1.3
    ) * s
    hollow = (
        3.0 * gauss((x / s - 3) / 16) * gauss((y / s - 53) / 20)
        - 2.1 * gauss((x / s - 24) / 12) * gauss((y / s - 43) / 24)
        - 1.5 * gauss((y / s - 77) / 8) * gauss((x / s) / 32)
    ) * s
    low = mid - b + hollow
    high = mid + b
    # Fine dorsal metacarpal relief under the textile.
    for i, n in enumerate(NAMES[:4]):
        root = hand.roots[n]
        axis = root[0] * (0.6 + 0.4 * np.clip(y / root[1], 0, 1))
        high = (
            high
            + gauss((x - axis) / (8.1 * s))
            * (
                0.3 * gauss((y - root[1] * 0.68) / (25 * s))
                + 0.43 * gauss((y - root[1]) / (12.4 * s))
            )
            * s
        )
    b = np.maximum(1.0, (high - low) * 0.5)
    v = (z - (high + low) * 0.5) / b
    q = (np.abs(h) ** 2.48 + np.abs(v) ** 2.48) ** (1 / 2.48)
    radial = (q - 1) * np.minimum(a, b)
    # Positive outside the two transverse planes.
    return np.maximum(radial, np.maximum(-y, y - t[-1]))


def local(frame, x, y, z):
    return tuple(
        sum(frame[i, j] * (v - frame[i, 3]) for i, v in enumerate((x, y, z)))
        for j in range(3)
    )


def finger(hand, n, frames, x, y, z):
    """Smooth, tapered noncircular phalanges and rounded, padded distal end."""
    s = hand.scale
    l1, l2, l3 = hand.lengths[n]
    w0, w1, w2, w3 = hand.widths[n]
    if n == "thumb":
        # First ray blends into a broad, thenar muscle pad.
        xx, yy, zz = local(frames[0], x, y, z)
        t = np.clip(yy, 0, l1)
        radius = (
            w0 / 2
            + (w1 - w0) * 0.5 * t / l1
            + 2.6 * s * gauss((t - 0.30 * l1) / (0.30 * l1))
        )
        d = np.sqrt((xx * 0.96) ** 2 + (yy - t) ** 2 + (zz * 0.99) ** 2) - radius
        xx, yy, zz = local(frames[1], x, y, z)
        val, along = tip_segment(xx, yy, zz, l2, l3, w1, w2, w3, s, thumb=True)
        out, blend = mix(d, val, 3.0 * s)
        arc = (1 - blend) * t + blend * (l1 + along)
        # Carve a symmetric waist only over the proximal thumb. The pad,
        # thenar and final ~15 mm of the tip retain their prior contours.
        waist = smoothstep((arc / l1 - 0.62) / 0.60) * (
            1.0 - smoothstep((arc - l1 - 0.52 * l2) / (0.84 * l2))
        )
        return out + s * hand.factors.get("thumb_waist_radius_mm", 0) * waist, arc
    xx, yy, zz = local(frames[0], x, y, z)
    # A slightly raised PIP, a narrower waist, and flat nail-side profile.
    t = np.clip(yy / l1, 0, 1)
    r = 0.5 * (
        w0
        + (w1 - w0) * t
        - 0.9 * s * gauss((t - 0.76) / 0.19)
        + 0.6 * s * gauss((t - 0.27) / 0.24)
    )
    zc = 0.4 * s * gauss((t - 1) / 0.18) - 0.25 * s
    val = np.sqrt(xx**2 + ((zz - zc) / 0.98) ** 2 + ((yy - t * l1) * 1.02) ** 2) - r
    xx, yy, zz = local(frames[1], x, y, z)
    dist, along = tip_segment(xx, yy, zz, l2, l3, w1, w2, w3, s)
    # The two fields overlap at the PIP. Both share the same radius there.
    out, blend = mix(val, dist, 1.3 * s)
    return out, (1 - blend) * np.minimum(t * l1, l1) + blend * (l1 + along)


def tip_segment(x, y, z, l2, l3, w1, w2, w3, s, thumb=False):
    end = l2 + l3
    # Elliptical end cap reaches the actual measured fingertip.
    dome = 0.48 * w3
    along = np.clip(y, 0, end - dome)
    t = np.minimum(along / l2, 1)
    v = np.clip((along - l2) / (l3 - dome), 0, 1)
    radius = 0.5 * (w1 + (w2 - w1) * t + (w3 - w2) * v)
    radius += s * (-0.38 * gauss((t - 0.7) / 0.24) + 0.22 * gauss(v / 0.22))
    radius += s * (0.18 * gauss((v - 0.72) / 0.24) - 0.3 * gauss((v - 0.23) / 0.2))
    offset = s * (0.3 * gauss(t / 0.22) - 0.72 * gauss((v - 0.88) / 0.46))
    zp = (z - offset) / np.where(z > offset, 0.91, 0.99)
    cap = (y - along) * np.where(y > along, radius / dome, 1.0)
    dist = np.sqrt(x * x + zp * zp + cap * cap) - radius
    # A fingertip has a long pad that turns up to meet a much flatter
    # nail-side surface. The apex sits above the bone axis. A common
    # axial factor closes both radii without leaving a flat end face.
    # The axial samples are fractions of the final bone, not extra length.
    u = np.clip((y - l2) / l3, 0.0, 1.0)
    r = w3 * 0.5
    shape = np.sqrt(np.maximum(1.0 - u, 0.0))
    # z midline, half-depth and half-width. Interpolate radius / sqrt(1-u)
    # so the end has finite curvature instead of a point or flat truncation.
    station = np.array([0.0, 0.22, 0.42, 0.57, 0.70, 0.82, 0.91, 0.965, 1.0])
    high = np.array([0.96, 0.86, 0.825, 0.80, 0.78, 0.74, 0.68, 0.58, 0.305])
    low = np.array([-1.02, -1.0, -1.02, -0.989, -0.883, -0.66, -0.393, -0.125, 0.305])
    half = np.array([1.05, 1.00, 0.98, 0.95, 0.897, 0.797, 0.632, 0.437, 0])
    if thumb:
        # Squarer pad on the thumb, but the same gently upturned apex.
        low -= np.array([0, 0, 0, 0.016, 0.027, 0.045, 0.048, 0.025, 0])
    root = np.sqrt(1 - station[:-1])
    profiles = np.stack(
        [
            (low + high) / 2,
            np.r_[(high - low)[:-1] / (2 * root), 1.94],
            np.r_[half[:-1] / root, 2.44],
        ],
        axis=1,
    )
    mid, dz, dx = PchipInterpolator(station, profiles)(u).T
    # Mild transverse flattening on the nail side, rounded pad underneath.
    exponent = 2.12 + 0.32 * smoothstep(((z / r - mid) + 0.06) / 0.5)
    normalized = (
        (np.abs(x) / (dx * r)) ** exponent + (np.abs(z / r - mid) / dz) ** exponent
    ) ** (1 / exponent)
    # Smooth continuation beyond the end gives the extractor a reliable zero.
    q = (end - y) / l3
    pad = r * (normalized**2 - q) / (normalized + shape + 0.075)
    return dist + (pad - dist) * smoothstep((u - 0.04) / 0.25), y


def distance(hand, frames, x, y, z, weights=False):
    s = hand.scale
    a = palm(hand, x, y, z)
    if weights:
        w = np.zeros((len(a), 16), np.float32)
        w[:, 0] = 1
    for i, n in enumerate(NAMES):
        f = frames[i]
        # Restrict evaluation to each digit's own bounding volume.
        box = np.vstack((f[:, :3, 3], f[2, :3, 3] + f[2, :3, 1] * hand.lengths[n][2]))
        delta = (36 if i == 4 else 23) * s
        mask = (
            (x > box[:, 0].min() - delta)
            & (x < box[:, 0].max() + delta)
            & (y > box[:, 1].min() - delta)
            & (y < box[:, 1].max() + delta)
            & (z > box[:, 2].min() - delta)
            & (z < box[:, 2].max() + delta)
        )
        if not np.any(mask):
            continue
        xx, yy, zz = x[mask], y[mask], z[mask]
        d, t = finger(hand, n, f, xx, yy, zz)
        # Narrow interdigital webs taper from the palm; maintain air between fingers.
        k = (
            1.0
            + (14 if i == 4 else 10.0)
            * (1 - smoothstep((t / s - (18 if i == 4 else 1)) / 20))
        ) * s
        if i != 4:
            # Blend the sides of each knuckle more tightly than the webs.
            k *= 1.0 - 0.60 * smoothstep((zz / s + 1) / 10)
            if i in (0, 3):
                k *= 1.0 - 0.50 * smoothstep((np.abs(xx / s) - 30) / 9)
        a[mask], b = mix(a[mask], d, k)
        if weights:
            l1, l2, _ = hand.lengths[n]
            g = smoothstep((t / s + 10) / (25 if i == 4 else 20))
            q = smoothstep((t - l1 + 10 * s) / (20 * s))
            r = smoothstep((t - l1 - l2 + 7 * s) / (14 * s))
            w[mask] *= 1.0 - b[:, None]
            w[mask, 0] += b * (1.0 - g)
            w[mask, 1 + i * 3 : 4 + i * 3] = np.array(
                [b * g * (1.0 - q), b * g * (q - r), b * g * r]
            ).T
    if weights:
        return w
    return a


@dataclass
class Skin:
    hand: Hand
    mesh: tm.Trimesh
    weights: np.ndarray

    def vertices(self, pose):
        mats = self.hand.frames(pose) @ np.linalg.inv(self.hand.frames("spread"))
        v = self.mesh.vertices
        result = v * self.weights[:, 0, None]
        for mat, w in zip(mats.reshape(-1, 4, 4), self.weights[:, 1:].T):
            keep = w > 0.0
            result[keep] += w[keep, None] * apply(mat, v[keep])
        return result

    def at(self, pose):
        m = self.mesh.copy()
        m.vertices = self.vertices(pose)
        return m

    def save(self, path):
        np.savez_compressed(
            path,
            vertices=self.mesh.vertices.astype("f4"),
            faces=self.mesh.faces.astype("u4"),
            weights=self.weights,
        )

    @classmethod
    def read(cls, hand, path):
        a = np.load(path)
        return cls(
            hand, tm.Trimesh(a["vertices"], a["faces"], process=False), a["weights"]
        )


def make(hand, step=0.68, faces=85000):
    frames = hand.frames("spread")
    # Sample in axial strips to cap working-set size.
    step *= hand.scale
    coords = [
        np.arange(a * hand.scale, b * hand.scale, step, dtype="f4")
        for a, b in ((-112, 83), (-5, 210), (-57, 35))
    ]
    field = np.empty(tuple(map(len, coords)), dtype="f4")
    for j in range(0, len(coords[1]), 12):
        xyz = np.meshgrid(coords[0], coords[1][j : j + 12], coords[2], indexing="ij")
        field[:, j : j + 12, :] = distance(
            hand, frames, *[a.ravel() for a in xyz]
        ).reshape(xyz[0].shape)
    v, f, _, _ = marching_cubes(field, 0, spacing=(step,) * 3, allow_degenerate=False)
    mesh = tm.Trimesh(v + np.array([a[0] for a in coords]), f, process=True)
    mesh.fix_normals()
    if mesh.body_count != 1:
        raise ValueError("disconnected skin components")
    if faces and len(mesh.faces) > faces:
        mesh = mesh.simplify_quadric_decimation(face_count=faces, aggression=4)
    tm.smoothing.filter_taubin(mesh, lamb=0.52, nu=0.5, iterations=12)
    if not mesh.is_volume:
        raise ValueError("invalid skin mesh")
    weights = distance(hand, frames, *np.asarray(mesh.vertices.T), weights=True)
    # Diffuse only across the connected surface, never across air between
    # the digits. The web has to rotate progressively with both neighbours.
    ed = mesh.edges_unique
    M = csr_matrix((np.ones(len(ed)), ed.T), shape=(len(weights),) * 2)
    M = M + M.T
    M = diags(1 / np.asarray(M.sum(axis=1)).ravel()) @ M
    mask = np.clip((118 - mesh.vertices[:, 1] / hand.scale) / 16, 0, 1)[:, None]
    # Iteration density follows vertex count so preview and export agree.
    for _ in range(round(185 * len(mesh.faces) / 85000)):
        weights += (M @ weights - weights) * mask
    return Skin(hand, mesh, weights)


if __name__ == "__main__":
    import argparse

    p = argparse.ArgumentParser()
    p.add_argument("--variant", default="slim", choices=["slim", "photo"])
    p.add_argument("--step", type=float, default=0.68)
    p.add_argument("--out", type=Path, default=HERE / "out")
    args = p.parse_args()
    args.out.mkdir(exist_ok=True, parents=True)
    skin = make(Hand(args.variant), args.step)
    skin.save(args.out / (args.variant + ".npz"))
    for pose in skin.hand.poses:
        m = skin.at(pose)
        print(
            args.variant,
            pose,
            "mm",
            m.extents.round(2),
            "cm³",
            round(m.volume / 1000, 2),
            m.is_volume,
            m.euler_number,
        )
        m.export(args.out / f"{args.variant}_{pose}.stl")
