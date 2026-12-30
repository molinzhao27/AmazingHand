"""Bend the approved slim skin into the bottle grip and write it for Blender.

Run from cad/personal: python -m hardware.grip.render.pose --cache <path to out>
Scene frame: +Z up (against gravity), +X towards the fingers, bottle centre at 0.
"""

import argparse
import json
from pathlib import Path

import numpy as np
import trimesh as tm
from hardware.frames import Kinematics
from textile.prepare import loop_operator, pattern, relief

HERE = Path(__file__).resolve().parent
TARGET = json.loads((HERE.parent / "target.json").read_text())


def scene_axes():
    up = -np.array(TARGET["axis_down"])
    up /= np.linalg.norm(up)
    x = np.array([0.0, 1, 0]) - up[1] * up
    x /= np.linalg.norm(x)
    axes = np.array([x, np.cross(up, x), up])
    assert np.linalg.det(axes) > 0.999  # a mirror would make this a left hand
    return axes


def rolled_cuff(posed, bind, faces, folds):
    """Cut the glove just above the mounting plane and close the edge in a thin roll."""
    y, cut, r = bind[:, 1], 1.6, 1.4
    loop = tm.Trimesh(bind, faces, process=False).section([0, 1, 0], [0, cut, 0])
    loop = max(loop.discrete, key=len)[:-1]
    t = np.r_[0, np.cumsum(np.linalg.norm(np.diff(loop, axis=0, append=loop[:1]), axis=1))]
    n, m = 480, 20
    s = np.arange(n) / n * t[-1]
    loop = np.stack([np.interp(s, t, np.r_[q, q[0]]) for q in loop.T], 1)
    k = np.exp(-0.5 * (np.minimum(np.arange(n), n - np.arange(n)) / 3) ** 2)
    loop = np.fft.ifft(np.fft.fft(loop, axis=0) * np.fft.fft(k / k.sum())[:, None], axis=0).real
    along = np.roll(loop, -1, 0) - np.roll(loop, 1, 0)
    out = np.cross(along, [0, 1, 0])
    out /= np.linalg.norm(out, axis=1)[:, None]
    out *= np.sign(np.sum(out * (loop - loop.mean(0))))
    a = 2 * np.pi * np.arange(n) / n
    size = r * (1 + 0.05 * np.sin(5 * a + 1) + 0.04 * np.sin(11 * a))  # rolled by hand
    b = 2 * np.pi * np.arange(m) / m
    ring = loop[:, None] + size[:, None, None] * (
        (0.35 + np.cos(b))[None, :, None] * out[:, None] + (1.15 * np.sin(b))[:, None] * [0, 1, 0])  # fmt: skip
    i, j = np.meshgrid(np.arange(n), np.arange(m), indexing="ij")
    q = lambda i, j: len(bind) + (i % n) * m + j % m
    tube = np.concatenate([np.stack([q(i, j), q(i + 1, j), q(i + 1, j + 1)], -1).reshape(-1, 3),
                           np.stack([q(i, j), q(i + 1, j + 1), q(i, j + 1)], -1).reshape(-1, 3)])  # fmt: skip
    ring = ring.reshape(-1, 3)
    both = tm.Trimesh(ring, tube - len(bind), process=False)
    if both.volume < 0:
        tube = tube[:, ::-1]
    faces = np.concatenate([faces[(y[faces] > cut - 0.6).all(1)], tube])
    return (np.concatenate([posed, ring]), np.concatenate([bind, ring]), faces,
            np.concatenate([folds, np.zeros(len(ring))]), loop)  # fmt: skip


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--cache", type=Path, default=HERE.parents[2] / "out")
    p.add_argument("--out", type=Path, default=HERE / "out")
    args = p.parse_args()

    kin = Kinematics()
    pose = {n: np.array(a) for n, a in TARGET["angles_deg"].items()}
    kin.validate(pose)
    skin = np.load(args.cache / "slim.npz")
    flat, faces = skin["vertices"].astype(float), skin["faces"].astype("i8")
    w = skin["weights"].astype(float)
    bones = kin.world(pose)[:16] @ np.concatenate([np.eye(4)[None], kin.flat_inv])
    blend = np.einsum("vb,bij->vij", w, bones)
    posed = np.einsum("vij,vj->vi", blend[:, :3, :3], flat) + blend[:, :3, 3]
    # The mounting edge stays put while the thumb swings, as in the viewer.
    u = np.clip((flat[:, 1] - 4) / 12, 0, 1)
    hem = (u * u * (3 - 2 * u))[:, None]
    shift = np.linalg.norm((1 - hem) * (posed - flat), axis=1).max()
    print(f"hem moved by thumb {shift:.2f} mm")
    posed = flat + hem * (posed - flat)

    data = np.hstack([flat, posed, w])
    op, faces = loop_operator(faces, len(data))
    data = op @ data
    flat, posed, w = data[:, :3], data[:, 3:6], data[:, 6:]
    folds = relief(kin.hand, pattern(kin.hand, flat, w))

    owner = w.argmax(1)
    skin_count = len(flat)
    # Where a thin film goes slack: over the bent joints and behind the cuff.
    slack = np.clip((0.97 - w.max(1)) / 0.35, 0, 1) + np.exp(-(((flat[:, 1] - 9) / 9) ** 2))
    posed, flat, faces, folds, hem = rolled_cuff(posed, flat, faces, folds)

    slack = np.r_[np.clip(slack, 0, 1), np.zeros(len(flat) - skin_count)]

    axes, centre = scene_axes(), np.array(TARGET["center_mm"])
    v = (posed - centre) @ axes.T
    r = np.hypot(v[:skin_count, 0], v[:skin_count, 1])
    for name, lo in zip(("palm", "index", "middle", "ring", "little", "thumb"), (0, 1, 4, 7, 10, 13)):
        m = (owner >= lo) & (owner < (lo + 3 if lo else 1))
        gap = r[m].min() - TARGET["diameter_mm"] / 2
        print(f"{name} gap to bottle {gap:.2f} mm")
    args.out.mkdir(exist_ok=True)
    np.savez(args.out / "hand.npz", vertices=v.astype("f4"), faces=faces.astype("i4"),
             bind=flat.astype("f4"), folds=folds.astype("f4"), slack=slack.astype("f4"), axes=axes,
             hem=((hem - centre) @ axes.T).astype("f4"))  # fmt: skip
    print(len(faces), "triangles", v.min(0).round(1), v.max(0).round(1))


if __name__ == "__main__":
    main()
