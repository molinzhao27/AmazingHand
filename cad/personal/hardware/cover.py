"""Fit a visual sleeve over the ten-axis hand. This is a nominal envelope.
It models neither the fabric's stretch nor its reaction forces.
"""

import igl
import trimesh as tm
import numpy as np

from drape import fair
from rig import HERE
from surface import Skin


def crossed(m):
    import pymeshlab as ml

    ms = ml.MeshSet()
    ms.add_mesh(ml.Mesh(m.vertices, m.faces))
    ms.compute_selection_by_self_intersections_per_face()
    return np.asarray(m.faces)[ms.current_mesh().face_selection_array()].ravel()


def unfold(m, M):
    """Smooth just the inside of tight creases, with unchanged vertex indices."""
    for iteration in range(7):
        conflict = crossed(m)
        if not len(conflict):
            return
        w = np.zeros((len(m.vertices), 1))
        w[conflict] = 1
        for _ in range(11):
            w = np.maximum(w, 1.35 * (M @ w))
        w = np.minimum(1.0, w)
        x = m.vertices.copy()
        for _ in range(16):
            x += 0.9 * w * (M @ x - x)
        m.vertices = x
    if len(crossed(m)):
        raise ValueError("The fitted cover still crosses at a fold")


def constraints(parts):
    for name, kind, m in parts:
        if kind in ("wrist", "flex", "side", "return", "pin"):
            continue
        if kind == "link":
            yield m.convex_hull, 1.15 if name.endswith(("proximal", "middle")) else 0.55
        else:
            yield m, 0.58


def cover(h, pose, parts, skin=None):
    skin = skin or Skin.read(h.hand, HERE / "out/slim.npz")
    # The approved rest mesh uses the same triangles as the fitted template.
    # Reindex it without remeshing. Use this exact surface at rest and pin
    # the cuff at the mounting plane while the thumb swings.
    template = tm.load_mesh(HERE / "models/rest.stl", process=False)
    rest = np.zeros_like(skin.mesh.vertices)
    rest[skin.mesh.faces] = template.triangles
    if not np.allclose(rest[skin.mesh.faces], template.triangles, rtol=0, atol=1e-5):
        raise ValueError(
            "Rebuild the approved rest surface after changing the template"
        )
    m = h.skin(skin, pose)
    if all(np.allclose(pose[n], h.rest[n]) for n in pose):
        m.vertices = rest
        return m
    u = np.clip((rest[:, 1:2] - 4) / 12, 0, 1)
    m.vertices = rest + (m.vertices - rest) * (u * u * (3 - 2 * u))
    M = fair(m)
    moves = h.transforms(pose)
    unfold(m, M)
    bodies = [(n, k, mesh.copy().apply_transform(moves[i])) for n, k, i, mesh in parts]
    guides = []
    original = m.vertices.copy()
    for item, margin in constraints(bodies):
        mask = (original[:, 1] > 2) & np.all(
            (original >= item.bounds[0] - 7) & (original <= item.bounds[1] + 7), axis=1
        )
        if mask.any():
            guides.append((mask, item, margin))
    offset = np.zeros_like(original)
    for step in range(16):
        v = original + offset
        push = np.zeros_like(offset)
        for mask, part, margin in guides:
            dist, _, _, normal = igl.signed_distance(
                v[mask],
                part.vertices,
                part.faces,
                igl.SIGNED_DISTANCE_TYPE_PSEUDONORMAL,
            )
            add = np.clip(margin - dist, 0, 1.25)
            push[mask] += normal * add[:, None]
        if np.linalg.norm(push, axis=1).max() < 0.025:
            break
        target = offset + push
        w = np.clip(np.linalg.norm(push, axis=1) * 12, 0, 1)[:, None]
        for _ in range(25):
            offset = w * target + (1 - w) * 0.988 * (M @ offset)
        for _ in range(2):
            w = 0.66 if step < 11 else 0.26
            offset = (1 - w) * offset + w * (M @ offset)
    m.vertices = original + offset
    unfold(m, M)
    # Smoothing the inside of a tight bend can cut back through a corner
    # on the clevis. Project just those local patches once more.
    for step in range(4):
        v = m.vertices.copy()
        correction = np.zeros_like(v)
        for mask, part, margin in guides:
            dist, _, _, normal = igl.signed_distance(
                v[mask],
                part.vertices,
                part.faces,
                igl.SIGNED_DISTANCE_TYPE_PSEUDONORMAL,
            )
            correction[mask] += (
                normal * np.clip(min(margin, 0.33) - dist, 0, 0.64)[:, None]
            )
        if np.linalg.norm(correction, axis=1).max() < 0.035:
            break
        support = np.linalg.norm(correction, axis=1)[:, None] > 0.002
        patch = correction
        for _ in range(7):
            patch = np.where(support, correction, 0.96 * (M @ patch))
        m.vertices = v + 0.62 * patch + 0.38 * (M @ patch)
        if len(crossed(m)):
            unfold(m, M)
    return m


def fit(label):
    from time import perf_counter
    from .frames import BUILD, Kinematics
    from .poses import presets
    from .build import mesh_items
    from check_assembly import solid, skin_check

    start = perf_counter()
    h = Kinematics()
    parts = list(mesh_items())
    pose = presets(h)[label]
    m = cover(h, pose, parts)
    skin_check(m)
    T = h.transforms(pose)
    volume = solid(m)
    escaped = {}
    for n, k, b, f in parts:
        shape = solid(f).transform(T[b][:3])
        if n == "palm_10":
            # End cap inside the mounting plane is a visualization artifact.
            shape = shape.trim_by_plane((0, 1, 0), 0.2)
        amount = (shape - volume).volume()
        if amount > 0.0001:
            escaped[n] = round(amount, 6)
    report = dict(
        size_mm=m.extents.round(2),
        faces=len(m.faces),
        escaped_mm3=escaped,
        room_above_table_mm=np.round(
            131
            + np.array(
                [m.bounds[0, 2], -m.bounds[1, 0], -m.bounds[1, 2], m.bounds[0, 0]]
            ),
            2,
        ),
    )
    print(label, round(perf_counter() - start, 1), report, flush=True)
    np.savez_compressed(BUILD / ("skin_" + label + ".npz"), f=m.faces, v=m.vertices)
    return report


if __name__ == "__main__":
    from concurrent.futures import ProcessPoolExecutor
    from .frames import ASM, Kinematics, write
    from .poses import presets
    from sys import argv

    poses = presets(Kinematics())
    labels = argv[1:] or list(poses)
    with ProcessPoolExecutor(max_workers=3) as pool:
        rows = dict(zip(labels, pool.map(fit, labels), strict=True))
    if any(r["escaped_mm3"] for r in rows.values()):
        raise SystemExit("A rigid body protrudes through the cover")
    if set(labels) == set(poses):
        write(ASM / "cover_fit.json", rows)
