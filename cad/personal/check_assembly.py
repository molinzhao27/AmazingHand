"""Rigid part interference and outer-envelope accommodation at standard poses."""

from itertools import combinations
import json
import manifold3d as mf
import numpy as np
from components import Components
from rig import HERE, NAMES
from surface import Skin


def intersections(c, poses):
    # Common parts only need testing once. The pin and its press bore
    # have the same nominal diameter and slightly different tessellations.
    base = {}
    for n, m in c.meshes.items():
        s = mf.Manifold(
            mf.Mesh64(np.array(m.vertices), np.array(m.faces, dtype=np.uint64))
        )
        assert s.status() == mf.Error.NoError, (n, s.status())
        base[n] = s
    hits = {}
    for pose in poses:
        transforms = c.transforms(pose)
        group = {
            n: m.transform(transforms[c.meta[n]["bone"]][:3, :])
            for n, m in base.items()
        }
        bounds = {n: np.array(m.bounding_box()).reshape(2, 3) for n, m in group.items()}
        for a, b in combinations(group, 2):
            ma, mb = c.meta[a], c.meta[b]
            if (
                ma["kind"] == mb["kind"] == "line"
                and a.split("_")[0] == b.split("_")[0]
            ):
                # Segments of a continuous line share a bead at the elbow.
                continue
            if pose != "rest" and ma["bone"] == mb["bone"]:
                continue
            lo = np.maximum(bounds[a][0], bounds[b][0])
            hi = np.minimum(bounds[a][1], bounds[b][1])
            if (lo >= hi - 1e-4).any():
                continue
            if (
                "pin" in (ma["kind"], mb["kind"])
                and a.split("_")[0] == b.split("_")[0]
                and "M2" not in (ma["kind"], mb["kind"])
            ):
                continue
            overlap = (group[a] ^ group[b]).volume()
            if overlap > 0.001:
                key = f"{a}/{b}"
                print(str(pose), key, round(overlap, 4), flush=True)
                hits[key] = max(hits.get(key, 0), round(overlap, 5))
    return hits


def solid(m):
    result = mf.Manifold(
        mf.Mesh64(np.array(m.vertices), np.array(m.faces, dtype=np.uint64))
    )
    if result.status() != mf.Error.NoError:
        raise ValueError(result.status())
    return result


def pair_sweep(c, count=21, cutoff=10.0):
    """Each moving digit follows its existing rest-to-curl arc independently.
    This only compares moving solids across different digits, not fabric.
    """
    grids = [c.transforms(("rest", "curl", u)) for u in np.linspace(0, 1, count)]
    clouds = {n: [] for n in NAMES}
    for name, info in c.meta.items():
        if info["bone"] == 0:
            continue
        shape = solid(c.meshes[name])
        for k, T in enumerate(grids):
            moved = shape.transform(T[info["bone"]][:3])
            low, high = np.array(moved.bounding_box()).reshape(2, 3)
            clouds[name.split("_")[0]].append((name, k, moved, low, high))
    out = {"positions_per_digit": count, "capped_at_mm": cutoff, "pairs": {}}
    for a, b in combinations(NAMES, 2):
        best = cutoff
        record = {}
        starters = clouds[b]
        low = np.stack([r[3] for r in starters])
        high = np.stack([r[4] for r in starters])
        for first, i, sa, lo, hi in clouds[a]:
            nearest = np.maximum(np.maximum(low - hi, lo - high), 0)
            for j in np.where(np.einsum("ij,ij->i", nearest, nearest) < best * best)[0]:
                second, k, sb, _, _ = starters[j]
                g = sa.min_gap(sb, best)
                if g < best:
                    best = g
                    record = {
                        "links": [first, second],
                        "fractions": [
                            round(i / (count - 1), 3),
                            round(k / (count - 1), 3),
                        ],
                    }
        out["pairs"][a + "/" + b] = dict(mm=round(best, 4), **record)
        print(a, b, out["pairs"][a + "/" + b], flush=True)
    return out


def skin_check(m):
    import pymeshlab as ml

    if not m.is_volume or m.euler_number != 2 or m.body_count != 1:
        raise ValueError("Expected a closed, connected hand")
    ms = ml.MeshSet()
    ms.add_mesh(ml.Mesh(m.vertices, m.faces))
    ms.compute_selection_by_self_intersections_per_face()
    crossing = ms.current_mesh().face_selection_array().sum()
    if crossing:
        raise ValueError(f"{crossing} self-intersecting faces")


def main():
    from drape import Cover
    from rig import Hand

    c = Components()
    s = Skin.read(c.hand, HERE / "out/slim.npz")
    cover = Cover(s)
    for h in [s, Skin.read(Hand("photo"), HERE / "out/photo.npz")]:
        for name in h.hand.poses:
            skin_check(h.at(name))
        for other in ("curl", "relaxed", "spread", "easy"):
            for a in (0.25, 0.5, 0.75):
                skin_check(h.at(("rest", other, a)))
    poses = ["rest", *(("rest", "curl", i / 10) for i in range(1, 11))]
    report = {
        "poses": len(poses),
        "independent_moving_parts": pair_sweep(c),
        "interference_mm3": intersections(c, poses),
        "wrist_cut_excluded_mm": 0.20,
        "outside_mm3": {},
    }
    for i, p in enumerate(poses):
        mesh = cover.at(i / 10)
        skin_check(mesh)
        envelope = solid(mesh)
        outside = {}
        for name, part in c.placed(p).items():
            kind = c.meta[name]["kind"]
            if kind in ("wrist", "line"):
                continue
            item = solid(part)
            if kind == "palm":
                item = item.trim_by_plane((0, 1, 0), 0.20)
            v = (item - envelope).volume()
            if v > 1e-4:
                outside[name] = round(v, 5)
        print("curl", i / 10, "outside", outside, flush=True)
        if outside:
            report["outside_mm3"][str(i / 10)] = outside
    path = HERE / "assembly/check.json"
    path.write_text(json.dumps(report, indent=2) + "\n")
    if (
        report["interference_mm3"]
        or report["outside_mm3"]
        or min(
            row["mm"] for row in report["independent_moving_parts"]["pairs"].values()
        )
        <= 0
    ):
        raise SystemExit("Review assembly/check.json before exporting")


if __name__ == "__main__":
    main()
