"""Measure the built pad against the hand, its fourteen lines, its motion and the bottle.

    HAND_CACHE=/path/to/cad/personal/out python check.py [options]     # about a minute on two cores

    --lines new.json   replaces or adds line routes: {"index_assist": [[x, y, z], ...], ...} in rest mm,
                       or {"poses": {"grip": {...}, "fist": {...}}} for routes that move with the hand
    --changes dir/changes.json   parts another change adds, unites or replaces. Repeatable. Subtractions are
                       ignored, which can only make the reported gaps smaller than the real ones

With an option the result is only printed. Without one it is saved as report.json.

Other code can call clearance(points, ...) with its own point cloud. Exits 1 on a failure.
"""
import argparse
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import trimesh as tm
from scipy.spatial import cKDTree

import scene
from scene import GRIP, HERE, KIN, LINES, P, POSES, assist_routes, bodies, bottle, motion, routes, sd, skin_for, sweep

CORD = 0.25


def segments(p, line):
    best = np.full(len(p), np.inf)
    for a, b in zip(line[:-1], line[1:]):
        v = b - a
        if v @ v > 1e-10:
            t = np.clip((p - a) @ v / (v @ v), 0, 1)
            best = np.minimum(best, np.linalg.norm(p - a - t[:, None] * v, axis=1))
    return best


def all_routes(name, pose, extra=None):
    out = {**routes(KIN, LINES, pose), **assist_routes(pose)}
    if extra:
        moving = extra.get("poses")
        out.update({k: np.array(v, float) for k, v in ((moving or {}).get(name.split(">")[-1].split()[0], {}) if moving else extra).items()})
    return out


def _one(job):
    """Nearest moving surface (signed, exact mesh) and nearest line surface for one pose."""
    p, close, name, pose, parts, extra = job
    T = KIN.transforms(pose)
    move, who = np.inf, ""
    for n, (b, m) in parts.items():
        q = tm.transform_points(close, np.linalg.inv(T[b]))
        q = q[np.all((q > m.bounds[0] - 3) & (q < m.bounds[1] + 3), axis=1)]
        if len(q):
            d = float(sd(q, m).min())
            if d < move:
                move, who = d, n
    line = {k: float(segments(p, v).min()) - CORD for k, v in all_routes(name, pose, extra).items()}
    return name, move, who, line


def clearance(points, parts, poses, extra=None, pool=None):
    """Worst clearances of a point cloud fixed to the palm.

    points: N x 3, rest mm. parts: {name: (bone, mesh)}, bone 0 is ignored here. poses: {name: pose}.
    A swept cloud of the hand picks the points within 3.5 mm of anything moving. Those get the exact signed
    distance, so a reported moving distance is exact below 3 mm and otherwise only means "more than 3".
    """
    moving = {k: v for k, v in parts.items() if v[0]}
    near = cKDTree(sweep(moving, poses)[0]).query(points, distance_upper_bound=3.5)[0] < 3.5
    jobs = [(points, points[near], n, q, moving, extra) for n, q in poses.items()]
    rows = list((pool.map if pool else map)(_one, jobs))
    m = min(rows, key=lambda r: r[1])
    keys = set().union(*(r[3] for r in rows))
    lines = {k: min((r[3][k], r[0]) for r in rows if k in r[3]) for k in sorted(keys)}
    return {"moving_mm": m[1], "moving_part": m[2], "moving_pose": m[0],
            "line_mm": {k: round(v[0], 2) for k, v in lines.items()},
            "line_worst": min((v[0], k, v[1]) for k, v in lines.items())}


def cloud(m, step=0.8):
    """Vertices plus an even surface sample, about one point per step squared."""
    return np.concatenate([scene.thin(np.asarray(m.vertices), 0.3), m.sample(int(m.area / step ** 2), seed=2)])


def insertion(p, parts, name):
    """Push the pad straight in from 24 mm out, hand still. The fork's own rod snap is reported apart."""
    pose, T = POSES[name], KIN.transforms(POSES[name])
    lines = all_routes(name, pose)
    low = {"moving": np.inf, "line": np.inf, "palm": np.inf}
    for s in np.r_[0:6:1.0, 6:25:2.0]:
        q = p - [0, 0, s]
        for b, m in parts.values():
            r = tm.transform_points(q, np.linalg.inv(T[b]))
            r = r[np.all((r > m.bounds[0] - 3) & (r < m.bounds[1] + 3), axis=1)]
            if len(r):
                k = "moving" if b else "palm"
                low[k] = min(low[k], float(sd(r, m).min()))
        low["line"] = min(low["line"], min(float(segments(q, v).min()) for v in lines.values()) - CORD)
    return low


def contact(face):
    """How the bottle meets the EVA, and how far it must settle past the fitted pose to carry on the pad."""
    c = np.array(scene.TARGET["center_mm"])
    p = face.sample(60000, seed=3)
    a = np.array(scene.TARGET["axis_down"]) / np.linalg.norm(scene.TARGET["axis_down"])
    push = np.array([0, 0, 1.0]) - a[2] * a
    push /= np.linalg.norm(push)
    gap = bottle(p)
    first = p[gap.argmin()]
    rows = {}
    for load_depth in (0.25, 0.5, 1.0):
        settle = gap.min() + load_depth
        near = bottle(p - push * settle) < 0
        q = p[near]
        rows[str(load_depth)] = {"mm2": round(float(near.mean() * face.area), 0),
                                 "x": np.round([q[:, 0].min(), q[:, 0].max()], 1).tolist(), "y": np.round([q[:, 1].min(), q[:, 1].max()], 1).tolist()}
    s = skin_for("grip")
    v = s.vertices[(s.vertices[:, 1] > 60) & (s.vertices[:, 1] < 86) & (s.vertices[:, 2] < -8) & (s.vertices[:, 0] > -30)]
    t = np.array([32.0, 81.0, -16.7])
    return {"gap_at_fitted_pose_mm": float(gap.min()), "first_touch_xyz": first.round(1).tolist(),
            "fitted_skin_gap_mm": float(bottle(v).min()), "bottle_centre_mm": c.tolist(),
            "patch_when_face_squashed_mm": rows, "target_xyz": t.tolist(),
            "target_to_face_mm": float(np.linalg.norm(p - t, axis=1).min())}


def support(face, parts):
    """Gap behind the fitted palm skin in the rest shape, bare and with the pad (same region as the old liner check)."""
    s = skin_for("rest")
    v, n = s.vertices, s.vertex_normals
    area = np.zeros(len(v))
    np.add.at(area, s.faces.ravel(), np.repeat(s.area_faces / 3, 3))
    sel = (v[:, 1] > 6) & (v[:, 1] < 86) & (n[:, 2] < -0.5) & (v[:, 0] > -27)
    w, out = area[sel], {}
    bare = np.min([sd(v[sel], m) for _, m in parts.values()], 0)
    for k, d in (("bare", bare), ("pad", np.minimum(bare, sd(v[sel], face)))):
        o = np.argsort(d)
        out[k] = {"median_mm": round(float(d[o][np.searchsorted(np.cumsum(w[o]), w.sum() / 2)]), 2), "deepest_mm": round(float(d.max()), 2),
                  "cm2_deeper_than_1mm": round(float(w[d > 1].sum() / 100), 1), "cm2_deeper_than_6mm": round(float(w[d > 6].sum() / 100), 1)}
    out["region_cm2"] = round(float(w.sum() / 100), 1)
    on = sd(v[sel], face)
    held = np.abs(on) < 0.6
    out["skin_within_0p6mm_of_face_cm2"] = round(float(w[held].sum() / 100), 1)
    out["face_above_skin_max_mm"] = round(float(-on.min()), 2)
    return out


def with_changes(parts, files):
    """Apply other changes.json files, meshes in assembled rest mm next to each file."""
    out = dict(parts)
    for f in map(Path, files):
        for n, c in json.loads(f.read_text()).items():
            if c["op"] == "subtract":
                continue
            if c["op"] == "replace" and n not in out:
                raise SystemExit(f"{f}: nothing called {n} to replace")
            out[n if c["op"] == "replace" else f"{f.parent.name}/{n}"] = (c["bone"], tm.load_mesh(f.parent / c["stl"]))
    return out


def plain(v):
    if isinstance(v, dict):
        return {k: plain(x) for k, x in v.items()}
    if isinstance(v, (list, tuple, np.ndarray)):
        return [plain(x) for x in v]
    return round(float(v), 3) if isinstance(v, (float, np.floating)) else v


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--lines")
    ap.add_argument("--changes", action="append", default=[])
    a = ap.parse_args()
    parts = with_changes(bodies(), a.changes)
    extra = json.load(open(a.lines)) if a.lines else None
    core, face = (tm.load_mesh(HERE / "stl" / f"palm_{k}.stl") for k in ("core", "face"))
    cp, fp = cloud(core), cloud(face)
    poses = motion(10)
    still = {n: m for n, (b, m) in parts.items() if b == 0}
    with ProcessPoolExecutor(2) as pool:
        r = {"assist_routes": "hardware/assist" if scene.ASSIST else "copy in params.json", "poses": len(poses), "points": [len(cp), len(fp)],
             "core": clearance(cp, parts, poses, extra, pool), "face": clearance(fp, parts, poses, extra, pool)}
        sides = dict(zip(("rest", "straight"), pool.map(insertion, [scene.thin(cp, 1.0)] * 2, [parts] * 2, ("rest", "straight"))))
    f = P["fork"]
    rod = np.abs(cp[:, 0] - f["x"]) < f["width"] / 2 + 0.6
    rod &= cp[:, 2] > -2
    r["core_to_fixed_mm"] = {n: float(sd(cp, m).min()) for n, m in still.items() if np.all(m.bounds[0] < core.bounds[1] + 5) and np.all(m.bounds[1] > core.bounds[0] - 5)}
    r["face_to_fixed_mm"] = min(float(sd(fp, m).min()) for m in still.values())
    r["fork_to_rod_mm"] = float(sd(cp[rod], parts["palm_10"][1]).min())
    r["core_into_face_mm"] = float(sd(cp, face).min())
    r["slide_in"] = sides
    if not (a.lines or a.changes):
        r["bottle"] = contact(face)
        r["skin_support"] = support(face, parts)
    r = plain(r)
    ok = {"moving parts stay 1.2 mm off": min(r["core"]["moving_mm"], r["face"]["moving_mm"]) >= 1.2,
          "all lines stay 1.5 mm off": min(r["core"]["line_worst"][0], r["face"]["line_worst"][0]) >= 1.5,
          "no overlap with the frame": min(r["core_to_fixed_mm"].values()) >= 0.05 and r["face_to_fixed_mm"] > 0.1,
          "face sits on the core": r["core_into_face_mm"] > -0.1,
          "slides in past lines and fingers": all(s["line"] > 1 and s["moving"] > 0.8 for s in sides.values()),
          "only the fork catch touches on the way in": all(-(f["catch"] - f["gap"]) - 0.1 < s["palm"] for s in sides.values()),
          "bottle reaches the pad within 1 mm": "bottle" not in r or r["bottle"]["gap_at_fitted_pose_mm"] < 1.0}
    r["passed"] = ok
    print(json.dumps(r, indent=1))
    if not (a.lines or a.changes):
        (HERE / "report.json").write_text(json.dumps(r, indent=1) + "\n")
    if not all(ok.values()):
        sys.exit("FAILED: " + "; ".join(k for k, v in ok.items() if not v))


if __name__ == "__main__":
    main()
