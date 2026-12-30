"""Move the hand and make sure the soft pieces never touch another part, a line, each other, or the bottle.

    python check_fillers.py [--cache DIR]     # about 40 s on two processes, exits 1 on a failure

Foam is treated as rigid at full thickness and 0.24 mm is kept for two film layers. Writes clearance.json.
"""
import twocores  # noqa: F401  isort: skip
import itertools
import json
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np
import trimesh as tm

from geometry import (CACHE, CAD, HERE, JOINT_LIMITS, KIN, LINES, LINKS, NAMES, TARGET, bodies, check_cache, lines, part,
                      path_poses, plain, poses, signed, to_line)
from hardware.anchors import INDEX_STOP

FILM = 0.24
PASS = {"moving_part": 1.0, "line": 1.0, "between_fillers": 1.0, "own_joint_sweep": 1.0}
CH = json.loads((HERE / "changes.json").read_text())
MESH = {n: tm.load_mesh(HERE / r["stl"]) for n, r in CH.items()}


def cloud(m):
    p, _ = tm.sample.sample_surface_even(m, 1500, seed=2)
    return np.concatenate([m.vertices[:: max(1, len(m.vertices) // 1200)], p])


P = {n: cloud(m) for n, m in MESH.items()}


def nearest(p, T, own):
    """Smallest signed distance from points (world) to every other bone."""
    best, who = 99.0, None
    for b, m in bodies().items():
        if b == own:
            continue
        x = tm.transform_points(p, np.linalg.inv(T[b]))
        k = np.all((x > m.bounds[0] - 4) & (x < m.bounds[1] + 4), axis=1)
        if k.any():
            d = signed(x[k], m).min()
            if d < best:
                best, who = float(d), b
    return best, who


def one(job):
    label, q = job
    T, out = KIN.transforms(q), {}
    route = list(lines(q).values())
    for n, r in CH.items():
        w = tm.transform_points(P[n], T[r["bone"]])
        d, who = nearest(w, T, r["bone"])
        line = min(to_line(w, v).min() for v in route)
        pair = min([float(signed(tm.transform_points(w, np.linalg.inv(T[CH[k]["bone"]])), MESH[k]).min())
                    for k in CH if CH[k]["bone"] != r["bone"]], default=99.0)
        out[n] = (d, who, float(line), pair)
    return label, out


def own_sweep(job):
    """Every corner and several middles of the digit's own bends, wider than the routes use."""
    n, digit = job
    b, best = CH[n]["bone"], 99.0
    for q in itertools.product(*[np.linspace(0, lim, 5) for lim in JOINT_LIMITS[digit]]):
        pose = {k: v.copy() for k, v in KIN.rest.items()}
        pose[digit][1:] = q
        if digit == "index":
            pose[digit][1] = max(q[0], INDEX_STOP)
        T = KIN.transforms(pose)
        w = tm.transform_points(P[n], T[b])
        for o in LINKS[digit] + [0, 13, 16]:
            if o != b:
                m = bodies()[o]
                x = tm.transform_points(w, np.linalg.inv(T[o]))
                k = np.all((x > m.bounds[0] - 4) & (x < m.bounds[1] + 4), axis=1)
                if k.any():
                    best = min(best, float(signed(x[k], m).min()))
    return n, best


def shape(_):
    """How far a filler plus film reaches past the approved outline and past the bottle wall."""
    skin, out = {}, {}
    for k in ("rest", "straight", "spread", "curl", "folded", "fist"):
        with np.load(CACHE / f"skin_{k}.npz") as f:
            s = tm.Trimesh(f["v"], f["f"], process=False)
        T = KIN.transforms(poses()[k])
        for n, r in CH.items():
            w = tm.transform_points(P[n][::2], T[r["bone"]])
            skin.setdefault(n, {})[k] = float(signed(w, s).max()) + FILM / 2
    T = KIN.transforms(poses()["bottle"])
    c, a = np.array(TARGET["center_mm"]), np.array(TARGET["axis_down"])
    for n, r in CH.items():
        w = tm.transform_points(P[n], T[r["bone"]]) - c
        out[n] = float(np.linalg.norm(w - (w @ a)[:, None] * a, axis=1).min() - TARGET["diameter_mm"] / 2)
    return {"past_outline_mm": skin, "gap_to_bottle_mm": out}


def main():
    check_cache()
    jobs = path_poses(5)
    with ProcessPoolExecutor(2) as pool:
        sweep = [pool.submit(own_sweep, j) for j in (("wrap_index", "index"), ("wrap_thumb", "thumb"), ("patch_heads", "thumb"), ("patch_nuts", "thumb"))]
        moves = [pool.submit(one, j) for j in jobs]
        looks = pool.submit(shape, None)
        moves, sweep, looks = [m.result() for m in moves], dict(s.result() for s in sweep), looks.result()
    out = {"poses": len(jobs), "film_allowance_mm": FILM, "pieces": {}}
    for n in CH:
        rows = [(m[1][n], m[0]) for m in moves]
        near = min(rows, key=lambda r: r[0][0])
        out["pieces"][n] = {"moving_part": near[0][0], "at": near[1], "bone": near[0][1], "line": min(r[0][2] for r in rows),
                            "between_fillers": min(r[0][3] for r in rows), "own_joint_sweep": sweep[n],
                            "past_outline_mm": looks["past_outline_mm"][n], "gap_to_bottle_mm": looks["gap_to_bottle_mm"][n],
                            "own_part_overlap_mm": float(max(0, -signed(P[n], bodies()[CH[n]["bone"]]).min()))}
    out["limits"] = PASS
    bad = [f"{n} {k} {v[k]:.2f}" for n, v in out["pieces"].items() for k in PASS if v[k] < PASS[k]]
    bad += [f"{n} overlaps its own part" for n, v in out["pieces"].items() if v["own_part_overlap_mm"] > 0.1]
    out["passed"] = not bad
    (HERE / "clearance.json").write_text(json.dumps(plain(out), indent=1) + "\n")
    for n, v in plain(out["pieces"]).items():
        print(n, v)
    if bad:
        sys.exit("FAILED: " + "; ".join(bad))
    print("passed", len(jobs), "poses")


if __name__ == "__main__":
    main()
