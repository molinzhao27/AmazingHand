"""Lines through the rounded trial lips, checked against the trial solids.

python -m hardware.wear.lips && python -m hardware.wear.trial     # 30 s + 15 s, writes trial.json
"""

import itertools
import sys
from concurrent.futures import ProcessPoolExecutor

import igl
import numpy as np
import trimesh as tm

from hardware.cords import length
from hardware.frames import BUILD, NAMES, ROOT, Kinematics, write
from hardware.parts import load_interfaces
from hardware.poses import presets
from hardware.transmission.budget import LOADS
from hardware.wear import lips, paths
from hardware.wear.sweep import SIDE_N, by_guide, dense
from rig import apply

SHARP = 0.1  # assumed radius of a printed, deburred "sharp" rim


def finger(n):
    h = Kinematics(load_interfaces())
    ps = {k: v[n] for k, v in presets(h).items()}
    lo, hi = h.interfaces[n]["limits"]
    if n != "thumb":
        ps |= {f"limit {q}": np.array(q, float) for q in itertools.product((lo, hi), (0, 90), (0, 100), (0, 75))}
    meshes = {}
    for f in (BUILD / "wear/trial").glob("*.npz"):
        if f.stem.split("_")[0] in (n, "palm"):
            with np.load(f) as z:
                m = tm.Trimesh(z["v"], z["f"], process=False)
                tree = igl.AABB()
                tree.init(m.vertices, m.faces)
                meshes[f.stem] = int(z["bone"]), m, tree
    out = {}
    for kind in ("flex", "side"):
        key = f"{n}_{kind}"
        load = LOADS[key][1] if kind == "flex" else SIDE_N
        near, turn, stroke = (9.0, "", ""), {}, {}
        for label, q in ps.items():
            pose = {**h.rest, n: q}
            T = h.transforms(pose)
            sizes = []
            for trial in (False, True):
                rr, p, _ = paths.solve(h, key, pose, trial)
                sizes.append(length(p))
                for g, a in by_guide(rr, paths.turns(p)).items():
                    turn.setdefault(g, [0, 0])
                    turn[g][trial] = max(turn[g][trial], a)
            stroke[label] = sizes
            pts = dense(p)
            for name, (bone, m, tree) in meshes.items():
                x = apply(np.linalg.inv(T[bone]), pts)
                d = np.sqrt(tree.squared_distance(m.vertices, m.faces, x)[0])
                if name == "palm_heel":  # the block is cropped at y = 16
                    d = d[x[:, 1] < 14.5]
                if d.min() < near[0]:
                    near = float(d.min()), name, label
        s = np.array([v for k, v in stroke.items() if "limit" not in k])
        arcs = {r.guide: r.edge for r in paths.rounded(h, key) if r.edge}
        out[key] = {
            "least_centre_distance_mm": near,
            "preset_stroke_mm": dict(zip(("sharp", "rounded"), np.ptp(s, axis=0).round(2).tolist())),
            "lips": {
                g: {
                    "lip_radius_mm": e,
                    "wrap_deg_sharp_rounded": np.round(turn[g], 1),
                    "mean_pressure_mpa_sharp": round(load / (2 * paths.LINE * SHARP), 1),
                    "mean_pressure_mpa_rounded": round(load / (2 * paths.LINE * e), 1),
                }
                for g, e in arcs.items()
            },
        }
    return out


def clash(n):
    """Overlap between neighbouring trial links, each joint from straight to its limit."""
    from check_assembly import solid

    h = Kinematics(load_interfaces())
    chain = [f"{n}_{k}" for k in ("base", "proximal", "middle", "distal")]
    body, bone = {}, {}
    for k in chain:
        with np.load(BUILD / f"wear/trial/{k}.npz") as z:
            body[k], bone[k] = solid(tm.Trimesh(z["v"], z["f"], process=False)), int(z["bone"])
    worst = 0.0
    for j, limit in enumerate((90, 100, 75)):
        for a in np.r_[np.arange(0, limit, 10), limit]:
            q = h.rest[n].copy()
            q[1 + j] = a
            T = h.transforms({**h.rest, n: q})
            x, y = (body[k].transform(T[bone[k]][:3]) for k in chain[j : j + 2])
            worst = max(worst, (x ^ y).volume())
    return n, worst


def main():
    lines = {}
    with ProcessPoolExecutor(5) as pool:
        for o in pool.map(finger, NAMES):
            lines |= o
        overlap = dict(pool.map(clash, NAMES[:4]))
    print("overlap mm3", overlap)
    if max(overlap.values()) > 1e-3 or min(v["least_centre_distance_mm"][0] for v in lines.values()) < 0.2:
        print("CHECK FAILED")
    if "--dry" in sys.argv:
        for k, v in lines.items():
            print(k, v["least_centre_distance_mm"], v["preset_stroke_mm"])
        return
    for k, v in lines.items():
        print(k, v["least_centre_distance_mm"], v["preset_stroke_mm"], {g: list(x["wrap_deg_sharp_rounded"]) for g, x in v["lips"].items()})
    write(ROOT / "wear/trial.json", {
        "scope": "Rounded trial lips, not in the hand. Pressure is assumed load / (line width x lip radius); the sharp rim is ASSUMED 0.1 mm.",
        "neighbour_overlap_mm3": overlap,
        "lines": lines,
    })


if __name__ == "__main__":
    main()
