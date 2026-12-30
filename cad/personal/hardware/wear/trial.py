"""Lines through the rounded lips, checked against the STEP assembly.

python -m hardware.wear.trial     # after hardware.wear.sweep, writes trial.json
"""

import itertools
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from hardware.cords import length
from hardware.frames import JOINT_LIMITS, NAMES, ROOT, Kinematics, write
from hardware.parts import load_interfaces
from hardware.poses import presets
from hardware.transmission.budget import LOADS
from hardware.wear import solids, paths
from hardware.wear.sweep import PARTS, SIDE_N, by_guide, dense
from hardware.anchors import extension_limit

SHARP = 0.1  # assumed radius of a printed, deburred "sharp" rim


def finger(n):
    h = Kinematics(load_interfaces())
    ps = {k: v[n] for k, v in presets(h).items()}
    lo, hi = h.interfaces[n]["limits"]
    bounds = [(max(0, extension_limit(n, j)), v) for j, v in enumerate(JOINT_LIMITS[n])]
    ps |= {
        f"limit {q}": np.array(q, float) for q in itertools.product((lo, hi), *bounds)
    }
    names = ["palm_10", *(f"{n}_{k}" for k in PARTS if n != "thumb" or k != "middle")]
    if n == "thumb":
        names.append("thumb_carrier")
    clearance = solids.Clearance(names)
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
            d, who = clearance(pts, T)
            at = d.argmin()
            if d[at] < near[0]:
                near = float(d[at]), who[at], label
        s = np.array([v for k, v in stroke.items() if "limit" not in k])
        arcs = {r.guide: r.edge for r in paths.rounded(h, key) if r.edge}
        out[key] = {
            "least_centre_distance_mm": near,
            "preset_stroke_mm": dict(
                zip(("sharp", "rounded"), np.ptp(s, axis=0).round(2).tolist())
            ),
            "lips": {
                g: {
                    "lip_radius_mm": e,
                    "wrap_deg_sharp_rounded": np.round(turn[g], 1),
                    "mean_pressure_mpa_sharp": round(
                        load / (2 * paths.LINE * SHARP), 1
                    ),
                    "mean_pressure_mpa_rounded": round(load / (2 * paths.LINE * e), 1),
                }
                for g, e in arcs.items()
            },
        }
    return out


def clash(n):
    """Overlap between neighbouring STEP links, each joint from straight to its limit."""
    from check_assembly import solid

    h = Kinematics(load_interfaces())
    chain = [f"{n}_{k}" for k in ("base", "proximal", "middle", "distal")]
    body, bone = {}, {}
    for k, (b, m) in solids.cached_meshes(chain).items():
        body[k], bone[k] = solid(m), b
    worst = 0.0
    for j, limit in enumerate((90, 100, 75)):
        for a in np.r_[np.arange(max(0, extension_limit(n, j)), limit, 10), limit]:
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
    failed = (
        max(overlap.values()) > 1e-3
        or min(v["least_centre_distance_mm"][0] for v in lines.values()) < 0.2
    )
    if failed:
        print(
            "CHECK FAILED", {n: v["least_centre_distance_mm"] for n, v in lines.items()}
        )
    if "--dry" in sys.argv:
        for k, v in lines.items():
            print(k, v["least_centre_distance_mm"], v["preset_stroke_mm"])
        return
    for k, v in lines.items():
        print(
            k,
            v["least_centre_distance_mm"],
            v["preset_stroke_mm"],
            {g: list(x["wrap_deg_sharp_rounded"]) for g, x in v["lips"].items()},
        )
    if failed:
        raise ValueError("Investigate guide contact before exporting")
    write(
        ROOT / "wear/trial.json",
        {
            "scope": "Rounded guides checked on hand_10.step. Sharp bores are a comparison model. Pressure is assumed load / (line width x lip radius); the sharp rim is ASSUMED 0.1 mm.",
            "neighbour_overlap_mm3": overlap,
            "lines": lines,
        },
    )


if __name__ == "__main__":
    main()
