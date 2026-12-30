"""Replay the free-body grip against all installed contact pads and hard geometry.

The MuJoCo contact patches use a small set of independent compliance coordinates.
These checks evaluate the *actual* solids at the loaded angles; the motion study
does not use the solids to prevent overlap. Dimensions in mm throughout.
"""

import argparse

import numpy as np
from scipy.spatial.transform import Rotation

from ...check import Interference
from ...frames import write
from ..sim.model import DIGITS
from ..study.contact import Case, crown, trial
from ..study.fit import face_gap
from .assembly import BUILD, FLEXIBLE, make, rigid_items
from .routing import route


def configured(q):
    down = Rotation.from_quat(q[22:], scalar_first=True).as_matrix()
    return {
        n: np.rad2deg(q[4 * i : min(19, 4 * i + 4)]) for i, n in enumerate(DIGITS)
    }, (
        q[19:22] * 1000.0,
        -down[:, 2],
        down[:, :2].T,
    )


def distance(m, t, frame, allowance=0.0):
    # The transform is rigid. Work in mesh coordinates to avoid moving the shape.
    origin, axis, basis = frame
    local = (t[:3, :3].T @ (origin - t[:3, 3]), t[:3, :3].T @ axis, basis @ t[:3, :3])
    return float(face_gap(m.vertices, m.faces, local) - allowance)


def check(data, parts, case):
    h = route.kin()
    rigid = Interference(rigid_items(parts))
    seated = Interference(rigid_items(parts))
    hard, soft = {}, {}
    trace = data["trace"]
    snapshots = sorted(
        {0, 1, 2, 3, 4, 5, 7, 10, 15, 20, *range(40, len(trace), 100), len(trace) - 1}
    )
    worst = {}
    for idx in snapshots:
        if idx >= len(trace):
            continue
        tick, *_ = trace[idx]
        qi = trace[idx][5]
        pose, frame = configured(qi)
        transform = h.world(pose) @ h.neutral_inv
        rigid.place(transform)
        rigid.rigid(round(float(tick), 4), False)
        # Inspect the same bend angles at rigid hard stops separately. This
        # distinguishes movement of compliant supports from collisions away
        # from their bearing faces. Keep *all* original deformations in report.
        true_pose = {n: q.copy() for n, q in pose.items()}
        for n in DIGITS[:4]:
            true_pose[n][0] = case.lock_deg
        true_pose["thumb"][0] = min(true_pose["thumb"][0], case.thumb_stop_deg)
        seated.place(h.world(true_pose) @ h.neutral_inv)
        seated.rigid(round(float(tick), 4), False)
        for key, (group, b, m) in parts.items():
            gap = distance(m, transform[b], frame, 0.5 * case.diameter_error_mm)
            result = soft if group in FLEXIBLE else hard
            if key not in result or gap < result[key]["gap_mm"]:
                result[key] = {"gap_mm": round(gap, 5), "at_s": round(float(tick), 5)}
        worst[round(float(tick), 4)] = {n: p.round(4) for n, p in pose.items()}

    def order(v):
        return dict(sorted(v.items(), key=lambda p: p[1]["gap_mm"]))

    hard = order(hard)
    soft = order(soft)
    foam_room = {}
    for name, v in soft.items():
        if not name.startswith("pad_") and name != "palm_face":
            continue
        b = parts[name][1]
        foam_room[name] = round(crown(b, case.foam)[1] + v["gap_mm"] - case.film_mm, 4)
    anchors = (
        {f"{n}_base/palm_10" for n in DIGITS[:4]}
        | {f"{n}_splay_lock/{n}_base" for n in DIGITS[:4]}
        | {"thumb_carrier/palm_10"}
    )
    surface_clashes = [n for n in rigid.errors if n not in anchors]
    return {
        "samples": rigid.count["poses"],
        "peak_drift_deg": data["max_angle_change_deg"],
        "min_mm": next(iter(hard.values()))["gap_mm"],
        "closest_rigid": dict(list(hard.items())[:10]),
        "uncompressed_soft": soft,
        "overlaps": rigid.errors,
        "non_bearing_collisions": surface_clashes,
        "rigid_stop_replay": seated.errors,
        "foam_room_mm": foam_room,
        "angles_deg": worst,
        "hold_s": data["simulated_s"],
    }


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--duration", type=float, default=30)
    args = p.parse_args()
    case = Case()
    z = trial(case, duration=args.duration, detail=True)
    result = check(z, make(True), case)
    print(
        result["samples"],
        result["min_mm"],
        list(result["uncompressed_soft"].items())[:4],
        len(result["overlaps"]),
    )
    write(BUILD / "loaded.json", result)
