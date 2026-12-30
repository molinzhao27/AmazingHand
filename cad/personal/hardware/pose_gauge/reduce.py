"""Turn readings into travel, friction and joint angles. From cad/personal:

    python -m hardware.pose_gauge.reduce pulls my_pulls.csv    # copy of pulls_template.csv
    python -m hardware.pose_gauge.reduce photo my_photo.csv    # copy of photo_template.csv, pixels from any image viewer
"""

import csv
import json
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

from hardware.pose_gauge import limits as L
from hardware.pose_gauge.projection import CAMERA, CARD_X, angles_from

HERE = Path(__file__).resolve().parent
CARD, POINTS = ("A", "B", "C", "D"), ("mcp", "pip", "dip", "dot")
FIELDS = ("rest_pulling_n", "full_mm", "full_n", "rest_easing_n", "released_mm")


def homography(src, dst):
    rows = []
    for (x, y), (u, v) in zip(src, dst):
        rows += [[x, y, 1, 0, 0, 0, -u * x, -u * y, -u], [0, 0, 0, x, y, 1, -v * x, -v * y, -v]]
    a = np.array(rows, float)
    scale = np.abs(a).max(0)
    return (np.linalg.svd(a / scale)[2][-1] / scale).reshape(3, 3)


def warp(h, pts):
    p = np.c_[np.asarray(pts, float), np.ones(len(pts))] @ h.T
    return p[:, :2] / p[:, 2:]


def photo_angles(pixels, card):
    """Angles from the palm line and the pin's distance from the crossing, from pixels of A B C D and the four points."""
    src = np.array([pixels[k] for k in CARD], float)
    dst = np.array([card["marks_zy"][k] for k in CARD], float)
    sides = np.roll(src, -1, axis=0) - src
    dx, dy = sides.T
    if np.any(dx * np.roll(dy, -1) - dy * np.roll(dx, -1) <= 0):
        raise ValueError("A B C D must run clockwise in an unmirrored photo, pixels counted down from the top left")
    seen = warp(homography(src, dst), [pixels[k] for k in POINTS])
    if not np.isfinite(seen).all() or np.any(np.linalg.norm(np.diff(seen, axis=0), axis=1) < 1):
        raise ValueError("Use four distinct joint and dot positions inside the gauge")
    return angles_from(seen), float(np.linalg.norm(seen[0] - card["knuckle_pin_zy"]))


def camera_error(scene, off=30.0, near=0.7, far=1.5):
    """Worst joint-angle error of a perfect photo with the lens off the pin's axis and at another distance."""
    worst = 0.0
    for q in scene.poses.values():
        true = np.r_[q[1] - scene.seat, q[2:]]
        for d in (near, 1.0, far):
            for dz in (-off, 0, off):
                for dy in (-off, 0, off):
                    if np.hypot(dz, dy) <= off:
                        eye = np.r_[CARD_X - d * CAMERA, scene.eye[1] + dy, scene.eye[2] + dz]
                        worst = max(worst, np.abs(angles_from(scene.see(scene.marks(q), eye)) - true).max())
    return float(worst)


def pulls(rows, gauge):
    """One summary per run (bare, glove) with a list of plain-language problems."""
    runs, out = defaultdict(list), {}
    for r in rows:
        if any((r.get(f) or "").strip() for f in FIELDS):
            values = [float(r[f]) for f in FIELDS]
            if not np.all(np.isfinite(values)) or values[1] <= 0 or values[3] < 0:
                raise ValueError("Use finite readings, positive travel, and non-negative return pull")
            runs[r["run"].strip()].append(values)
    for run, v in runs.items():
        a, full, n, c, zero = np.array(v).T
        if (a <= 0).any() or (n <= 0).any():
            raise ValueError(f"{run}: pulls must be above zero")
        target = gauge["poses"]["fist"]["line_from_straight"]
        s = {"cycles": len(v), "full_mm": full.mean(), "full_mm_spread": np.ptp(full), "line_needed_mm": full.max(),
             "rest_pulling_n": a.mean(), "rest_easing_n": c.mean(), "easing_share": (c / a).mean(), "full_n": n.mean(),
             "released_mm": zero[np.abs(zero).argmax()]}
        s = {k: round(float(x), 2) for k, x in s.items()}
        bad = []
        if abs(s["full_mm"] - target) > L.TRAVEL_MM:
            bad.append(f"full curl took {s['full_mm']:.1f} mm, expected {target:.1f}")
        if s["full_mm_spread"] > L.TRAVEL_MM:
            bad.append("full-curl travel does not repeat: check the flag and the knots")
        if abs(s["released_mm"]) > L.ZERO_MM:
            bad.append("finger does not return to zero")
        if s["easing_share"] < L.EASE_SHARE:
            bad.append("friction takes more than half of the pull at rest")
        if max(a.max(), n.max(), c.max()) >= L.STOP_N:
            bad.append(f"stop at {L.STOP_N:g} N on the line")
        out[run] = {**s, "problems": bad}
    if {"bare", "glove"} <= set(out) and abs(out["glove"]["full_mm"] - out["bare"]["full_mm"]) > L.GLOVE_MM:
        out["glove"]["problems"].append("glove changes the full-curl travel")
    return out


def photos(rows, gauge):
    shots = defaultdict(dict)
    for r in rows:
        if (r["px"] or "").strip() or (r["py"] or "").strip():
            p = float(r["px"]), float(r["py"])
            name, point = r["photo"], r["point"]
            if not np.isfinite(p).all() or point in shots[name]:
                raise ValueError(f"{name}: use one finite pixel pair for {point}")
            shots[name][point] = p
    out = {}
    for name, px in shots.items():
        if missing := [k for k in CARD + POINTS if k not in px]:
            raise ValueError(f"{name}: missing {missing}")
        got, aim = photo_angles(px, gauge["card"])
        pose = name.split("_")[0]
        s = {"knuckle_middle_tip_deg": got.round(1).tolist(), "aim_mm": round(aim, 2)}
        if pose in gauge["poses"]:
            s["minus_target_deg"] = (got - gauge["poses"][pose]["from_straight_up_deg"]).round(1).tolist()
        # The knuckle pin must project to the crossing; otherwise the lens or the card has moved.
        s["problems"] = ["camera or card is off: repeat the aiming step"] if aim > L.AIM_MM else []
        if pose == "rest" and (np.abs(s["minus_target_deg"]) > L.REST_DEG).any():
            s["problems"].append("a joint is more than {:g} / {:g} / {:g} deg from the resting curve".format(*L.REST_DEG))
        out[name] = s
    pair = [out.get(k) for k in ("rest_pulling", "rest_easing")]
    if all(pair) and np.abs(np.subtract(*[p["knuckle_middle_tip_deg"] for p in pair])).max() > L.LAG_DEG:
        out["rest_easing"]["problems"].append(f"pulling and easing differ by more than {L.LAG_DEG:g} deg: a joint sticks")
    for k in ("turned_palmdown", "turned_palmup"):
        if k in out and pair[0] and np.abs(np.subtract(out[k]["knuckle_middle_tip_deg"], pair[0]["knuckle_middle_tip_deg"])).max() > L.TURN_DEG:
            out[k]["problems"].append("resting curve depends on hand position")
    return out


def main():
    if len(sys.argv) != 3 or sys.argv[1] not in ("pulls", "photo"):
        raise SystemExit(__doc__)
    gauge = json.loads((HERE / "gauge.json").read_text())
    with open(sys.argv[2], newline="") as f:
        rows = list(csv.DictReader(f))
    result = (pulls if sys.argv[1] == "pulls" else photos)(rows, gauge)
    if not result:
        raise SystemExit("No readings entered yet. Fill a copy of the template first.")
    print(json.dumps(result, indent=1, allow_nan=False))


if __name__ == "__main__":
    main()
