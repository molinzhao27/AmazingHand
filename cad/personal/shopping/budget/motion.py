"""Geometry and torque screening for a lower-cost bench. No controller commands."""

import csv
import json
from itertools import combinations
from math import atan, degrees, exp, hypot, pi, radians
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parents[2] / "hardware"
# Shaft-up motors on one level. Sort the exits by wrist column. Reserve the
# innermost lanes for the two longest/highest-load pulls. Units mm, deg, N.
ORDER = (
    "thumb_side",
    "index_side",
    "middle_side",
    "thumb_flex",
    "index_flex",
    "middle_flex",
    "ring_flex",
    "little_flex",
    "ring_side",
    "little_side",
)
PITCH = 36.0
BARE = 180.0  # straight guarded region before outer cable seat
BEND = 300.0  # cubic transition with both ends tangent
ENDS = 18.0 + 25.0  # straight sections outside tube sockets
EMBED = 8.0 + 17.5  # drive end and standard wrist
SAMPLE = 0.25
OD, ID = 2.0, 1.0
AREA = pi * (OD**2 - ID**2) / 4.0
R_TOL = 0.15  # 0.10 print + 0.05 braid radius
ANGLE_LOSS = 8.0  # 4 degrees at each end after individual centering
SETTLE = 0.5
SPARE = 1.0
LINK_RESERVE = 0.5  # extra movement allowed for the unbuilt release
MOTORS = {
    # line pitch radius, candidate available sweep, vendor torque at 4.8 V
    "MG996R": (14.0, 150.0, 9.0),
    "MG90S": (5.0, 150.0, 2.0),
}


def data(path):
    return json.loads((ROOT / path).read_text(encoding="utf-8"))


def motor(channel):
    return (
        "MG996R" if channel.endswith("_flex") and channel != "thumb_flex" else "MG90S"
    )


def ports():
    with (ROOT / "layout/lines.csv").open(encoding="utf-8", newline="") as f:
        return {
            r["channel"]: (float(r["wrist_x"]), float(r["wrist_z"]))
            for r in csv.DictReader(f)
        }


def routes():
    """One flat exit fan. Straight tails and seats are additional to the curve."""
    wrist = ports()
    assert len(set(ORDER)) == len(ORDER) == len(wrist) == 10
    t = np.linspace(0.0, 1.0, round(BEND / SAMPLE) + 1)
    s = t * t * (3.0 - 2.0 * t)
    result, points = {}, {}
    for i, ch in enumerate(ORDER):
        x = (i - 4.5) * PITCH
        end_x, end_z = wrist[ch]
        assert x * end_x > 0
        r = hypot(x - end_x, end_z)
        q = np.column_stack([x + s * (end_x - x), t * BEND, s * end_z])
        length = float(np.linalg.norm(np.diff(q, axis=0), axis=1).sum())
        # Tangent angle rises from zero to a single maximum then falls.
        result[ch] = {
            "exit_x": x,
            "wrist_x": end_x,
            "wrist_z": end_z,
            "tube_mm": length + ENDS + EMBED,
            "wrap_deg": degrees(2 * atan(1.5 * r / BEND)),
            "bend_radius_mm": BEND**2 / (6 * r),
        }
        points[ch] = q
    # For the cubic, each point is within half a step in arc length of
    # a sample. Subtract a whole step at maximum speed for two curves.
    # Parallel straight tails cannot be closer than a curve endpoint.
    trees = {name: cKDTree(p) for name, p in points.items()}
    gaps = []
    for a, b in combinations(ORDER, 2):
        d = min(trees[a].query(points[b])[0])
        speed = max(
            hypot(
                1,
                1.5
                * hypot(
                    result[c]["exit_x"] - result[c]["wrist_x"], result[c]["wrist_z"]
                )
                / BEND,
            )
            for c in (a, b)
        )
        gaps.append((float(d - OD - SAMPLE * speed), a, b))
    return result, min(gaps)


def capacity(radius, angle):
    return max(0.0, (radius - R_TOL) * radians(angle - ANGLE_LOSS) - SETTLE)


def calculate():
    """Hold the original hand and material assumptions fixed. Change external routing only."""
    ref = data("layout/budget.json")
    postures = data("assembly/postures.json")
    springs = data("splay/module.json")
    preload = springs["limits"]["preload_wheel_home"]["nominal_N"]
    rate = springs["spring"]["rate"]
    paths, gap = routes()
    out = []
    for mode, params in ref["assumptions"].items():
        for lane, ch in enumerate(ORDER, 1):
            r = paths[ch]
            baseline = ref["channels"][mode][ch]
            model = motor(ch)
            radius, sweep, listed = MOTORS[model]
            inside = max(p["free_path_mm"][ch] for p in postures.values())
            # Preserve the original spring requirement on all four spreads.
            force = baseline["hand_N"] * exp(
                params["mu"] * radians(baseline["hand_turn_deg"] + r["wrap_deg"])
            )
            series = 0.0
            if ch.endswith("_side") and not ch.startswith("thumb"):
                force = max(force, preload + 1.5 * rate)
                series = (force - preload) / rate
            stroke = (
                baseline["geometric_mm"]
                + baseline["slack_mm"]
                + baseline["play_mm"]
                + series
                + LINK_RESERVE
                + force
                * (
                    (BARE + inside + r["tube_mm"]) / params["EA_N"]
                    + r["tube_mm"] / (AREA * params["PTFE_MPa"])
                )
            )
            cap = capacity(radius, sweep)
            needed = degrees((stroke + SPARE + SETTLE) / (radius - R_TOL)) + ANGLE_LOSS
            torque = force * (radius + R_TOL) / 98.0665
            trip_min = 1.25 * force
            flags = []
            if cap - stroke < SPARE:
                flags.append("travel")
            if trip_min > 12:
                flags.append("release")
            row = dict(
                case=mode,
                lane=lane,
                channel=ch,
                candidate=model,
                **r,
                radius_mm=radius,
                assumed_sweep_deg=sweep,
                available_mm=cap,
                old_force_N=baseline["desk_N"],
                force_N=force,
                old_stroke_mm=baseline["upper_mm"],
                need_mm=stroke,
                spare_mm=cap - stroke,
                min_sweep_deg=needed,
                torque_kgf_cm=torque,
                listed_torque_pct=100 * torque / listed,
                min_trip_N=trip_min,
                spring_mm=series,
                over_screen=" + ".join(flags) or "none modelled",
            )
            out.append(
                {k: round(v, 4) if isinstance(v, float) else v for k, v in row.items()}
            )
    return out, gap
