"""Replay alternate return strips on the staged closing path in six orientations.

The side axes are held. The geometric path plus fitted line compliance
determines the pull. Each static solution is screened against the original
hand's full rigid solids. Alternate cartridges remove stock from these
bodies. Their extra fasteners and the thin internal cord are checked
separately, never inferred from this larger outer envelope.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path

import numpy as np

from loaded import Loaded, MU, STIFFNESS, M, strap, POSES, write
from trim import S, sections, fitted_forces, HERE, GRAVITY
from hardware.check import Interference
from hardware.wear.travel import kin

STAGES = ("rest", "clear", "folded", "fist")


def sweep(args):
    n, screen, steps, stop_bias = args
    f = Loaded(n)
    d = screen["digits"][n]
    rows = d["spans"]
    gaps = np.array([r["mark_gap_mm"] for r in rows])
    f.set_forces(
        *fitted_forces(
            S.spans(n), gaps, sections(rows), S.Curve(screen["assumed_linear_MPa"])
        ).T
    )
    if d["spring"] != (strap.spring_for(n)["part"] if n != "thumb" else None):
        raise ValueError("Replay requires matching passive spring")
    cord = strap.fitted_for(n) if n != "thumb" else strap.NONE

    def offset(k):
        return (
            d["cases"][k]["spring_displacement_mm"]
            - f.ref
            + f.path(f.s[k], tuple(f.q[k]))[0]
        )

    rest, end = offset("rest"), offset("fist")
    frames = {}
    saved = {}
    dq = f.q["fist"] - f.q["rest"]
    bound = json.loads((HERE.parent / "wear/report.json").read_text())["lines"][
        n + "_flex"
    ]["joints"]
    jaw = np.array([r["jaw_gap_under_line_diameter_above_deg"] for r in bound.values()])
    for i, (a, b) in enumerate(zip(STAGES, STAGES[1:])):
        for j in range(steps + 1):
            if i and not j:
                continue
            t = j / steps
            q = (1 - t) * POSES[a][n] + t * POSES[b][n]
            key = a if not j else b if j == steps else f"{a}-{b}@{t:.3f}"
            stamp = tuple(q.round(7))
            if stamp in saved:
                frames[key] = saved[stamp]
                continue
            side = f.s["temp"] = q[0]
            f.q["temp"] = q[1:]
            arc = f.path(side, tuple(q[1:]))[0]
            u = np.clip((q[1:] - f.q["rest"]) @ dq / (dq @ dq), 0.0, 1.0)
            if n == "thumb" and b == "fist":
                u = t
            # Side and flexor corrections share the same pose reference.
            cmd = f.ref - arc + rest + u * (end - rest) - stop_bias.get(n, 0) * u
            seen = {}
            for up in GRAVITY:
                v = f.settle("temp", cmd, up, MU, cord)
                seen[up] = dict(**v, margin_deg=min(jaw - v["angles_deg"]))
            frames[key] = saved[stamp] = dict(
                side=side, stroke_mm=round(cmd, 5), by_direction=seen
            )
    return n, frames


def replay(source, steps, bias):
    screen = json.loads((source / "screen.json").read_text())
    if (screen["sliding_mu"], screen["stiffness_N_per_mm"]) != (MU, STIFFNESS):
        raise ValueError("different friction or compliance from fit")
    with ProcessPoolExecutor(5) as pool:
        rows = dict(pool.map(sweep, [(n, screen, steps, bias) for n in M.NAMES]))
    c = Interference()
    h = kin()
    summary = {}
    for n, pts in rows.items():
        all_cases = [
            (key, up, case)
            for key, vs in pts.items()
            for up, case in vs["by_direction"].items()
        ]

        def worst(k, fn):
            a, b, v = fn(all_cases, key=lambda item: item[2][k])
            return dict(at=[a, b], value=round(float(v[k]), 5))

        summary[n] = {
            k: worst(k, max if k != "margin_deg" else min)
            for k in ("margin_deg", "tip_error_mm", "check_N", "desk_N", "residual")
        }
        summary[n]["final_tip_error_mm"] = max(
            v["tip_error_mm"] for v in pts["fist"]["by_direction"].values()
        )
    for frame in rows["thumb"]:
        for up in GRAVITY:
            p = {
                n: np.r_[t[frame]["side"], t[frame]["by_direction"][up]["angles_deg"]]
                for n, t in rows.items()
            }
            key = f"{frame}/{up}"
            c.place(h.world(p) @ h.neutral_inv)
            c.rigid(key, key if frame in STAGES else None)
    out = dict(
        scope="Independent static sliding states, continuous closure assumed, side angles prescribed, no object, glove, stiction, tolerance or transient loads. Rigid checks use the base outer envelopes.",
        margin_deg="Angle left before nominal jaw space drops below 0.5 mm. A loose line could be caught beyond this angle.",
        intervals_per_stage=steps,
        fitted_backoff_mm=screen["backoff_mm"],
        extra_backoff_mm=bias,
        checks=dict(c.count),
        intersections=c.errors,
        closest_digits=c.closest,
        by_digit=summary,
    )
    print(out["checks"], c.errors, flush=True)
    for n, d in summary.items():
        print(
            n,
            [round(v["value"], 2) for k, v in d.items() if isinstance(v, dict)],
            round(float(d["final_tip_error_mm"]), 3),
        )
    write(source / "replay.json", out)
    if c.errors or min(x["margin_deg"]["value"] for x in summary.values()) < 1.5:
        raise SystemExit("Overlap or under 1.5 deg to a slack line pinch")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--folder", type=Path, default=HERE.parent / "elastic/balanced")
    ap.add_argument("--steps", type=int, default=16)
    ap.add_argument("--backoff", type=json.loads, default={})
    opts = ap.parse_args()
    if opts.steps < 1:
        ap.error("steps must be positive")
    replay(opts.folder, opts.steps, opts.backoff)
