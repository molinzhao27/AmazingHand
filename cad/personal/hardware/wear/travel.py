"""Taut line stroke, angles and leverage on the actual curved finger guides.

Run after hardware.build. Travel here is geometric. Elastic stretch, housing
compression, play and the separate spread tensioner belong to layout.budget.
"""

from functools import lru_cache
from concurrent.futures import ProcessPoolExecutor
from itertools import chain

import numpy as np

from hardware.cords import length
from hardware.frames import CARRIER, LINKS, Kinematics, NAMES, ROOT, write
from hardware.parts import load_interfaces
from hardware.poses import presets, ROUTES, route
from . import paths


def moment_arms(h, pose, key, rims, points):
    """Signed torque per N about each hinge, equivalent to -dL/dq in radians.

    The distal guide group moves as a rigid unit about the pin. The ONLY
    segment crossing this cut changes length at first order. Sliding of
    the optimal string along a guide contributes no first-order work.
    """
    name = key.split("_")[0]
    axis = h.interfaces[name]
    chain = [0, CARRIER[name], *LINKS[name]]
    w = h.world(pose)
    joints = [(axis["pivot"], axis["axis"])]
    joints += [(w[b, :3, 3], -w[b, :3, 0]) for b in chain[2:]]
    order = [chain.index(r.bone) for r in rims]
    if order != sorted(order):
        raise ValueError((key, order))
    arms = np.zeros(len(joints))
    angles = paths.turns(points)
    turns = np.zeros_like(arms)
    for j, (pivot, direction) in enumerate(joints):
        if order[-1] <= j:
            break
        i = order.index(j + 1)
        vector = points[i - 1] - points[i]
        if np.linalg.norm(vector) < 1e-5:
            raise ValueError(f"Coincident movable guides at {key} joint {j}")
        pull = vector / np.linalg.norm(vector)
        arms[j] = np.dot(direction, np.cross(points[i] - pivot, pull))
        turns[j] = sum(angles[:i])
    return arms, turns


@lru_cache(maxsize=1)
def kin():
    return Kinematics(load_interfaces())


def evaluate(h, pose, key):
    rr, p, _ = paths.solve(h, key, pose)
    a, turns = moment_arms(h, pose, key, rr, p)
    return length(p), a, turns, paths.turns(p).sum()


def derivative(h, pose, key):
    """Independent central differences at interior angles."""
    n = key.split("_")[0]
    step = 0.02
    out = []
    for i in range(len(pose[n])):
        dq = np.eye(len(pose[n]))[i] * step
        plus, minus = (
            length(paths.solve(h, key, {**pose, n: pose[n] + v})[1]) for v in (dq, -dq)
        )
        out.append((minus - plus) / np.radians(2 * step))
    return np.array(out)


def digit(name):
    h = kin()
    ps = presets(h)
    out = {}
    for kind in ("flex", "side"):
        key = f"{name}_{kind}"

        @lru_cache(maxsize=None)
        def solve(angles):
            return evaluate(h, {**h.rest, name: np.array(angles)}, key)

        rows = {}
        base = solve(tuple(ps["rest"][name]))[0]
        for label, pose in ps.items():
            arc, arms, up, total = solve(tuple(pose[name]))
            rows[label] = dict(
                length_mm=round(arc, 6),
                pull_mm=round(base - arc, 6),
                moment_mm=arms,
                upstream_deg=up,
                turn_deg=round(total, 3),
            )
        range_checks = []
        for t in (0.15, 0.47, 0.78):
            q = (1 - t) * ps["straight"][name] + t * ps["fist"][name]
            lo, hi = h.interfaces[name]["limits"]
            q[0] = lo + (hi - lo) * t
            ref = derivative(h, {**h.rest, name: q}, key)
            range_checks.append(np.max(np.abs(ref - solve(tuple(q))[1])))
        if max(range_checks) > 0.01:
            raise ValueError((name, kind, "Torque gradient check", range_checks))
        sweep = list(chain.from_iterable(route(ps, k, 24) for k in ROUTES))
        data = [solve(tuple(pose[name])) for _, _, _, pose in sweep]
        pull = np.array([base - arc for arc, *_ in data])
        out[key] = dict(
            poses=rows,
            range_mm=[round(pull.min(), 6), round(pull.max(), 6)],
            stroke_mm=round(np.ptp(pull), 6),
            max_turn_deg=round(max(v[-1] for v in data), 3),
            max_upstream_deg=np.max([v[2] for v in data], axis=0),
            gradient_max_error_mm=round(max(range_checks), 6),
            count=len(data),
        )
        print(
            key,
            out[key]["range_mm"],
            out[key]["max_turn_deg"],
            out[key]["max_upstream_deg"].round(1),
            rows["rest"]["moment_mm"].round(3),
            rows["fist"]["moment_mm"].round(3),
            flush=True,
        )
    return out


def main():
    with ProcessPoolExecutor(5) as pool:
        lines = {k: v for block in pool.map(digit, NAMES) for k, v in block.items()}
    write(
        ROOT / "wear/travel.json",
        {
            "scope": "Shortest path through nominal guide discs. No stretch, resistance or calibration. Positive pull shortens a line.",
            "axes": "Side, then proximal to distal. Upstream angle at each crossing excludes later turns.",
            "lines": lines,
        },
    )


if __name__ == "__main__":
    main()
