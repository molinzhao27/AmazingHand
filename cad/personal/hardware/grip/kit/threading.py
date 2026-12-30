"""Look for a nearby free path through a touching set of guide rims.

The taut solver works on disks, not triangle surfaces. Its chords can nick
the flared lips between consecutive disks. This is a local existence check:
hold both endpoints and the sequence of guides fixed, then relax the
intermediate points against the *assembled* surfaces. No CAD edits. A nearby
polyline with clearance is not a solution for tension, bow or minimum bend.
"""

import numpy as np
from scipy.optimize import minimize

from ...check import LINE_RADIUS
from ...wear.paths import apply

STEP = 0.048
MAX_MOVEMENT = 0.35


def samples(p, step=STEP):
    ns = np.maximum(
        1, np.ceil(np.linalg.norm(np.diff(p, axis=0), axis=1) / step).astype(int)
    )
    i = np.repeat(np.arange(len(ns)), ns + 1)
    t = (np.arange(len(i)) - np.repeat(np.cumsum(ns + 1) - ns - 1, ns + 1)) / ns[i]
    return i, t[:, None], p[i] + t[:, None] * (p[i + 1] - p[i])


def contacts(e, p, indices, step=STEP):
    # Test the swept radius too. At most STEP/2 from one of the two samples.
    ii, t, x = samples(p, step)
    minima = {}
    rows = []
    for idx in indices:
        n, _, b, m = e.parts[idx]
        select = np.flatnonzero(
            ((x >= e.lo[idx] - 0.45) & (x <= e.hi[idx] + 0.45)).all(1)
        )
        if not len(select):
            continue
        query = apply(e.inverse[b], x[select])
        dd, _, foot = e.trees[idx].squared_distance(m.vertices, m.faces, query)
        d = np.sqrt(dd)
        minima[n] = d.min() - LINE_RADIUS - step * 0.5
        active = d < LINE_RADIUS + step * 0.5 + 0.0001
        if not np.any(active):
            continue
        if np.min(d) < 0.04:
            raise ValueError(("centre nearly intersects solid", n, np.min(d)))
        normal = (query[active] - foot[active]) / d[active, None] @ e.T[b][:3, :3].T
        tags = select[active]
        # One plane per most limiting contact per short interval. If the
        # tangent direction changes it will be resampled on the next pass.
        for k in np.unique(ii[tags]):
            lane = np.flatnonzero(ii[tags] == k)
            group = lane[np.argmin(d[active][lane])]
            row = np.zeros_like(p)
            w = t[tags[group], 0]
            row[k] = (1 - w) * normal[group]
            row[k + 1] = w * normal[group]
            rows.append(
                (
                    row[1:-1].reshape(-1),
                    LINE_RADIUS + step * 0.5 + 0.002 - d[active][group],
                )
            )
    return rows, minima


def refine(e, p, indices, iterations=9):
    """A positive lower bound certifies clearance between samples of the final polyline."""
    now = p.copy()
    for it in range(iterations + 1):
        pairs, mins = contacts(e, now, indices)
        if not pairs or it == iterations:
            break
        # Nodes at the stopper and at the sheath stay put.
        mat, need = map(np.asarray, zip(*pairs))

        def cost(v):
            return 0.5 * (v @ v), v

        r = minimize(
            cost,
            np.zeros(mat.shape[1]),
            jac=True,
            method="SLSQP",
            constraints={
                "type": "ineq",
                "fun": lambda x, mat=mat, need=need: mat @ x - need,
                "jac": lambda x, mat=mat: mat,
            },
            options={"ftol": 1e-10, "maxiter": 40},
        )
        if not r.success:
            break
        if np.linalg.norm(r.x.reshape(-1, 3), axis=1).max() > MAX_MOVEMENT:
            break
        now[1:-1] += r.x.reshape(-1, 3)
    shift = np.linalg.norm(now - p, axis=1).max()

    def length(v):
        return np.sum(np.linalg.norm(np.diff(v, axis=0), axis=1))

    pitch = STEP
    if min(mins.values()) < 0:
        # Close approaches warrant denser sampling before declaring a pinch.
        pitch = STEP / 16
        _, mins = contacts(e, now, indices, pitch)
    part = min(mins, key=mins.get)
    return now, {
        "limiting": part,
        "step_mm": pitch,
        "bound_mm": round(float(mins[part]), 6),
        "max_move_mm": round(float(shift), 6),
        "length_change_mm": round(float(length(now) - length(p)), 6),
        "passes": bool(mins[part] >= 0 and shift < MAX_MOVEMENT),
        "iterations": it,
    }
