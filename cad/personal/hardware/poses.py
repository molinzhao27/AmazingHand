"""Bench poses for the actual pivots. These are kinematic targets, not motor settings."""

import itertools

import numpy as np
from scipy.optimize import differential_evolution
from scipy.spatial.distance import cdist

from rig import NAMES

from .frames import interpolate


def _samples(kin, n, pts):
    """Tapered sphere sweep inside the intended finger outline."""
    lengths = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    widths = kin.hand.widths[n]
    radii = widths[-len(pts) :] * 0.5
    t = np.tile(np.linspace(0, 1, 21), (len(lengths), 1))
    t[-1] *= 1.0 - radii[-1] / lengths[-1]
    centers = pts[:-1, None, :] * (1 - t[:, :, None]) + pts[1:, None, :] * t[:, :, None]
    r = radii[:-1, None] * (1 - t) + radii[1:, None] * t
    return centers.reshape(-1, 3), r.ravel()


def thumb_clearance(kin, pose):
    pts = kin.points(pose)
    v, r = _samples(kin, "thumb", pts["thumb"])
    result = {}
    for n in NAMES[:4]:
        w, s = _samples(kin, n, pts[n])
        result[n] = float(np.min(cdist(v, w) - r[:, None] - s[None, :]))
    return result


def opposition(kin, folded):
    """Find a thumb bend and base swing placing the pad across the folded fingers.

    The two thumb hinges move together on the existing open/rest/curl trajectory.
    Distances here help choose a candidate. Final checks use the exact solids.
    """
    limit = kin.interfaces["thumb"]["limits"][1]
    pts = kin.points(folded)
    target = [_samples(kin, n, pts[n]) for n in ("index", "middle")]

    def score(x):
        q, f = x
        pose = {
            **folded,
            "thumb": np.r_[
                q, (1 - f) * kin.rest["thumb"][1:] + f * kin.curl["thumb"][1:]
            ],
        }
        p = kin.points(pose)["thumb"]
        v, r = _samples(kin, "thumb", p)
        g = np.array([np.min(cdist(v, w) - r[:, None] - s[None, :]) for w, s in target])
        # Palmar (-Z) of both folded fingers and near the middle finger in X.
        tip = p[-1]
        return (
            np.dot(g, g)
            + 30 * np.square(np.minimum(g - 0.45, 0)).sum()
            + 0.09 * (tip[0] + 4) ** 2
            + 3 * max(0.0, tip[2] + 67) ** 2
        )

    solution = differential_evolution(
        score,
        [(max(0, limit * 0.42), limit), (0.23, 1.0)],
        seed=4,
        popsize=6,
        maxiter=32,
    )
    q, f = solution.x
    return np.round(
        np.r_[q, (1 - f) * kin.rest["thumb"][1:] + f * kin.curl["thumb"][1:]], 4
    )


def presets(kin):
    flat = {
        n: np.array([0.0, max(0.0, d.seat_deg)] + [0.0] * (len(d.lengths) - 1))
        for n, d in kin.specs.items()
    }
    fan = {n: v.copy() for n, v in flat.items()}
    for n in NAMES[:4]:
        fan[n][0] = kin.interfaces[n]["limits"][1]
    # Full closure stays inside the positive physical tab limits. The loose
    # curl used in the five-tendon comparison has the thumb on the inside.
    closed = {
        "index": np.r_[0.0, 85.0, 94.0, 66.0],
        "middle": np.r_[0.0, 76.0, 94.0, 66.0],
        "ring": np.r_[0.0, 75.0, 94.0, 66.0],
        "little": np.r_[0.0, 73.0, 91.0, 63.0],
    }
    # Keep the thumb flexor lightly engaged during opposition. Full release
    # made the proximal link press on its extension stop in the forward run.
    clear_thumb = np.r_[kin.interfaces["thumb"]["limits"][1], 3.0, 15.5]
    clear = {**kin.rest, "thumb": clear_thumb}
    folded = {**closed, "thumb": clear_thumb}
    fist = {**closed, "thumb": opposition(kin, folded)}
    point = {**folded, "index": flat["index"]}
    result = {
        "rest": kin.rest,
        "straight": flat,
        "spread": fan,
        "curl": kin.curl,
        "clear": clear,
        "folded": folded,
        "fist": fist,
        "point": point,
    }
    for pose in result.values():
        kin.validate(pose)
    return result


ROUTES = {
    "spread": ("rest", "straight", "spread"),
    "curl": ("rest", "curl"),
    "fist": ("rest", "clear", "folded", "fist"),
    "point": ("rest", "clear", "point"),
}


def route(poses, name, count):
    keys = ROUTES[name]
    for i, (a, b) in enumerate(itertools.pairwise(keys)):
        for j in range(0 if i == 0 else 1, count + 1):
            yield a, b, j / count, interpolate(poses[a], poses[b], j / count)
