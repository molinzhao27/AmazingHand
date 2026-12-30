"""How far each foot of a bottle comes down when the grip slips or tips. Rigid geometry, millimetres and degrees. No CAD.

The bottle stands on the raised plate first, so its own three lowest feet set zero. Length and base shape drop out.
"""

from itertools import combinations
from math import cos, pi, radians, sin

import numpy as np

GAP, SLIP, TILT = 3.0, 2.0, 5.0   # real catch distance and the two limits of the test
BELOW = 75.0                      # grip centre above the base
MASS_G, G = 530.0, 9.81

# foot circle radius, number of feet (0 = plain ring), one foot shorter or longer by this much. Assumed shapes, not measured
BASES = {
    "wide ring": (29.0, 0, 0.0), "narrow ring": (22.0, 0, 0.0), "five feet": (24.0, 5, 0.0), "five feet, one 1 mm long": (24.0, 5, -1.0),
    "five feet, one 1.5 mm short": (24.0, 5, 1.5), "five close feet": (18.0, 5, 0.0), "four feet, one 1 mm long": (22.0, 4, -1.0), "ring worn 1 mm on one side": (27.0, 0, 1.0),
}


def feet(base):
    """Foot points in the bottle frame, z up from the nominal base plane."""
    r, n, odd = base
    a = np.arange(n or 48) * 2 * pi / (n or 48)
    z = np.zeros(len(a))
    if n:
        z[0] = odd
    else:
        z = odd * (1 + np.cos(a)) / 2
    return np.stack([r * np.cos(a), r * np.sin(a), z], 1)


def seat(points):
    """Height of every foot above a flat plate once the bottle has settled on it, weight through its axis."""
    if np.ptp(points[:, 2]) < 1e-9:
        return np.zeros(len(points))
    pick = range(len(points)) if len(points) < 9 else range(0, len(points), 4)
    best = None
    for tri in combinations(pick, 3):
        p = points[list(tri)]
        m = np.c_[p[:, :2], np.ones(3)]
        if abs(np.linalg.det(m)) < 1e-6:
            continue
        w = np.linalg.solve(m.T, [0, 0, 1])           # weights that put the load on the axis
        up = points[:, 2] - np.c_[points[:, :2], np.ones(len(points))] @ np.linalg.solve(m, p[:, 2])
        if w.min() > -1e-9 and (best is None or up.min() > best[0]):
            best = up.min(), up
    return best[1] - best[1].min()


def turn(tilt, azimuth):
    """Rotation that leans the top away from `azimuth`, so the foot at `azimuth` goes down."""
    a, t = radians(azimuth), radians(tilt)
    k = np.array([-sin(a), cos(a), 0.0])
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + sin(t) * K + (1 - cos(t)) * K @ K


def gaps(base, slip=0.0, tilt=0.0, azimuth=0.0, below=BELOW, gap=GAP):
    """Space left under every foot after the plate went down by `gap`. Zero or less means it is standing on the catch."""
    p = feet(base)
    p[:, 2] = seat(p)
    q = (p - [0, 0, below]) @ turn(tilt, azimuth).T + [0, 0, below]
    return gap + q[:, 2] - slip


def worst(base, slip, tilt, **kw):
    """Least space over every direction of tipping."""
    return min(gaps(base, slip, tilt, a, **kw).min() for a in np.arange(0, 360, 6))


def tilt_at_contact(base, slip, **kw):
    lo, hi = 0.0, 20.0
    if worst(base, slip, hi, **kw) > 0:
        return hi
    while hi - lo > 0.01:
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if worst(base, slip, mid, **kw) > 0 else (lo, mid)
    return lo


def seated_radius(base):
    """Shortest distance from the axis to the edge the bottle would tip over."""
    from scipy.spatial import ConvexHull
    p = feet(base)
    on = p[seat(p) < 0.05][:, :2]
    if len(on) < 3:
        return 0.0
    return float(max(0.0, (-ConvexHull(on).equations[:, 2]).min()))


def free_standing(base, centre=85.0):
    """A full bottle on a bare shelf: angle and energy to tip it, side push at thumb height that does it, against a 3 mm drop."""
    r, w = seated_radius(base), MASS_G / 1000 * G
    return {"edge_from_axis_mm": round(r, 1), "tips_at_deg": round(float(np.degrees(np.arctan2(r, centre))), 1),
            "energy_to_tip_mJ": round(float(w * (np.hypot(r, centre) - centre)), 1), "energy_of_3_mm_drop_mJ": round(w * GAP, 1),
            "side_push_at_thumb_N": round(w * r / 104.0, 2)}
