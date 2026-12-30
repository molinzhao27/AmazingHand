"""Independent hand-scale check: the twelve truss members as 3-D beams, no mesh.

Repeats the centerlines in ../bridge.py. ROOTS are the `root` values of
knuckles.module.build / thumb.module.build at commit 6b3e7cf.
"""

import itertools

import numpy as np

ROOTS = {
    "index": [-26.5045, 66.6074, -0.6739],
    "middle": [-4.5005, 68.1592, 3.8364],
    "ring": [15.7604, 64.0573, 2.7913],
    "little": [33.816, 53.9921, -0.1722],
    "thumb": [-31.2675, 10.857, -3.1225],
}
RAILS = {
    "index": [(-17.6, 8.8, 7.6), (-20.5, 46.0, 8.3)],
    "middle": [(-11.5, 8.8, 7.6), (-6.0, 47.0, 8.3)],
    "ring": [(11.5, 8.8, 7.6), (14.0, 45.0, 8.2)],
    "little": [(20.5, 8.8, 7.6), (30.0, 38.0, 5.7)],
}
LONG = tuple(RAILS)


def octagon(w, h, wall=0.0, core=1.0, n=400):
    """Stiffness-weighted area, both second moments and a torsion estimate."""
    x, y = np.meshgrid(
        (np.arange(n) + 0.5) / n * w - w / 2, (np.arange(n) + 0.5) / n * h - h / 2
    )
    c = min(w, h) / 4
    d = np.minimum.reduce(
        [
            w / 2 - abs(x),
            h / 2 - abs(y),
            (w / 2 + h / 2 - c - abs(x) - abs(y)) / np.sqrt(2),
        ]
    )
    s = np.where(d > 0, np.where((d <= wall) | (core >= 1), 1.0, core), 0)
    da = w * h / n**2
    A, Iw, Ih = s.sum() * da, (s * x**2).sum() * da, (s * y**2).sum() * da
    return A, Iw, Ih, 4 * Iw * Ih / (Iw + Ih)  # J: elliptical-bar approximation


def member(a, b, sec, E, G):
    L = np.linalg.norm(b - a)
    x = (b - a) / L
    w = np.array([1.0, 0, 0]) - x[0] * x  # width direction, level in the hand
    if np.linalg.norm(w) < 0.2:
        w = np.array([0.0, 1, 0]) - x[1] * x  # round transverse tie
    w /= np.linalg.norm(w)
    R = np.array([x, w, np.cross(x, w)])
    A, Iw, Ih, J = sec
    k = np.zeros((12, 12))
    for i, v in ((0, E * A / L), (3, G * J / L)):
        k[np.ix_([i, i + 6], [i, i + 6])] += v * np.array([[1, -1], [-1, 1]])
    for t, r, I, s in ((1, 5, Iw, 1), (2, 4, Ih, -1)):
        phi = 12 * E * I / (G * A * 0.85 * L * L)
        c = E * I / (L**3 * (1 + phi))
        m = c * np.array(
            [
                [12, 6 * L * s, -12, 6 * L * s],
                [6 * L * s, (4 + phi) * L * L, -6 * L * s, (2 - phi) * L * L],
                [-12, -6 * L * s, 12, -6 * L * s],
                [6 * L * s, (2 - phi) * L * L, -6 * L * s, (4 + phi) * L * L],
            ]
        )
        k[np.ix_([t, r, t + 6, r + 6], [t, r, t + 6, r + 6])] += m
    T = np.kron(np.eye(4), R)
    return T.T @ k @ T


def ties():
    """The existing cross braces: 41 % up the left rail to 90 % up the right one."""
    for l, r in itertools.pairwise(LONG):
        yield (l, 0.41), (r, 0.9)


def compliance(E_axial, E_cross, wall, core, targets):
    """6 x 6 motion per unit wrench at `targets` (rigidly joined to each root)."""
    G = E_axial / (2 * 1.38)
    pts, fixed, members = [], [], []

    def add(p, hold=False):
        pts.append(np.asarray(p, float))
        if hold:
            fixed.append(len(pts) - 1)
        return len(pts) - 1

    on_rail = {n: {} for n in LONG}
    for l, r in ties():
        for n, t in (l, r):
            on_rail[n][t] = None
    distals = {}
    roots = {}
    for n in LONG:
        depth = 2.5 if n == "little" else 3.5
        rail = octagon(8.5, 6.4 + depth, wall, core)
        offset = np.array([0, 0, depth * 0.5])
        a, b = np.array(RAILS[n]) + offset
        start = a + (b - a) * (11.4 - a[1]) / (b[1] - a[1])  # leaves the heel at 11.4
        prev = add(start, True)
        for t in sorted(on_rail[n]):
            on_rail[n][t] = k = add(a + t * (b - a))
            members.append((prev, k, rail, E_axial))
            prev = k
        mid = add(b)
        members.append((prev, mid, rail, E_axial))
        end = np.array(ROOTS[n]) + offset
        distals[n] = add(0.3 * b + 0.7 * end)
        roots[n] = add(end)
        members.append((mid, distals[n], rail, E_axial))
        members.append((distals[n], roots[n], rail, E_axial))
    # The diagonal web connections are approximated at the new neutral
    # axes. The round distal braces run through those axes in the CAD.
    r = 2.8
    area = np.pi * (r**2 - (1 - core) * max(0.0, r - wall)**2)
    I = np.pi * (r**4 - (1 - core) * max(0.0, r - wall)**4) / 4
    for a, b in itertools.pairwise(LONG):
        members.append((distals[a], distals[b], (area, I, I, 2 * I), E_cross))
    for (l, s), (r, t) in ties():
        members.append(
            (on_rail[l][s], on_rail[r][t], octagon(6, 4.7, wall, core), E_cross)
        )
    K = np.zeros((6 * len(pts),) * 2)
    for i, j, sec, E in members:
        d = np.r_[6 * i : 6 * i + 6, 6 * j : 6 * j + 6]
        K[np.ix_(d, d)] += member(pts[i], pts[j], sec, E, G)
    free = np.setdiff1d(np.arange(len(K)), [6 * i + k for i in fixed for k in range(6)])
    C = np.zeros_like(K)
    C[np.ix_(free, free)] = np.linalg.inv(K[np.ix_(free, free)])
    out = {}
    for n in LONG:
        d = np.asarray(targets[n]) - pts[roots[n]]
        H = np.eye(6)  # wrench at target -> wrench at root
        H[3:, :3] = np.array([[0, -d[2], d[1]], [d[2], 0, -d[0]], [-d[1], d[0], 0]])
        i = 6 * roots[n]
        out[n] = H.T @ C[i : i + 6, i : i + 6] @ H
    return out
