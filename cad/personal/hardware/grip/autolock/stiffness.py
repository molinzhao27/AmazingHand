"""How far a finger is pushed open at 100 N mm with the strut set. Linear elastic screen, not a strength test.

    cd cad/personal && export HAND_OUT=/path/to/out ASSIST=/path/to/hardware/assist
    python -m hardware.grip.autolock.stiffness     # about 1 min, writes stiffness.json

Same voxel elements and PETG assumptions as ../knuckles/stiffness.py. The palm takes the strut's push on the
wall and the opposite push at the dowel. The base takes the same pair at the hinge pin and the dowel.
"""

import json
import sys
from concurrent.futures import ProcessPoolExecutor

from hardware.grip.knuckles import stiffness as st  # also limits the BLAS threads

import numpy as np

from . import design as ds
from . import hand

M, km = 100.0, ds.km


def solve(model, pairs, cols):
    """Work done by unit-moment force pairs: turn in rad per N mm."""
    f = np.zeros((3 * len(model.nodes), len(cols)))
    for j, (loads) in enumerate(pairs):
        for ids, force in loads:
            np.add.at(f[:, j], (3 * ids[:, None] + np.arange(3)).ravel(), np.tile(force / len(ids), len(ids)))
    x = model.solve(f)
    if model.residual > 1e-6:
        raise ValueError(model.residual)
    return {n: float(np.degrees(f[:, j] @ x[:, j]) * M) for j, n in enumerate(cols)}


def palm(_, k):
    import fe
    import screen

    hand.cached()
    joints = json.loads((hand.PERSONAL / "hardware/interfaces.json").read_text())
    solid, lo = fe.fine_grid(hand.modified()["palm_10"][2])
    model = fe.Model(fe.coarsen(fe.scale_field(solid, st.WALL, st.CORE), k), lo, k * fe.FINE,
                     fe.elasticity(st.E, st.RATIO), screen.supports("face"))
    seat, pairs = screen.seats(model.nodes, joints), []
    for n in ds.NAMES:
        g = ds.geometry(n)
        c, p, h = ds.centre(g), st.local(n, model.nodes), model.h
        land = np.flatnonzero((abs(p[:, 1] - km.WALL_V) < 0.6 * h) & (abs(p[:, 0] - c) < ds.HALF + 0.3 * h)
                              & (p[:, 2] < ds.LAND + 0.3 * h) & (p[:, 2] > ds.Z0 - 0.3 * h))
        if len(land) < 3:
            raise ValueError((n, len(land)))
        way = ds.frame(n)[:3, 1] / c
        pairs.append([(land, -way), (seat[n][0], way)])
    return solve(model, pairs, ds.NAMES)


def base(n, k):
    import fe

    g = ds.geometry(n)
    m = hand.modified()[f"{n}_base"][2].copy()
    m.vertices = st.local(n, m.vertices)[:, [0, 2, 1]]  # u, z, v: the element's y is the build direction
    if m.volume < 0:
        m.invert()
    low = m.bounds[0, 1]
    m.vertices[:, 1] -= low
    solid, lo = fe.fine_grid(m)
    hold = lambda p: np.hypot(p[:, 1] + low, p[:, 2] - g.P) < 2.6
    model = fe.Model(fe.coarsen(fe.scale_field(solid, st.WALL, st.CORE), k), lo, k * fe.FINE,
                     fe.elasticity(st.E, st.RATIO), hold)
    u, z, v, h = model.nodes[:, 0], model.nodes[:, 1] + low, model.nodes[:, 2], model.h
    c = ds.centre(g)
    dowel = np.flatnonzero((np.hypot(u, v) < km.dg.PIN_RUN_D / 2 + 0.7 * h + 0.3) & (z > g.zt))
    cheeks = np.flatnonzero((np.hypot(z - ds.HZ, v - ds.HV) < ds.PIN_D / 2 + 0.7 * h) & (v > ds.HV)
                            & (abs(u - c) > ds.HALF) & (u > g.half - 0.4 - ds.PIN_L))
    if min(len(dowel), len(cheeks)) < 4:
        raise ValueError((n, len(dowel), len(cheeks)))
    way = np.array([0, 0, 1.0]) / c
    return solve(model, [[(cheeks, way), (dowel, -way)]], [n])


def small(n):
    """Strut, its pin and the nose contact, by hand."""
    g = ds.geometry(n)
    c, w = ds.centre(g), 2 * ds.HALF
    F = M / c
    squash = F * (ds.HV - ds.nose_v(g)) / (st.E * w * (ds.Z1 - ds.Z0))
    seats = F / (st.E * w) + F / (st.E * (ds.PIN_L - w - 2 * ds.SIDE))  # two bearings, about one diameter deep
    nose = 2 * F / w / (np.pi * st.E) * 2 * np.log(4 * 2.0 / 0.26)
    return float(np.degrees((squash + seats + nose) / c))


def job(a):
    return globals()[a[0]](*a[1:])


def main():
    from hardware.knuckles.check import compact

    jobs = [("palm", "all", 3), *(("base", n, 2) for n in ds.NAMES)]
    with ProcessPoolExecutor(3) as pool:
        r = dict(zip(jobs, pool.map(job, jobs)))
    out = {"scope": "Linear elastic screen with assumed PETG values. No load rating.",
           "inputs": {"E_MPa": st.E, "across_layers": st.RATIO, "cube_mm": {"palm": 1.05, "base": 0.7}, "moment_Nmm": M},
           "turn_deg": {}}
    for n in ds.NAMES:
        a, b, c = r[jobs[0]][n], r[("base", n, 2)][n], small(n)
        out["turn_deg"][n] = {"palm": round(a, 2), "base": round(b, 2), "strut_pin_nose": round(c, 2), "total": round(a + b + c, 2)}
    (ds.HERE / "stiffness.json").write_text(compact(out) + "\n")
    print(compact(out))


if __name__ == "__main__":
    main()
