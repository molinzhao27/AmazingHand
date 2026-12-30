"""How far a finger turns sideways at 100 N mm, before and after. Linear elastic screen, not a strength test.

    cd cad/personal && export HAND_OUT=/path/to/out
    python -m hardware.grip.knuckles.stiffness           # about 1 min, two processes, writes stiffness.json
    python -m hardware.grip.knuckles.stiffness --fine    # about 5 min, adds the finer-mesh comparison

Uses the voxel elements and PETG assumptions of ../../stiffness. The palm carries the real pair of forces:
one at the lock thread or the rest stop, the opposite one at the dowel. The base is solved the same way,
held at its MCP pin. Contact flattening, thread give, dowel bending and creep are not included.
"""

import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from time import time

for v in ("OPENBLAS_NUM_THREADS", "VECLIB_MAXIMUM_THREADS", "OMP_NUM_THREADS"):
    os.environ[v] = "1"

import numpy as np

from . import design as ds
from . import hand

sys.path.insert(0, str(hand.PERSONAL / "hardware/stiffness"))
MOMENTS = (75.0, 100.0)  # N mm, the design target
E, RATIO, WALL, CORE = 1800.0, 0.8, 1.7, 0.25  # as ../../stiffness
BED_MPA = 40.0  # assumed short-term bearing pressure at which printed PETG flows
km = ds.km


def local(n, points):
    """World points to (u, v, z) of one knuckle."""
    F, g = ds.frame(n), ds.geometry(n)
    p = (np.asarray(points) - F[:3, 3]) @ F[:3, :3]
    return np.c_[g.s * p[:, 0], p[:, 1] + g.P, p[:, 2]]


def tangent(n, u, v):
    """Unit world vector in which a point at (u, v) moves as the finger opens."""
    t = np.array([v, -u, 0.0]) / np.hypot(u, v)
    return ds.frame(n)[:3, :3] @ (t * [ds.geometry(n).s, 1, 1])


def palm(which, k):
    """Turn per unit moment for each finger, and tip movement per newton. k = voxel edge / 0.35 mm."""
    import fe
    import screen

    from hardware.frames import Kinematics

    hand.cached()
    parts = hand.original() if which == "before" else hand.modified()
    joints = json.loads((hand.PERSONAL / "hardware/interfaces.json").read_text())
    kin = Kinematics(joints)
    tips = {"grip": {n: p[-1] for n, p in kin.points(hand.target_pose()).items()}}
    solid, lo = fe.fine_grid(parts["palm_10"][2])
    model = fe.Model(fe.coarsen(fe.scale_field(solid, WALL, CORE), k), lo, k * fe.FINE,
                     fe.elasticity(E, RATIO), screen.supports("face"))
    seat = screen.seats(model.nodes, joints)
    cols, tags = [], []
    P = np.zeros((3 * len(model.nodes), 30))
    for i, n in enumerate(screen.DIGITS):
        ids, ref = seat[n]
        P[(3 * ids[:, None] + np.arange(3)).ravel(), 6 * i:6 * i + 6] = fe.spread_load(model.nodes[ids], ref)
    for i, n in enumerate(ds.NAMES):
        g, (u0, v0) = ds.geometry(n), ds.lock_uv(n)
        uvz = local(n, model.nodes)
        r = np.hypot(uvz[:, 0] - u0, uvz[:, 1] - v0)
        plate = np.flatnonzero((r < ds.PILOT / 2 + 0.8) & (uvz[:, 2] > g.z2 - 0.4) & (uvz[:, 2] < g.R - ds.DEPTH + ds.SCREW_L))
        wall = np.flatnonzero((abs(uvz[:, 1] - km.WALL_V) < 0.9) & (uvz[:, 0] < -1.7) & (uvz[:, 0] > -g.tongue)
                              & (uvz[:, 2] > g.zt) & (uvz[:, 2] < g.R))
        for side, ids, (u, v), sign in (("open", plate, (u0, v0), 1), ("close", wall, (-g.tongue / 2 - 0.85, km.WALL_V), -1)):
            if len(ids) < 8:
                raise ValueError((n, side, len(ids)))
            t, arm = tangent(n, u, v), abs(u) if side == "close" else np.hypot(u, v)
            if side == "close":  # the stop face pushes square to the wall
                t = ds.frame(n)[:3, 1]
            f = np.zeros(3 * len(model.nodes))
            for nodes, w in ((ids, 1.0), (seat[n][0], -1.0)):
                np.add.at(f, (3 * nodes[:, None] + np.arange(3)).ravel(), np.tile(sign * w * t / arm / len(nodes), len(nodes)))
            cols.append(f)
            tags.append((n, side))
    F = np.c_[P, np.array(cols).T]
    x = model.solve(F)
    C = F.T @ x
    if model.residual > 1e-6 or not np.allclose(C, C.T, rtol=1e-5, atol=1e-9):
        raise ValueError(model.residual)
    turn = {f"{n}_{s}": np.degrees(C[30 + i, 30 + i]) for i, (n, s) in enumerate(tags)}
    move = {}
    for n in ds.NAMES:
        at, ref = tips["grip"][n], seat[n][1]
        for axis, d in (("sideways", ds.frame(n)[:3, 0]), ("back", ds.frame(n)[:3, 2])):
            w = np.zeros(30)
            j = 6 * screen.DIGITS.index(n)
            w[j:j + 6] = screen.wrench(d, at, ref)
            move[f"{n}_{axis}"] = d @ screen.motion(C[:30, :30], w, n, at, ref)
    return {"deg_per_Nmm": turn, "grip_tip_mm_per_N": move, "cubes": len(model.cells)}


def base(n, k):
    """The same two moments on the printed base, held round the MCP pin. Layers stack along z."""
    import fe

    g, (u0, v0) = ds.geometry(n), ds.lock_uv(n)
    m = hand.modified()[f"{n}_base"][2].copy()
    m.vertices = local(n, m.vertices)[:, [0, 2, 1]]  # u, z, v: the element's y is the build direction
    if m.volume < 0:
        m.invert()
    low = m.bounds[0, 1]
    m.vertices[:, 1] -= low
    solid, lo = fe.fine_grid(m)
    hold = lambda p: np.hypot(p[:, 1] + low, p[:, 2] - g.P) < 2.6
    model = fe.Model(fe.coarsen(fe.scale_field(solid, WALL, CORE), k), lo, k * fe.FINE, fe.elasticity(E, RATIO), hold)
    u, z, v = model.nodes[:, 0], model.nodes[:, 1] + low, model.nodes[:, 2]
    h = model.h
    dowel = np.flatnonzero((np.hypot(u, v) < km.dg.PIN_RUN_D / 2 + 0.7 * h + 0.3) & (z > g.zt))
    flank = np.flatnonzero((np.hypot(u - u0, v - v0) < 1.5 + 0.5 * h) & (v < v0) & (z > g.R - ds.DEPTH - 0.5 * h))
    face = np.flatnonzero((v < km.WALL_V + 0.8 * h) & (u < -1.7) & (z > g.zt))
    out = {}
    for side, ids, t, arm in (("open", flank, np.array([v0, 0, -u0]) / np.hypot(u0, v0), np.hypot(u0, v0)),
                              ("close", face, np.array([0, 0, -1.0]), abs(u[face].mean()))):
        if min(len(ids), len(dowel)) < 4:
            raise ValueError((n, side, len(ids), len(dowel)))
        f = np.zeros((3 * len(model.nodes), 1))
        for nodes, w in ((ids, 1.0), (dowel, -1.0)):
            np.add.at(f[:, 0], (3 * nodes[:, None] + np.arange(3)).ravel(), np.tile(w * t / arm / len(nodes), len(nodes)))
        out[f"{n}_{side}"] = float(np.degrees(f[:, 0] @ model.solve(f)[:, 0]))
    return {"deg_per_Nmm": out, "cubes": len(model.cells)}


def contact(n):
    """Hand calculation at 100 N mm."""
    g, M = ds.geometry(n), MOMENTS[1]
    push = M / ds.lever(n)
    # Cone on a slightly wider cone: a line that beds in until the plastic carries BED_MPA.
    small, wide = ds.TIP_R + ds.DEPTH / 2, ds.TIP_R + ds.DEPTH / 2 + ds.SPARE
    width = push / ds.DEPTH / BED_MPA
    dent = width**2 / 8 * (1 / small - 1 / wide) * 2**0.5  # along the direction of opening
    thread = np.pi * 2.75 * 0.6 * (ds.SCREW_L - ds.DEPTH - km.GAP)
    inner = np.array([1.7, g.tongue])
    stop = M / inner.mean()
    return {"screw_side_force_N": round(push, 1), "pocket_bedding_in": {"at_MPa": BED_MPA, "width_mm": round(width, 2),
                                                                                       "deg": round(float(np.degrees(dent / ds.lever(n))), 2)},
            "screw_lift_if_frictionless_N": round(push, 1), "thread_shear_MPa": round(push / thread, 2),
            "stop_force_N": round(stop, 1), "stop_bearing_MPa": round(stop / (np.ptp(inner) * (g.R - g.zt - 1.5)), 2),
            # The cord's own pull is all that resists opening on the current hand.
            "return_cord_holds_Nmm": [round(f * g.k.arm) for f in (2.5, 3.0)]}


def job(a):
    t = time()
    out = globals()[a[0]](*a[1:])
    print(*a, out["cubes"], f"{time() - t:.0f} s", flush=True)
    return out


def main():
    from hardware.knuckles.check import compact

    path = hand.HERE / "stiffness.json"
    fine = "--fine" in sys.argv
    jobs = ([("palm", "after", 2), ("base", "little", 1)] if fine else
            [("palm", "after", 3), ("palm", "before", 3), *(("base", n, 2) for n in ds.NAMES)])
    with ProcessPoolExecutor(2) as pool:
        r = dict(zip(jobs, pool.map(job, jobs)))
    M = MOMENTS[1]
    num = lambda x: round(float(x), 3)
    turn = lambda j: {k: num(v * M) for k, v in r[j]["deg_per_Nmm"].items()}
    if fine:
        out = json.loads(path.read_text())
        out["finer_mesh_deg_at_100_Nmm"] = {"palm_0.70_mm": turn(jobs[0]), "little_base_0.35_mm": turn(jobs[1])}
    else:
        A, B = r[jobs[0]], r[jobs[1]]
        out = {"scope": "Linear elastic screen with assumed PETG values. No load rating.",
               "inputs": {"E_MPa": E, "across_layers": RATIO, "wall_mm": WALL, "core": CORE,
                          "cube_mm": {"palm": 1.05, "base": 0.7}, "moments_Nmm": MOMENTS},
               "fingers": {}}
        for n in ds.NAMES:
            row = {"contact_at_100_Nmm": contact(n)}
            for side in ("open", "close"):
                p, b, p0 = (turn(j)[f"{n}_{side}"] for j in (jobs[0], ("base", n, 2), jobs[1]))
                row[side] = {"palm_deg": p, "base_deg": b, "total_deg_at_100_Nmm": num(p + b),
                             "total_deg_at_75_Nmm": num((p + b) * MOMENTS[0] / M), "palm_deg_without_ties": p0}
            row["grip_tip_mm_per_N_before_after"] = {
                a: [num(x["grip_tip_mm_per_N"][f"{n}_{a}"]) for x in (B, A)] for a in ("sideways", "back")}
            out["fingers"][n] = row
    path.write_text(compact(out) + "\n")
    print(compact(out))


if __name__ == "__main__":
    main()
