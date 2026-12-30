"""How the bottle's push reaches the V seat and the dowel. A screen, not a rating.

The thumb is one rigid body on compression-only springs: both flanks of the V, dowel bore and
tongue sides, each with its CAD clearance. Contact areas are sampled from the delivered solids.
No friction, wear, creep or print error. python -m hardware.grip.thumb.loads
"""

import json
from functools import cache

import numpy as np

from hardware.cords import routes
from hardware.thumb import module as M

from . import seat as S
from .scene import grip_contacts, hand, shape, signed

STEP = 0.25
K_FACE, K_BORE = 300.0, 600.0  # N/mm3, about 1.5 GPa over 5 and 2.5 mm of plastic. Assumed
MOMENTS = (650.0, 850.0)  # N mm about the dowel, screening range
SIDE_LINE = 20.0  # N kept on the opposition line in the worst case
MU = 0.3
SHIM = (6.0, 0.2)  # ring on the dowel, inboard of the tongue: outside diameter and thickness
FLANKS = ("outboard", "inboard")


def grid(u, v):
    a, b = np.meshgrid(np.arange(*u, STEP) + STEP / 2, np.arange(*v, STEP) + STEP / 2, indexing="ij")
    return a.ravel(), b.ravel()


def touching(points, normal, carrier, palm, gap=0.0):
    """Points with carrier on the +normal side and palm on the other, q = 36 deg."""
    j = M.frames()[0]
    n = np.broadcast_to(normal, points.shape)
    at = lambda p: p @ j[:3, :3].T + j[:3, 3]
    turn = np.linalg.inv(M.swing(M.Q_MAX))
    move = lambda p: at(p) @ turn[:3, :3].T + turn[:3, 3]
    return (signed(move(points + (gap + 0.08) * n), carrier) < 0) & (signed(at(points - 0.08 * n), palm) < 0)


@cache
def surfaces(shim=False):
    """name: points, direction of the push on the thumb, gap, area, stiffness. Joint frame."""
    carrier, palm = shape("thumb_carrier"), shape("palm_10_with_seat")
    out = {}
    normal, t = S.on_face(0, 0, 1.0), np.radians(S.FLANK)
    for side, sign, span in (("outboard", 1.0, (-9, S.APEX_X)), ("inboard", -1.0, (S.APEX_X, 6.5))):
        x, r = grid(span, (5, 15))
        p = np.array([S.on_face(a, b, S.rise(a)) for a, b in zip(x, r)])
        n = np.array([sign * np.sin(t), 0, 0]) + np.cos(t) * normal
        ok = touching(p, n, carrier, palm)
        out[side] = p[ok], np.tile(n, (ok.sum(), 1)), np.zeros(ok.sum()), STEP**2 / np.cos(t), K_FACE
    # Dowel in the tongue, all round, and the tongue's flat sides
    x, a = grid((-M.TONGUE, M.TONGUE), (0, 2 * np.pi))
    n = np.c_[0 * a, np.cos(a), np.sin(a)]
    out["bore"] = np.c_[x, M.PIN_D / 2 * n[:, 1:]], n, np.full(len(a), (M.PIN_RUN - M.PIN_D) / 2), STEP**2 * M.PIN_D / 2, K_BORE
    y, z = grid((-5, 5), (-5, 5))
    ok = (np.hypot(y, z) < S.EAR_FLAT) & (np.hypot(y, z) > M.PIN_RUN / 2)
    for side, sign in (("ear_inboard", -1.0), ("ear_outboard", 1.0)):
        ring = shim and side == "ear_inboard"
        on = ok & (np.hypot(y, z) < SHIM[0] / 2) if ring else ok
        if side == "ear_inboard":  # the relieved part of the tongue, turned to 36 deg
            _, lo, hi, boss = S.RELIEF
            a = (np.degrees(np.arctan2(z, y)) + M.Q_MAX) % 360
            on = on & ~((a > lo) & (a < hi) & (np.hypot(y, z) > boss))
        p = np.c_[np.full(on.sum(), -sign * M.TONGUE), y[on], z[on]]
        out[side] = p, np.tile([sign, 0, 0], (on.sum(), 1)), np.full(on.sum(), M.SIDE_GAP - (SHIM[1] if ring else 0)), STEP**2, K_FACE
    return out


def wrench(force, at):
    return np.r_[force, np.cross(at, force)]


def lines():
    """Pull of one newton in each thumb line on the thumb, and flexor need per newton of push."""
    h, data, poses = hand()
    back = np.linalg.inv(M.frames()[0])
    r = {k: v @ back[:3, :3].T + back[:3, 3] for k, v in routes(h, data, poses["body"]).items() if k.startswith("thumb")}
    out = {}
    for k, i in (("flex", 3), ("side", 3)):
        a, b = r[f"thumb_{k}"][i], r[f"thumb_{k}"][i + 1]
        out[k] = wrench((a - b) / np.linalg.norm(a - b), b)
    # Moment about the MCP over the flexor's arm there
    p = poses["body"]
    step = {**p, "thumb": p["thumb"] + [0, 0.5, 0]}
    arm = (h.pulls(step)["thumb_flex"] - h.pulls(p)["thumb_flex"]) / np.radians(0.5)
    w = back @ h.world(p)[14]
    c = grip_contacts()["thumb_proximal"]
    need = np.dot(w[:3, 0], np.cross(c["at"] - w[:3, 3], c["push"])) / arm
    return out, float(need), float(arm)


def solve(load, shim=False):
    """Rigid body on one-sided springs. Returns pose and pressures."""
    s = surfaces(shim)
    P = np.vstack([v[0] for v in s.values()])
    N = np.vstack([v[1] for v in s.values()])
    gap = np.concatenate([v[2] for v in s.values()])
    ka = np.concatenate([np.full(len(v[0]), v[3] * v[4]) for v in s.values()])
    A = np.c_[N, np.cross(P, N)]  # movement along the push
    k0 = np.diag([1e-3] * 3 + [1e-2] * 3)
    x = np.zeros(6)

    def out_of_balance(x):
        d = -(A @ x) - gap
        return A.T @ (ka * np.maximum(d, 0)) + load - k0 @ x, d

    for _ in range(400):
        f, d = out_of_balance(x)
        if np.linalg.norm(f) < 1e-7 * np.linalg.norm(load):
            break
        on = d > 0
        K = (A[on] * ka[on, None]).T @ A[on] + k0
        dx, t = np.linalg.solve(K, f), 1.0
        energy = lambda y: 0.5 * (ka * np.maximum(-(A @ y) - gap, 0) ** 2).sum() - load @ y + 0.5 * y @ k0 @ y
        e, slope = energy(x), f @ dx
        while energy(x + t * dx) > e - 1e-4 * t * slope and t > 1e-9:
            t *= 0.5
        x = x + t * dx
    else:
        raise ValueError(("No balance", np.linalg.norm(f)))
    p = ka * np.maximum(-(A @ x) - gap, 0)
    split, i = {}, 0
    for k, v in s.items():
        split[k] = p[i : i + len(v[0])]
        i += len(v[0])
    return x, split, s


def summary(x, force, s):
    out = {}
    for k, f in force.items():
        if f.sum() < 0.01:
            continue
        p, n, _, area, _ = s[k]
        out[k] = {"N": round(float(np.linalg.norm(f @ n)), 1), "peak_MPa": round(float(f.max() / area), 2),
                  "loaded_mm2": round(float((f > 0).sum() * area), 1)}
        if k in FLANKS:
            c = f @ p / f.sum()
            out[k]["centre_x_r_mm"] = [round(float(c[0]), 2), round(float(np.hypot(*c[1:])), 2)]
        if k == "bore":
            # Dowel is a rigid beam on the two ears, 4.05 mm either side
            q = (f[:, None] * n).sum(0)
            m = np.cross(p, f[:, None] * n).sum(0)
            half = (M.HALF + M.TONGUE + M.SIDE_GAP) / 2
            # force at +half and -half from force and couple balance
            swap = np.array([0, m[2], -m[1]]) / (2 * half)
            ears = [np.linalg.norm(q / 2 + e * swap) for e in (1, -1)]
            out[k]["ear_N"] = [round(float(e), 1) for e in ears]
            out[k]["ear_MPa"] = round(max(ears) / (M.PIN_D * (M.HALF - M.TONGUE - M.SIDE_GAP)), 2)
    turn = np.degrees(x[3:])
    out["thumb_moves"] = {"at_pad_mm": round(float(np.linalg.norm(x[:3] + np.cross(x[3:], grip_contacts()["thumb_proximal"]["at"]))), 2),
                          "swing_deg": round(float(-turn[0]), 3), "twist_deg": round(float(np.hypot(*turn[1:])), 3)}
    return out


def cases():
    unit, need, arm = lines()
    contact = grip_contacts()
    a = contact["thumb_proximal"]
    around = np.cross(a["bottle_axis"], a["push"])
    pushes = {"bottle on proximal link": (a["push"], a["at"]),
              "bottle on distal link": (contact["thumb_distal"]["push"], contact["thumb_distal"]["at"])}
    for n, d in (("down", a["bottle_axis"]), ("up", -a["bottle_axis"]), ("around", around), ("back", -around)):
        pushes[f"friction {MU} {n}"] = (a["push"] + MU * d, a["at"])
    for moment in MOMENTS:
        for n, (f, at) in pushes.items():
            for flexor in ((need, 0.0) if n == "bottle on proximal link" else (need,)):
                w = wrench(f, at) + flexor * unit["flex"]
                size = moment / -w[3]
                yield f"{moment / 1000:.2f} Nm, {n}" + (", no flexor pull" if not flexor else ""), size * w, size, size * flexor
    w = wrench(a["push"], a["at"]) + need * unit["flex"]
    size = MOMENTS[-1] / -w[3]
    yield f"0.85 Nm plus {SIDE_LINE:.0f} N on the opposition line", size * w + SIDE_LINE * unit["side"], size, size * need


def run(shim=False):
    unit, need, arm = lines()
    rows, forces = {}, {}
    for name, load, size, flexor in cases():
        x, f, s = solve(load, shim)
        rows[name] = {"bottle_push_N": round(size, 1), "flexor_N": round(flexor, 1), "about_dowel_Nmm": round(-load[3], 0), **summary(x, f, s)}
        forces[name] = f
    return {"flexor_N_per_N_of_push": round(need, 2), "flexor_arm_at_mcp_mm": round(arm, 2),
            "contact_area_mm2": {k: round(len(v[0]) * v[3], 1) for k, v in surfaces().items() if k in FLANKS},
            "cases": rows}, forces


if __name__ == "__main__":
    print(json.dumps(run()[0], indent=1))
