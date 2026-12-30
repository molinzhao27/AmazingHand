"""Does each slide run by itself once its pin is out? Plain statics and energy with guessed friction, nothing measured.

    python slides.py      prints every stage

A slide sees the bare lines, the drops, its own weight, friction on the bed and the push of the rail or guide beside it.
"""

import json
from functools import lru_cache
from itertools import combinations

import numpy as np

import station as s

u = s.u
G, RHO, WHEEL_G = u.G, 0.65e-3, 12.0
WALLS = {  # x, y range, height of the wall that each side of a slide can lean on
    "main": {"left": (s.SLIDES["main"][0], s.RAIL[2], s.RAIL[3], s.RAIL_H), "right": (s.SLIDES["main"][1], u.GUIDE[2], u.GUIDE[3], u.PLY)},
    "thumb": {"left": (s.SLIDES["thumb"][0], u.GUIDE[2], u.GUIDE[3], u.PLY), "right": (s.SLIDES["thumb"][1], s.RAIL[2], s.RAIL[3], s.RAIL_H)}}


@lru_cache(None)
def bare(n, state):
    return u.bare(n, state)


@lru_cache(None)
def given_up(n, state):
    return u.given_up(n, state)


def stages(path=s.HERE / "weights.json"):
    out = {}
    for q in json.loads(path.read_text())["stages"]:
        g = q["grams"]
        out[q["name"]] = {n: float(g.get(n, g.get(u.kind(n), 0))) for n in u.LINES}
    return out | {"every line at its cap": {n: float(u.most_grams(n)) for n in u.LINES}}


def mass_g(which):
    x0, x1, y0, y1 = s.SLIDES[which]
    return (x1 - x0) * (y1 - y0) * u.PLY * RHO + WHEEL_G * len(s.LINES_OF[which])


def loads(which, grams, state=0.0, only_own=False):
    """Force and moment about the world origin, without friction and walls."""
    x0, x1, y0, y1 = s.SLIDES[which]
    own = [(np.array([(x0 + x1) / 2, (y0 + y1) / 2 + state, u.PLY / 2]), (x1 - x0) * (y1 - y0) * u.PLY * RHO)]
    own += [(np.array([u.WHEEL_X[n], u.AXLE_Y + state + 5, u.AXLE_Z]), WHEEL_G) for n in s.LINES_OF[which]]
    todo = [(p, np.array([0, 0, -m / 1000 * G])) for p, m in own]
    if not only_own:
        for n in s.LINES_OF[which]:
            e, touch, off, *_ = bare(n, state)
            t = grams[n] / 1000 * G
            todo += [(touch, t * (e - touch) / np.linalg.norm(e - touch)), (off, np.array([0, 0, -t]))]
    return sum(q for _, q in todo), sum(np.cross(p, q) for p, q in todo)


def corners(which, state):
    y0, y1 = s.SLIDES[which][2] + state, s.SLIDES[which][3] + state
    out = []
    for name, (x, a, b, h) in WALLS[which].items():
        lo, hi = max(a, y0), min(b, y1)
        if hi - lo > 1:
            out += [(name, x, lo, h, "rear"), (name, x, hi, h, "front")]
    return out


def run(which, grams, mu, state=0.0, wall_mu=None):
    """Net forward force while sliding, worst way of touching the walls, and where the bed carries the slide."""
    wall_mu = mu if wall_mu is None else wall_mu
    F, M = loads(which, grams, state)
    P = -F[2]
    f0, m0 = loads(which, grams, state, True)
    xm = m0[1] / -f0[2]
    worst = None
    for (na, xa, ya, ha, ea), (nb, xb, yb, hb, eb) in combinations(corners(which, state), 2):
        if na != nb and ea == eb:                            # a turned slide touches corner to opposite corner, or lies along one wall
            continue
        sa, sb = (1 if na == "left" else -1), (1 if nb == "left" else -1)
        # unknown pushes N of the two corners. Sideways force and turn about z balance, friction acts backwards
        # the bed carries the slide at x = (My + sum(h s N)) / P, so the pushes shift the bed's friction too
        # and it speeds up instead of turning if the turning effects balance about its own middle xm
        A = np.array([[sa, sb], [-ya * sa - wall_mu * (xa - xm) - mu * ha * sa, -yb * sb - wall_mu * (xb - xm) - mu * hb * sb]])
        r = np.array([-F[0], -(M[2] - mu * M[1] - xm * (F[1] - mu * P))])
        if abs(np.linalg.det(A)) < 1e-9:
            continue
        N = np.linalg.solve(A, r)
        if N.min() < -1e-9:
            continue
        push = float(F[1] - mu * P - wall_mu * N.sum())
        My = M[1] + ha * sa * N[0] + hb * sb * N[1]
        Mx = M[0] + wall_mu * (ha * N[0] + hb * N[1])
        q = {"net_N": push, "wall_N": float(N.sum()), "bed_N": float(P), "carried_x": float(My / P), "carried_y": float(-Mx / P)}
        if worst is None or push < worst["net_N"]:
            worst = q
    if worst is None:                                        # it wedges between the walls
        return {"net_N": -1e3, "wall_N": 1e3, "bed_N": float(P), "carried_x": 0.0, "carried_y": 0.0, "inside_mm": -1e3}
    x0, x1, y0, y1 = s.SLIDES[which]
    lo = max(y0 + state, u.BED[2])
    worst["inside_mm"] = min(worst["carried_x"] - x0, x1 - worst["carried_x"], worst["carried_y"] - lo, y1 + state - worst["carried_y"])
    return worst


def limit(ok, lo=0.0, hi=2.0):
    if not ok(lo):
        return 0.0
    while hi - lo > 1e-3:
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if ok(mid) else (lo, mid)
    return lo


def openings():
    lens = json.loads((u.f.GRIP / "kit/free_lines.json").read_text())["lengths"]
    return {n: max(lens[k][n] for k in ("rest", "clear", "straight")) - lens["bottle"][n] for n in u.LINES}


def stroke(which, need):
    grid = np.linspace(0, s.TRAVEL, 172)
    return next((float(x) for x in grid if min(given_up(n, x) - need[n] for n in s.LINES_OF[which]) >= 0), None)


def coast(which, grams, mu):
    """Stroke reached. The weights drive it until they land. Then only the slide's own motion carries it on."""
    land = stroke(which, dict.fromkeys(u.LINES, u.HANG))
    xs = np.linspace(0, land, 9)
    net = [run(which, grams, mu, x)["net_N"] for x in xs]
    if min(net) <= 0:
        return 0.0
    work = float(np.trapezoid(net, xs))                      # N mm
    m = mass_g(which)
    drop = sum(grams[n] * ((given_up(n, land) - given_up(n, land - 1)) ** 2) for n in s.LINES_OF[which])
    left = work * m / (m + drop)
    return min(s.TRAVEL, land + left / max(mu * m / 1000 * G, 1e-9))


def report():
    need = {n: u.HANG + o for n, o in openings().items()}
    out = {}
    for name, grams in stages().items():
        out[name] = {}
        for k in s.SLIDES:
            F, _ = loads(k, grams)
            open_at = stroke(k, need)
            q = run(k, grams, 0.4)
            out[name][k] = {"forward_N": round(float(F[1]), 1), "sideways_N": round(float(F[0]), 1), "starts_if_friction_below": round(limit(lambda m: run(k, grams, m)["net_N"] > 0), 2),  # noqa: B023
                            "carried_inside_the_edge_mm": round(min(run(k, grams, m, x)["inside_mm"] for m in (0.1, 0.4, 0.6) for x in (0, 10, 17)), 1), "hand_open_after_mm": round(open_at, 1),
                            "coasts_that_far_if_friction_below": round(limit(lambda m: coast(k, grams, m) >= open_at), 2),  # noqa: B023
                            "pin_pull_N": round(0.6 * float(F[1]), 1), "push_back_N": round(float(F[1] + 0.4 * (q["bed_N"] + q["wall_N"])), 1)}
    return out


if __name__ == "__main__":
    for a, b in report().items():
        for k, v in b.items():
            print(a, k, v)
