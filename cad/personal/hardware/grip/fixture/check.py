"""Clearances, balance and loads of the pull fixture. Writes report.json, exit code 1 on a failure.

    python check.py            four processes
"""

import json
import sys
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from itertools import combinations

import fixture as x
import loads as L
import manifold3d as mf
import numpy as np
import trimesh

f = x.f
SLED = ("saddle", "plank", "cap_stop", "pull_post")


def result(name, ok, **values):
    return name, {"pass": bool(ok), **json.loads(json.dumps(values, default=float))}


def solid(shape):
    v, t = shape.tessellate(0.05, 0.15)
    q = trimesh.Trimesh([p.toTuple() for p in v], t)
    q.merge_vertices(digits_vertex=4)
    q.update_faces(q.nondegenerate_faces())
    if not q.is_volume:
        raise ValueError(f"bad solid {q.is_watertight} {q.volume:.1f}")
    return mf.Manifold(mf.Mesh(np.array(q.vertices, np.float32), np.array(q.faces, np.uint32)))


def solids(shapes):
    return {n: solid(s) for n, s in shapes.items()}


@lru_cache
def hand_parts():
    from hardware.grip.kit import assembly as kit
    return kit.make(False)


def hand(pose, hard=False):
    from hardware.frames import Kinematics
    from hardware.grip.kit import assembly as kit
    from hardware.grip.knuckles.hand import manifold
    T = kit.transforms(Kinematics(), kit.POSES[pose], False)
    return {n: manifold(m.copy().apply_transform(T[k])) for n, (g, k, m) in hand_parts().items() if not (hard and g in kit.FLEXIBLE)}


def boxes(a, b):
    A, B = np.array(a.bounding_box()), np.array(b.bounding_box())
    return np.maximum(A[:3] - B[3:], B[:3] - A[3:])


def gap(a, b, reach=40.0):
    """Smallest distance between two groups, and the pair."""
    best = [reach, ""]
    for m, p in a.items():
        for n, q in b.items():
            if (boxes(p, q) < best[0]).all():
                d = p.min_gap(q, best[0])
                if d < best[0]:
                    best = [round(d, 2), f"{m}/{n}"]
    return best


def overlap(a, b=None):
    pairs = combinations(a, 2) if b is None else ((m, n) for m in a for n in b)
    b, out = b or a, {}
    for m, n in pairs:
        if (boxes(a[m], b[n]) < -0.01).all():
            v = (a[m] ^ b[n]).volume()
            if v > 0.5:
                out[f"{m}/{n}"] = round(v, 2)
    return out


def under_the_bottle():
    return {n: s for n, s in (x.printed() | x.sled_wood()).items() if n.startswith(SLED)}


def fits(state):
    shapes = x.printed(state) | x.slide_wood(state)
    if state:
        shapes = {n: s for n, s in shapes.items() if n.startswith(("fork", "wheel", "slide", "riser")) and "pull" not in n}
    else:
        shapes |= x.sled_wood() | x.seats()
    shapes |= {f"clamp_{i}": x.cyl(*p, f.BASE_TOP, f.BASE_TOP + 40, 20) for i, p in enumerate(x.CLAMPS)}
    bench = f.wood() | x.rack_parts(state) | {"stand_base": f.b.base(), "upright": f.wp.upright()}
    parts, bench = solids(shapes), solids(bench)
    bad = overlap(parts) | overlap(parts, bench)
    return [result(f"no_overlap_slide_{state:g}", not bad, overlap_mm3=bad, solids=len(parts) + len(bench))]


def bare_lines():
    worst, pin = {}, {}
    for state in (0.0, x.SLACK):
        there = solids(x.rack_parts(state) | f.wood())
        for n in x.LINES:
            p, q = x.line_points(n, state)
            d = q - p
            line = x.cq.Solid.makeCylinder(0.25, float(np.linalg.norm(d)) - 1, x.V(*p), x.V(*d))
            worst[n] = min(worst.get(n, 99), gap({n: solid(line)}, there)[0])
            at = p + (x.PIN_XY[1] + state - p[1]) / d[1] * d
            pin[n] = min(pin.get(n, 99), abs(at[0] - x.PIN_XY[0]))
    near = min(pin.values())
    return [result("bare_lines_clear", min(worst.values()) > 2 and near > 9.5, least_mm=worst, red_pin_axis_to_line_mm=round(near, 1), pin_flange_radius_mm=9.0)]


def around_the_hand():
    """The sled may run to its stop in any direction. The bottle is meant to touch the pads, not the hard parts."""
    sled, bottle = solids(under_the_bottle()), solids({"bottle": x.bottle()})
    out = {k: gap(hand(k), sled) for k in ("rest", "clear", "bottle")}
    hard = {k: gap(hand(k, True), bottle) for k in out}
    return [result("sled_clears_the_hand", min(v[0] for v in out.values()) > x.TRAVEL + 1, gap_mm=out, sled_travel_mm=x.TRAVEL, hard_parts_to_bottle_mm=hard)]


def way_in():
    """Thumb held under the palm by its swing line. The sled without its pull post slides in from the fingertips, then the bottle comes in
    end first from the little side, then the post goes on. The thumb cannot swing in once the bottle is there."""
    h, d = hand("clear"), np.array(x.xy(0, 1)) - np.array(x.xy(0))
    sled = {n: s for n, s in under_the_bottle().items() if n != "pull_post"}
    sweep = [99.0, ""]
    for v in np.arange(0.0, 161.0, 20.0):
        sweep = min(sweep, gap(h, solids({n: q.moved(x.cq.Location(x.V(*(d * v), 0))) for n, q in sled.items()})))
    way = solids({"bottle": x.bottle(below=280.0)})
    hard = {n: m for n, m in h.items() if hand_parts()[n][0] not in ("foam", "soft")}
    bottle, late = gap(hard, way), gap(hand("rest", True), way)
    fixed = gap(way, solids({"cap_stop": x.printed()["cap_stop"]}))
    return [result("way_in", min(sweep[0], bottle[0]) > 1 and late[0] < 0.1, sled_mm=sweep, bottle_to_hard_parts_mm=bottle, thumb_not_swung_first_mm=late, bottle_to_cap_stop_mm=fixed)]


def balance():
    """Weight must sit inside the three marbles with the bottle's centre 25 mm either way."""
    a, total, out = np.array(x.MARBLES), L.BOTTLE_G + L.SLED_G, {}
    for cg in (-35.0, -10.0, 15.0):
        share = np.linalg.solve(np.vstack([np.ones(3), a.T]), [1, cg * L.BOTTLE_G / total, 0])
        out[f"{cg:g}"] = (share * total / 1000 * x.G).round(2).tolist()
    room = [min(s - q[0], q[1] - s, v - q[2], q[3] - v) for s, v in x.MARBLES for q in [x.TRACKS["track_thumb" if s < 0 else "track_little"]]]
    return [result("three_marbles_loaded", min(map(min, out.values())) > 0.5, load_N_by_bottle_centre=out),
            result("marbles_stay_on_the_track", min(room) > x.TRAVEL / 2 + 1, to_the_edge_mm=min(room), marble_travel_mm=x.TRAVEL / 2)]


def slide():
    """Ten weights hang behind the desk end. The board tips on the rear glides and is held down by the rail lips."""
    w = sum(L.weights(L.STAGES[-1]).values()) / 1000 * x.G
    pivot = x.REAR_GLIDES[0][1]
    back, height = pivot - (x.IDLER_Y - x.WHEEL_R), x.LINE_Z - x.SLIDE_Z[0]
    lever = f.SHIFT[1] + x.rk.RAIL_Y[0] - pivot
    lip = max(0.0, w * (back - height) / lever)
    stress = w * back / ((x.SLIDE[1] - x.SLIDE[0]) * x.THIN**2 / 6)
    drag = L.MU_SLIDE * (w + 2 * lip)
    after = {n: round(x.SLACK - x.HANG - s, 1) for n, s in L.STROKE.items()}
    return [result("slide_holds_and_lets_go", lip < 40 and stress < 5 and drag < 0.8 * w, weights_N=round(w, 1), rail_lip_N=round(lip, 1), board_mpa=round(stress, 2),
                   hand_pull_to_load_N=round(w + drag, 1), push_left_to_go_slack_N=round(w - drag, 1)),
            result("everything_goes_slack", min(after.values()) > 5, slack_after_landing_mm=x.SLACK - x.HANG, less_the_whole_finger_stroke_mm=after)]


def run(job):
    return globals()[job[0]](*job[1:])


def main():
    jobs = [("around_the_hand",), ("way_in",), ("fits", 0.0), ("fits", x.SLACK), ("bare_lines",), ("balance",), ("slide",)]
    with ProcessPoolExecutor(4) as pool:
        report = dict(r for rows in pool.map(run, jobs) for r in rows)
    report |= dict(result(n, ok, **v) for n, ok, v in L.checks())
    (x.HERE / "report.json").write_text(f.tidy(report))
    for n, v in report.items():
        print("ok  " if v["pass"] else "FAIL", n, v)
    return 0 if all(v["pass"] for v in report.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
