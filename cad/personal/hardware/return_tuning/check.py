"""Checks on the jig solids, the force range and the calibration maths. python check.py; exits non-zero on a failure."""

import sys
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from math import degrees, exp, pi

import numpy as np

import calibrate as cal
import fixture as fx
from mechanics import SPRING, fingers, spring_force
from fixture import Vector, box, cyl, digit, dimensions

STRAIGHT = 17.0  # hook reading with the digit straight: shuttle 4 mm clear of the front wall
ANCHOR = (fx.CHANNEL - fx.SLIDER_BACK - (fx.BOLT_L - fx.SLIDER_WALL - (fx.REAR - fx.SEAT) - 0.5 - fx.KNOB_WEB - 2.4), fx.CHANNEL - fx.SLIDER_BACK)


def hit(a, b):
    p, q = a.BoundingBox(), b.BoundingBox()
    if p.xmin > q.xmax or q.xmin > p.xmax or p.ymin > q.ymax or q.ymin > p.ymax or p.zmin > q.zmax or q.zmin > p.zmax:
        return 0.0
    return a.intersect(b).Volume()


def move(s, x=0, y=0, z=0):
    return s.translate(Vector(x, y, z))


def lane():
    """Shuttle, spring, slider and bolt over the whole travel, and the lift-out release."""
    body, out = fx.tensioner(False), []
    for hook, post in ((14.5, ANCHOR[0]), (21.8, 65.5), (STRAIGHT, ANCHOR[1]), (41.5, 66.0)):
        p = fx.lane(hook, post)
        worst = max(hit(s, body) for s in p.values())
        moving = {k: s for k, s in p.items() if k in ("shuttle", "slider", "spring", "pull_bolt")}
        cross = max(hit(moving[a], moving[b]) for a, b in (("shuttle", "spring"), ("slider", "spring"), ("slider", "pull_bolt"), ("shuttle", "slider")))
        out.append((worst < 1e-3 and cross < 1e-3, f"lane clear at shuttle {hook:.1f}, anchor {post:.1f}", f"{worst:.4f}/{cross:.4f} mm3"))
    p = {k: s for k, s in fx.lane(21.8, 65.5).items() if k in ("slider", "pull_bolt", "knob", "knob_nut", "knob_washer")}
    held = max(hit(move(s, z=2), body) for s in p.values())
    out.append((held > 1, "knob cannot ride up while seated", f"{held:.1f} mm3 blocks it"))
    back = {k: move(s, y=-fx.SEAT - 0.2) for k, s in p.items()}
    free = max(hit(move(s, z=z), body) for s in back.values() for z in (0, 1, 3, 6, 10))
    out.append((free < 1e-3, f"pulled back {fx.SEAT + 0.2:.1f} mm the anchor lifts out", f"{free:.4f} mm3"))
    low = min(s.BoundingBox().zmin for k, s in fx.lane(30, 70).items() if k not in ("slider", "knob", "pull_bolt", "knob_nut", "knob_washer"))
    out.append((low - fx.FLOOR >= 1.0, "shuttle hardware floats above the floor, mm", round(low - fx.FLOOR, 2)))
    tail = cyl((fx.PINCH[0] + 1.75, -21.8 + 8.5, fx.LINE_Z + .1), (5.5, -fx.CHANNEL - fx.REAR - 8, fx.LINE_Z + 4.6), 0.5)
    p = fx.lane(21.8, 65.5)
    rub = {k: round(hit(tail, s), 4) for k, s in {**p, "body": body}.items() if k in ("spring", "slider", "body", "knob", "pull_bolt") and hit(tail, s) > 1e-4}
    out.append((not rub, "tail of the line runs clear to the rear", rub or "clear"))
    return out


def seat():
    """The hand's own index base in the mount, its bolts, and the line from tab to shuttle."""
    spec, out = dimensions()["index"], []
    m, base = fx.mount(spec), digit.build_digit(*spec.parameters(), screw_side=-1)["base"]
    put = lambda s: fx.seat(s, spec.seat_deg)
    drag = max(hit(put(move(base, y=y)), m) for y in (0, 1, 3, 6, 9))
    out.append((drag < 1e-3, "index base slides in and seats, overlap", f"{drag:.4f} mm3"))
    gap = m.distance(put(base))
    out.append((0.0 < gap <= 0.21, "seat clearance, mm", round(gap, 3)))
    a, b = fx.seat_point((0, 0, 0), spec.seat_deg), fx.seat_point((0, 10, 0), spec.seat_deg)
    tilt = degrees(np.arctan2(b[0] - a[0], b[1] - a[1]))
    f = np.array(spec.frame)[:3, 1]
    hand = degrees(np.arctan2(f[2], np.hypot(f[0], f[1])))
    out.append((abs(tilt - hand) < 0.05, "tab pitch, jig / hand assembly, deg", f"{tilt:.2f} / {hand:.2f}"))
    bolts = [put(cyl((x, y, -30), (x, y, 30), 2.0)) for x, y in digit.base_interface(spec.lengths, spec.widths)["bolt_xy"]]
    rub = max(hit(s, t) for s in bolts for t in (m, put(base), fx.rail(spec, False)))
    keys = [put(cyl((x, y, z), (x, y, z * 6), 3.9)) for (x, y) in digit.base_interface(spec.lengths, spec.widths)["bolt_xy"] for z in (-7.2, 7.5)]
    out.append((rub < 1e-3 and max(hit(s, m) for s in keys) < 1e-3, "both M2 bolts pass, heads and nuts reachable", f"{rub:.4f} mm3"))
    c, z = np.array(fx.line_corner(spec)), digit.base_interface(spec.lengths, spec.widths)["flexor_exit"][2]
    path = [fx.seat_point((0, -9, z), spec.seat_deg), tuple(c), (c[0], fx.FRONT_Y - 3, c[2])]
    rods = [cyl(p, q, 0.5) for p, q in zip(path, path[1:])]
    body = fx.in_rig(fx.tensioner(False), spec)
    worst = max(hit(r, s) for r in rods for s in (m, put(base), body))
    u, v = (np.subtract(q, p) / np.linalg.norm(np.subtract(q, p)) for p, q in zip(path, path[1:]))
    out.append((worst < 1e-3, "0.5 mm line clears every hole, bare", f"{worst:.4f} mm3, one {degrees(np.arccos(u @ v)):.1f} deg bend"))
    off = fx.in_rig(cyl((0, 0, fx.LINE_Z), (0, 1, fx.LINE_Z), 0.1), spec).Center()
    out.append((abs(off.x - c[0]) + abs(off.z - c[2]) < 1e-6, "mount and tensioner lines are in one axis", "0.000 mm"))
    return out


def sweep():
    """Finger against mount, rail and desk from straight to full flexion."""
    spec = dimensions()["index"]
    parts = digit.build_digit(*spec.parameters(), screw_side=-1)
    still, out = [fx.mount(spec), fx.rail(spec, False)], []
    top = np.array(digit.FLEX_MAX[3])
    for name, a in (("straight", [0, 0, 0]), ("rest", spec.rest), ("curl", spec.curl), ("70 %", .7 * top), ("full", top)):
        pose = {k: fx.seat(s, spec.seat_deg) for k, s in digit.pose_digit(parts, spec.lengths, list(a)).items() if k != "base"}
        worst = max(hit(s, t) for s in pose.values() for t in still)
        low = min(s.BoundingBox().zmin for s in pose.values())
        out.append((worst < 1e-3 and low > 5, f"finger {name}: clear of the jig, height over desk", f"{worst:.4f} mm3, {low:.1f} mm"))
    return out


def other(n):
    spec = dimensions()[n]
    v = hit(fx.seat(digit.build_digit(*spec.parameters())["base"], spec.seat_deg), fx.mount(spec))
    return [(v < 1e-3, f"mount('{n}') is one valid solid and takes its base", f"{v:.4f} mm3")]


def forces():
    """Spring range and sheath stop, from the catalogue spring and digit.py's line travel."""
    out = []
    s = SPRING
    longest = ANCHOR[1] - (fx.SHUTTLE_FRONT + 0.0) + 2 * fx.POST_R
    out.append((longest < s["max_length"], "spring cannot be overstretched in the lane, mm", f"{longest:.1f} of {s['max_length']}"))
    for n, f in fingers().items():
        hook = STRAIGHT + f.pull(f.rest)
        t = lambda post, h: spring_force(post - h + 2 * fx.POST_R)
        lo, hi = t(ANCHOR[0], hook), t(ANCHOR[1], hook)
        two = hook - 2 * fx.POST_R + s["free"] + (2 - s["initial"]) / s["rate"]
        full = t(two, STRAIGHT + f.pull(f.max))
        out.append((lo < 1.6 and hi > 3.5 and full > 0.2, f"{n}: anchor {two:.1f} mm gives 2 N at rest; range, and tension left at full flexion",
                    f"{lo:.1f}..{hi:.1f} N, {full:.2f} N"))
    area = pi / 4 * (2.0 ** 2 - fx.LEDGE_D ** 2)
    out.append((5.34 / area < 5, "sheath on its ledge at the spring's 5.3 N limit, MPa", f"{5.34 / area:.1f} (20 N servo pull: {20 / area:.0f})"))
    return out


def calibration():
    """Synthetic readings with known answers, through the same functions the bench data use."""
    out, f, rng = [], fingers()["index"], np.random.default_rng(3)
    c = cal.catalogue()
    rows = [dict(mass_g=str(m), shuttle_mm="20", anchor_mm=str(20 + (m * 9.80665e-3 - c["a"]) / c["b"] + rng.normal(0, .3))) for m in (100, 150, 200, 250, 300, 400)]
    r = cal.fit_spring(rows)
    out.append((r["ok"] and abs(r["b"] / c["b"] - 1) < 0.04, "spring fit with 0.3 mm reading noise, rate error", f"{100 * (r['b'] / c['b'] - 1):.1f} %"))
    rows = [dict(dir=d, bend_deg=str(b), desk_n=str(2 * exp(s * .1 * b * pi / 180)), finger_n="2") for b in (90, 180, 360) for d, s in (("in", 1), ("out", -1))]
    out.append((abs(cal.fit_sheath(rows)["mu"] - 0.1) < 1e-3, "sheath fit returns mu", cal.fit_sheath(rows)["mu"]))

    def cord(ea, name):
        e = np.linspace(0.01, 0.6, 30)
        return [dict(cord=name, relaxed_mm="60", zero_shuttle_mm="15", dir=d, shuttle_mm=str(15 + 60 * x), force_n=str(ea * x * g)) for d, g in (("load", 1.05), ("unload", .95)) for x in e]

    stiff, soft = (cal.judge_cord(f, cord(ea, n), c) for ea, n in ((25, "stiff"), (2.0, "soft")))
    out.append((stiff["usable_bias_n"] and 2 <= stiff["usable_bias_n"][1] <= 3.5, "25 N cord (EA) passes at 2 N", stiff["usable_bias_n"]))
    out.append((not soft["usable_bias_n"] or soft["usable_bias_n"][1] <= 0.5, "2 N cord (EA) is refused above 0.5 N", soft["usable_bias_n"]))
    # A finger whose cords were cut to balance 2 N, then the MCP cord let out by 0.6 mm
    k, s0 = f.cords(2.0, 4.0)
    wrong = [s0[0] - 0.6, *s0[1:]]
    rows = []
    for t in (1.8, 2.0, 2.2):
        a = f.settle(t, k, wrong, 0.0)
        hook = STRAIGHT + f.pull(a)
        rows.append(dict(dir="close", shuttle_mm=str(hook), anchor_mm="0", force_n=str(t), mcp_deg=str(a[0]), pip_deg=str(a[1]), dip_deg=str(a[2])))
    tips = [q["shorten_cord_mm"] for q in cal.judge_finger(f, rows, c, 2.0, (0, 0), k)["cords"]]
    out.append((np.allclose(tips, [0.6, 0, 0], atol=0.05), "finger test finds a 0.6 mm slack MCP cord, mm per joint", tips))
    a = f.settle(2.0, k, s0, SPRING["rate"])
    out.append((np.allclose(a, f.rest, atol=0.2), "model holds 28/29/12 at 2 N on its side", np.round(a, 1).tolist()))
    soft_k, soft_s = f.cords(2.0, 9.0)
    start = f.rest.copy()
    f.rest = start + [1, 1, 1]  # nudge
    b = f.settle(2.0, soft_k, soft_s, 0.0)
    f.rest = start
    out.append((abs(b - start).max() > 20, "a cord stretched 9 mm at rest runs away after a 1 deg nudge", np.round(b, 0).tolist()))
    return out


JOBS = (lane, seat, sweep, forces, calibration, *[partial(other, n) for n in ("middle", "ring", "little", "thumb")])


def run(i):
    return JOBS[i]()


def main():
    bad = 0
    with ProcessPoolExecutor(6) as pool:  # each job is independent
        for job, rows in zip(JOBS, pool.map(run, range(len(JOBS)))):
            if doc := getattr(job, "__doc__", None) if not isinstance(job, partial) else None:
                print("--", doc.splitlines()[0])
            for ok, label, value in rows:
                bad += not ok
                print("ok  " if ok else "FAIL", label, "|", value)
    print("ALL CHECKS PASS" if not bad else f"{bad} FAILED")
    return bad


if __name__ == "__main__":
    sys.exit(main() > 0)
