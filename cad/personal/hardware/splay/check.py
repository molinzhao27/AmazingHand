"""Checks on the module's solids, its hard limits and the bench settings. python check.py; non-zero exit on a failure.

Runs the groups side by side, well under a minute. Writes report.json.
CAD and arithmetic only: nothing here has been printed or loaded.
"""

import json
import sys
from concurrent.futures import ProcessPoolExecutor
from itertools import combinations
from math import exp, pi, radians

import trimesh

import module as m
import settings as st
from module import HERE

STATES = {"rest": (2.0, 0.0, m.S_MIN), "cage on the front wall": (0.0, 0.0, m.S_MIN), "5 N preload": (2.0, 0.0, m.length(5.0)),
          "working point": (11.0, 5.0, m.S_MIN), "drawbar on the rear wall, cage on the front wall": (0.0, m.STROKE, m.S_MIN),
          "drawbar on the rear wall, long finger-line travel": (14.0, m.STROKE - 14.0, m.S_MIN)}
# threads in nuts overlap by design
MATES = {frozenset(p) for p in (("cage_screw_M3x6", "cage_nut_M3"), ("drawbar_screw_M3x6", "drawbar_nut_M3"),
                                ("screw_M2x16", "wheel_nut_M2"), ("screw_M2x16", "rod_nut_M2"))}


def hit(a, b):
    p, q = a.BoundingBox(), b.BoundingBox()
    if (p.xmin > q.xmax or q.xmin > p.xmax or p.ymin > q.ymax or q.ymin > p.ymax or p.zmin > q.zmax or q.zmin > p.zmax):
        return 0.0
    return a.intersect(b).Volume()


def clashes(parts):
    out = {}
    for a, b in combinations(parts, 2):
        if frozenset((a, b)) in MATES:
            continue
        # a line is wound round its own clamp screw between the washers, so those pairs are not compared
        if any("line" in v for v in (a, b)) and any(k in a + b for k in ("washer", "M3x6")):
            continue
        v = hit(parts[a], parts[b])
        if v > 1e-3:
            out[f"{a} / {b}"] = round(v, 3)
    return out


def travel(name):
    c, x, s = STATES[name]
    bad = clashes(m.assembly(c, x, s) | m.lines(c, x))
    return [(not bad, f"no part or line overlaps another: {name}", bad or "clear")]


def stops():
    out, lim = [], m.limits()
    p = m.assembly(0.0, m.STROKE)
    over = hit(m.go(p["drawbar"], y=-0.2), p["housing"])
    out.append((p["drawbar"].distance(p["housing"]) < 1e-6 and over > 1, "drawbar lands flat on the rear wall, contact mm2", round(over / 0.2, 1)))
    out.append((lim["left_before_solid_mm"] > 0.8, "drawbar on the wall, cage on the front wall: spring still short of solid by, mm", lim["left_before_solid_mm"]))
    out.append((lim["drawbar_on_rear_wall_cage_on_front_wall"]["nominal_N"] <= 16, "and pulls the finger line with at most, N", lim["drawbar_on_rear_wall_cage_on_front_wall"]))
    p = m.assembly(2.0, 0.0, m.S_MIN)
    out.append((p["wheel"].distance(p["drawbar"]) < 1e-6, "wheel screwed home rests on the rod end; preload, N", lim["preload_wheel_home"]))
    gap = min(p[k].distance(p["housing"]) for k in ("drawbar", "cage", "wheel"))
    out.append((p["cage"].distance(p["drawbar"]) < 1e-6 and gap > 0.15, "closed: drawbar rests on the cage, both clear of the housing, mm", round(gap, 2)))
    for s, what in ((m.S_MIN, "wheel home"), (m.length(5.0), "5 N preload")):
        tip = s + m.DISC - 2.1 - m.SCREW2
        out.append((8.0 < tip < m.NUT2[0], f"M2x16 passes right through the rod nut, {what}, mm past", round(m.NUT2[0] - tip, 1)))
    room = m.WINDOW - m.length(5.0) - m.DISC
    out.append((room > 1, "5 N preload: wheel clear of the clamp tray, mm", round(room, 1)))
    return out


def release():
    body, parts = m.housing(False), m.assembly(2.0)
    p = parts.pop("plug")
    y = m.SEAT + 0.5
    held = min(hit(m.go(p, z=1.0), body), hit(m.go(p, y=1.5, z=1.0), body))
    free = max(hit(m.go(p, y=a, z=z), body) for a, z in [(0.0, 0), (1.0, 0), (y, 0), (y, 1), (y, 3), (y, 6), (y, 9), (y, 14)])
    back = max(hit(m.go(p, y=y - v, z=14.0), s) for v in (0, 10, 20, 30) for s in parts.values())
    return [(p.distance(body) < 1e-6, "plug bears on the front wall when seated", "touching"),
            (held > 0.5, "seated, or pulled out only 1.5 mm, the plug cannot lift, mm3 in the way", round(held, 1)),
            (free < 1e-3, f"pulled {y} mm it lifts straight out, overlap mm3", round(free, 4)),
            (back < 1e-3, "lifted 14 mm it can go 30 mm towards the servo over everything, overlap mm3", round(back, 4)),
            (m.SPRING["rate"] * y < 2, "extra pull on the plug to unseat it, on top of the reading, N", round(m.SPRING["rate"] * y, 1))]


def build_order():
    c, b, w, h = m.cage(False), m.drawbar(), m.wheel(), m.housing(False)
    seat = -m.TRAY - m.WINDOW
    slide = max(hit(m.go(b, y=-m.CAGE - v), c) for v in (0, 5, 15, 25, 33))
    drop = max(hit(m.go(w, y=seat + m.length(5.0), z=z), c) for z in (0, 3, 6, 9, 12))
    unit = [v for k, v in m.assembly(2.0).items() if k not in ("housing", "plug") and not k.startswith("mount")]
    lift = max(hit(m.go(v, z=z), h) for v in unit for z in (0, 2, 5, 9, 14))
    side = list(m.assembly(5.0, 3.0).values())
    near = max(hit(m.go(v, x=22.0), u) for v in side for u in side)
    start = m.force(m.WINDOW - m.DISC)
    return [(slide < 1e-3, "rod slides through the cage from the servo side, overlap mm3", round(slide, 4)),
            (drop < 1e-3, "wheel drops into the window from above, overlap mm3", round(drop, 4)),
            (start < 6, "push on the spring by hand to start the M2 screw, N", round(start, 1)),
            (lift < 1e-3, "cage, drawbar and spring lower into the channel as one unit, overlap mm3", round(lift, 4)),
            (near < 1e-3, "modules fit side by side at 22 mm, the rack has 28, overlap mm3", round(near, 4))]


def scale():
    gone = m.cage(False).cut(m.cage(True))
    ys = [s.Center().y for s in gone.Solids() if s.BoundingBox().ylen < 0.55]
    want = [-m.TRAY - m.WINDOW + m.length(n) for n in range(5, 16)]
    err = max(min(abs(a - w) for a in ys) for w in want)
    return [(err < 0.02, "tension marks 5 to 15 N sit where the catalogue spring puts the wheel, mm off", round(err, 4))]


def files():
    want, out = json.loads((HERE / "module.json").read_text()), []
    for k, s in m.printed().items():
        t = trimesh.load(HERE / f"stl/{k}.stl")
        size = [round(float(v), 1) for v in t.extents]
        ok = t.is_watertight and t.body_count == 1 and abs(t.volume / s.Volume() - 1) < 0.005 and size == want["print"][k]["size_mm"]
        out.append((ok, f"stl/{k}.stl: closed, one body, matches the CAD, mm", size))
    out.append((want["limits"] == m.limits() and all(v["all_valid"] for v in want["step"].values()),
                "module.json is current and every STEP reopened valid", list(want["step"])))
    return out


def along(p, side, tension, sign, steps=4000):
    """Stretch and squash added up piece by piece from the module outwards, and the tension left at the far end."""
    ea, es = p["line_EA_N"], p["ptfe_MPa"] * pi / 4 * (2.0**2 - 1.0**2)
    k, dl, total = p["sheath_mu"] * radians(p[side]["bend_deg"]) / steps, p[side]["length_mm"] / steps, 0.0
    for _ in range(steps):
        total += tension * exp(sign * k / 2) * dl * (1 / ea + 1 / es)
        tension *= exp(sign * k)
    return total, tension


def bench():
    rep, geo, p = json.loads((HERE / "settings.json").read_text()), st.geometry(), st.inputs()
    out = [(rep == json.loads(json.dumps(st.report())), "settings.json matches bench.json and the code", "same")]
    kn = json.loads((HERE.parent / "knuckles/report.json").read_text())["knuckles"]
    diff = max(abs(g["range_mm"] - kn[n]["lines"]["side_pull_rest_to_spread_mm"]) for n, g in geo.items())
    out.append((diff < 0.006, "finger strokes agree with knuckles/report.json, mm off", round(diff, 4)))
    worst = 0.0
    for n, g in geo.items():
        for reads in (7.5, 9.5):
            (a, end), (b, _) = along(p, "finger_side", reads, -1), along(p, "servo_side", reads, 1)
            motion = g["stroke_mm"] + a + b + max(0.0, reads - p["preload_N"]) / p["spring_rate"]
            worst = max(worst, abs(motion - st.state(g, p, reads)["drum_mm"]), abs(end * exp(st.wrap(p)) - reads))
    out.append((worst < 0.01, "line motion agrees with a step-by-step sum along both sheaths, mm off", round(worst, 5)))
    fit = st.fit_spring(["800:7.50", "1000:9.45", "1300:12.40"])
    out.append((abs(fit["gain"] * 9.45 + fit["offset"] - 9.807) < 0.05, "scale correction recovers hung weights", fit))
    for n, r in rep["fingers"].items():
        t, b = r["target"], r["budget"]["bare_line_on_the_rack_board"]
        lo, hi = t["line_error_ok_mm"]
        tol = r["line_error_sum_mm"]
        out.append((t["reads_N"] <= 10 and -lo >= tol and hi >= tol, f"{n}: at {t['reads_N']} N the line may be off by, mm (all errors added: {tol})", [lo, hi]))
        out.append((b["spare_N"]["level"] > 0.5, f"{n}: stroke + {st.FREE:.0f} mm reaches the stop with the hand level; N to spare, level and on edge", b["spare_N"]))
    return out


GROUPS = [(travel, n) for n in STATES] + [(f, None) for f in (stops, release, build_order, scale, files, bench)]


def job(item):
    f, a = item
    return f(a) if a else f()


def main():
    with ProcessPoolExecutor(4) as pool:
        rows = [r for part in pool.map(job, GROUPS) for r in part]
    bad = [r for r in rows if not r[0]]
    for ok, what, v in rows:
        print("ok  " if ok else "FAIL", what, "|", v)
    print(f"{len(rows) - len(bad)} of {len(rows)} passed")
    (HERE / "report.json").write_text(json.dumps(dict(
        status="fail" if bad else "pass", scope="CAD and arithmetic only. Nothing printed, loaded or cycled.",
        checks=[dict(ok=bool(ok), check=w, value=v) for ok, w, v in rows]), indent=1) + "\n")
    return bool(bad)


if __name__ == "__main__":
    sys.exit(main())
