"""Line motion, tension targets and tolerances for the four spread lines. Quasi-static; mm, N, deg.

    python settings.py                      # prints the table, writes settings.json and settings.csv
    python settings.py spring 500:4.8 ...   # hung grams : scale reading, gives the scale correction for bench.json
    python settings.py geometry             # re-reads the strokes from ../knuckles into geometry.json

Everything in ASSUMED is a placeholder. Put bench readings in bench.json (null = not measured yet) and run again.
The model: finger stroke, stretch of the line, squash of the PTFE sheath, then the module's spring.
"""

import csv
import json
import sys
from math import degrees, exp, pi, radians

import module as m
from module import HERE

ASSUMED = dict(
    return_rest_N=2.75,  # knuckles/README.md asks for 2.5 to 3 N at rest
    cord_strain=0.5,  # stretch of the return cord at rest; its 9.1 mm free span makes this decide the rise. 0.2 to 1.0
    sheath_mu=0.12,  # 0.04 to 0.21, sources in selection/DECISION.md
    line_EA_N=8000.0,  # the same guess as selection/study.py, line not chosen
    ptfe_MPa=600.0,  # published 600 to 700 in compression, new and cold
)
LINE_GAP = (1.0 - 0.5) / 2  # the line can sit this far off the sheath axis
SLACK = 1.5  # line paid out past "just snug" at release, so nothing holds the finger off its rest stop
REST_GAP = sum(m.SET_MARKS) / 2  # cage to front wall at rest, between the SET marks
MARGIN = 1.0  # N above what holds the finger on its spread stop, and the least opening force of the spring
KEEP = 1.0  # mm of drawbar travel never used
RADIUS = 3.25  # drum, centre of the line, side channels of the rack
FREE = 10.0  # line the rack can pull beyond the finger's own stroke, about


def geometry():
    return json.loads((HERE / "geometry.json").read_text())


def read_geometry():
    """Line and cord paths from the knuckles, between the real stops (half a degree outside each range)."""
    sys.path.insert(0, str(HERE.parents[1]))
    import numpy as np

    from hardware.knuckles.module import SPECS, STOP_MARGIN, build
    from mechanism import dimensions

    kn = json.loads((HERE.parent / "knuckles/report.json").read_text())["knuckles"]
    size = lambda p: float(np.linalg.norm(np.diff(np.array(p), axis=0), axis=1).sum())
    out = {}
    for n, spec in SPECS.items():
        k = build(n)
        side, cord = lambda q: size(k["paths"](q)["side"]), lambda q: size(k["return_path"](q))
        lo, hi = spec.limits[0] - STOP_MARGIN, spec.limits[1] + STOP_MARGIN
        arm = lambda f, q: abs(f(q + 0.05) - f(q - 0.05)) / radians(0.1)
        r = kn[n]["return_cord"]
        out[n] = dict(stops_deg=[lo, hi], range_deg=list(spec.limits), range_mm=round(side(spec.limits[0]) - side(spec.limits[1]), 3),
                      stroke_mm=round(side(lo) - side(hi), 3), cord_stretch_mm=round(cord(hi) - cord(lo), 3),
                      cord_free_mm=round(cord(0), 2), side_arm_mm=[round(arm(side, q), 2) for q in (lo, hi)],
                      cord_arm_mm=[round(arm(cord, q), 2) for q in (lo, hi)], gravity_Nmm=r["gravity_Nmm"],
                      curl_Nmm=r["curl_line_at_10N_Nmm"], reach_mm=round(spec.pivot + sum(dimensions()[n].lengths), 1))
    (HERE / "geometry.json").write_text(json.dumps(out, indent=1) + "\n")
    return out


def inputs(finger=None, **change):
    """Assumptions with the bench readings laid over them."""
    b = json.loads((HERE / "bench.json").read_text())
    p = dict(ASSUMED) | {k: b[k] for k in ("sheath_mu", "line_EA_N", "ptfe_MPa") if b.get(k) is not None}
    p |= dict(squash=b["squash_mm_per_N"], finger_side=b["finger_side"], servo_side=b["servo_side"],
              preload_N=m.force(m.S_MIN), spring_rate=m.SPRING["rate"], scale=b["scale"], full=None, touch=None)
    if finger:
        f = b["fingers"][finger]
        p |= dict(full=f["return_full_N"], touch=f["scale_at_spread_stop_N"])
        if f["return_rest_N"] is not None:
            p["return_rest_N"] = f["return_rest_N"]
    return p | change


def cord_full(g, p):
    """Return pull with the finger on its spread stop. A cord stretched by strain e at rest stiffens the shorter e is."""
    if p["full"] is not None:
        return p["full"]
    e, t0 = p["cord_strain"], p["return_rest_N"]
    return t0 * (1 + (1 + e) / (e * g["cord_free_mm"]) * g["cord_stretch_mm"])


def hold(g, p, gravity=1.0):
    """Line tension at the knuckle that just holds the spread stop. gravity 1 = finger on edge, spreading upwards."""
    return (cord_full(g, p) * g["cord_arm_mm"][1] + gravity * g["gravity_Nmm"]) / g["side_arm_mm"][1]


def wrap(p, side="finger_side"):
    return p["sheath_mu"] * radians(p[side]["bend_deg"])


def need(g, p, gravity=1.0):
    """Tension at the module that holds the spread stop: measured if known, else through the sheath's friction."""
    return p["touch"] if p["touch"] is not None else hold(g, p, gravity) * exp(wrap(p))


def give(p, side="finger_side"):
    """Line lost to stretch and sheath squash per newton at the module, mm/N."""
    if side == "finger_side" and p["squash"] is not None:
        return p["squash"]
    w = wrap(p, side) * (1 if side == "finger_side" else -1)
    mean = (1 - exp(-w)) / w if abs(w) > 1e-9 else 1.0
    return mean * p[side]["length_mm"] * (1 / p["line_EA_N"] + 1 / (p["ptfe_MPa"] * pi / 4 * (2.0**2 - 1.0**2)))


def state(g, p, reads):
    """Positions with the finger on its spread stop and `reads` N at the module, from the snug rest position."""
    cage = g["stroke_mm"] + reads * give(p)
    gap = max(0.0, reads - p["preload_N"]) / p["spring_rate"]
    return dict(cage_mm=cage, gap_mm=gap, reserve_mm=m.STROKE - REST_GAP - cage - gap,
                drum_mm=cage + gap + reads * give(p, "servo_side"))


def reading_at_reserve(g, p, reserve):
    lo, hi = 0.0, 40.0
    for _ in range(50):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if state(g, p, mid)["reserve_mm"] > reserve else (lo, mid)
    return lo


def within_budget(g, p):
    """Highest reading the rack reaches when it may pull the finger's stroke plus FREE, starting from the slack."""
    lo, hi = 0.0, 40.0
    for _ in range(50):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if state(g, p, mid)["drum_mm"] + SLACK < g["range_mm"] + FREE else (lo, mid)
    return lo


def budget(n, g, **change):
    p = inputs(n, **change)
    t = within_budget(g, p)
    s, edge, level = state(g, p, t), need(g, p, 1), need(g, p, 0)
    return dict(motion_mm=round(g["range_mm"] + FREE, 1), degrees=round(degrees((g["range_mm"] + FREE) / RADIUS)),
                reads_N=round(t, 1), gap_mm=round(s["gap_mm"], 1), spare_N=dict(level=round(t - level, 1), on_edge=round(t - edge, 1)),
                goes_to=dict(slack=SLACK, finger=g["stroke_mm"], finger_side_line_and_sheath=round(t * give(p), 1),
                             servo_side_line_and_sheath=round(t * give(p, "servo_side"), 1), spring=round(s["gap_mm"], 1)))


def line_errors(p):
    """What moves the line without the servo, +- mm. Friction hysteresis is in the tension, not here."""
    n = p["finger_side"]["length_mm"]
    return dict(arm_changes_sheath_bend_by_90deg=round(LINE_GAP * pi / 2, 2), cage_set_anywhere_between_marks=1.0,
                knots_and_wraps_seating=0.5, sheath_warms_5C=round(1.42e-4 * 5 * n, 2), servo_backlash_and_step=0.06)


def finger(n, g):
    p = inputs(n)
    t_need = need(g, p)
    aim = max(t_need, p["preload_N"]) + MARGIN
    aim = round(aim * 2 + 0.4999) / 2  # up to the next half newton
    s, at_need = state(g, p, aim), state(g, p, t_need)
    top = reading_at_reserve(g, p, KEEP)
    motion = s["drum_mm"] + SLACK
    low = p | dict(return_rest_N=2.5)
    cases = dict(
        nominal_level=need(g, inputs(n), 0), nominal_on_edge=t_need, friction_0p21=need(g, inputs(n, sheath_mu=0.21)),
        friction_0p04=need(g, inputs(n, sheath_mu=0.04)), stiff_cord_3N_20pct=need(g, inputs(n, cord_strain=0.2, return_rest_N=3.0)),
        soft_cord_100pct=need(g, inputs(n, cord_strain=1.0)),
        sheath_bend_360=need(g, inputs(n, finger_side=p["finger_side"] | dict(bend_deg=360))))
    err = line_errors(p)
    return dict(
        stroke_stop_to_stop_mm=g["stroke_mm"], stroke_in_range_mm=g["range_mm"],
        return_N=dict(rest=round(p["return_rest_N"], 2), spread_stop=round(cord_full(g, p), 2)),
        holds_stop_N=dict(at_knuckle=round(hold(g, p), 1), at_module=round(t_need, 1)),
        target=dict(reads_N=aim, on_printed_scale=round((aim - p["scale"]["offset"]) / p["scale"]["gain"], 1),
                    gap_mm=round(s["gap_mm"], 1), cage_travel_mm=round(s["cage_mm"], 1), reserve_mm=round(s["reserve_mm"], 1),
                    line_error_ok_mm=[round(at_need["drum_mm"] - s["drum_mm"], 1), round(state(g, p, top)["drum_mm"] - s["drum_mm"], 1)],
                    N_per_mm_of_line=round(1 / (1 / p["spring_rate"] + give(p) + give(p, "servo_side")), 2)),
        drum=dict(motion_mm=round(motion, 1), degrees=round(degrees(motion / RADIUS)), extra_over_stroke_mm=round(motion - g["range_mm"], 1),
                  share_that_moves_the_finger=round(g["stroke_mm"] / motion, 2)),
        budget=dict(sheathed_to_the_rack=budget(n, g), bare_line_on_the_rack_board=budget(n, g, servo_side=dict(length_mm=0.0, bend_deg=0.0)),
                    bare_and_finger_side_bend_90=budget(n, g, servo_side=dict(length_mm=0.0, bend_deg=0.0),
                                                        finger_side=p["finger_side"] | dict(bend_deg=90))),
        coming_back=dict(line_may_still_hold_N=round((low["return_rest_N"] * g["cord_arm_mm"][0] - g["gravity_Nmm"] - g["curl_Nmm"]) / g["side_arm_mm"][0], 1)),
        reading_needed_if_N={k: round(v, 1) for k, v in cases.items()}, reaches_stop={k: bool(v <= aim) for k, v in cases.items()},
        highest_reading_with_travel_left_N=round(top, 1),
        stop_load_Nmm=dict(at_target=round(max(0.0, aim * exp(-wrap(p)) - hold(g, p, 0)) * g["side_arm_mm"][1]),
                           drawbar_on_wall_no_friction=round(m.limits()["drawbar_on_rear_wall_cage_on_front_wall"]["range_N"][1] * g["side_arm_mm"][1]),
                           from_5N_across_fingertip=round(5 * g["reach_mm"])),
        line_error_sum_mm=round(sum(err.values()), 2))


def report():
    p, g = inputs(), geometry()
    return dict(note="Calculated. Replace the assumptions through bench.json.", inputs={k: v for k, v in p.items() if k not in ("full", "touch")},
                measured=[k for k, v in json.loads((HERE / "bench.json").read_text()).items() if k in ASSUMED and v is not None],
                line_errors_mm=line_errors(p), line_lost_per_N_mm=dict(finger_side=round(give(p), 3), servo_side=round(give(p, "servo_side"), 3)),
                rest=dict(cage_gap_mm=list(m.SET_MARKS), slack_paid_out_mm=SLACK), rack=dict(radius_mm=RADIUS, free_travel_mm=FREE, lane_pitch_mm=28), limits=m.limits(),
                fingers={n: finger(n, v) for n, v in g.items()})


def fit_spring(pairs):
    """True newtons = gain * reading + offset, from hung weights."""
    rows = [(float(a) * 9.80665e-3, float(b)) for a, b in (x.split(":") for x in pairs)]
    if len(rows) < 3:
        raise SystemExit("Give at least three weights, all heavy enough to open the gap.")
    n, sx, sy = len(rows), sum(b for _, b in rows), sum(a for a, _ in rows)
    gain = (n * sum(a * b for a, b in rows) - sx * sy) / (n * sum(b * b for _, b in rows) - sx * sx)
    offset = (sy - gain * sx) / n
    worst = max(abs(gain * b + offset - a) for a, b in rows)
    return dict(gain=round(gain, 3), offset=round(offset, 2), worst_miss_N=round(worst, 2), rate_in_tolerance=bool(abs(gain - 1) <= 0.1))


def main():
    if sys.argv[1:2] == ["geometry"]:
        return print(json.dumps(read_geometry(), indent=1))
    if sys.argv[1:2] == ["spring"]:
        return print(json.dumps(fit_spring(sys.argv[2:]), indent=1))
    r = report()
    (HERE / "settings.json").write_text(json.dumps(r, indent=1) + "\n")
    cols = ["finger", "stroke_mm", "holds_stop_N", "target_N", "gap_mm", "cage_travel_mm", "reserve_mm", "error_short_mm", "error_long_mm",
            "drum_motion_mm", "drum_deg", "in_budget_N", "in_budget_spare_level_N", "in_budget_spare_on_edge_N"]
    with (HERE / "settings.csv").open("w", newline="") as fh:
        w = csv.writer(fh, lineterminator="\n")
        w.writerow(cols)
        print(*cols, sep="\t")
        for n, f in r["fingers"].items():
            t, d, b = f["target"], f["drum"], f["budget"]["bare_line_on_the_rack_board"]
            line = [n, f["stroke_stop_to_stop_mm"], f["holds_stop_N"]["at_module"], t["on_printed_scale"], t["gap_mm"], t["cage_travel_mm"],
                    t["reserve_mm"], *t["line_error_ok_mm"], d["motion_mm"], d["degrees"], b["reads_N"], *b["spare_N"].values()]
            w.writerow(line)
            print(*line, sep="\t")


if __name__ == "__main__":
    main()
