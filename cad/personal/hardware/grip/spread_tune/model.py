"""Force, travel and release window of the four spread lanes with softer returns and a cord loop. Calculation only.

    python model.py            # report.json, one minute at most

Every input that is not from an existing file is in ASSUMED. N, mm, degrees. "Desk" is the drum side of the tube, "hand" the finger side.
"""

import csv
import json
from functools import cache
from math import degrees, exp, pi, radians
from pathlib import Path

HERE = Path(__file__).resolve().parent
GRIP, HW, PERSONAL = HERE.parent, HERE.parents[1], HERE.parents[2]
FINGERS = ("index", "middle", "ring", "little")

ASSUMED = dict(
    cord_strain=0.5,        # stretch of the return cord at its rest pull. ../../splay/settings.py uses the same
    glove_mass=1.10,        # finger weight with film and pads over the bare finger
    pin_mu=0.20, pin_r=1.0, # spread dowel, pressed sideways by every line that crosses it
    main_N=2.1, assist_N=3.1,  # most in a free fist, middle finger: 3.6 N drum pull (../returns) through the equalizer
    assist_arm=0.3,         # most sideways arm of the assist line, ../../assist
    drag_N=0.05,            # left on the slack line by the sliders, from their weight. ../short_lanes says 0.04
    relax=0.10,             # return cord loses this after it has been stretched for a day. Unmeasured
    set_band_N=0.20,        # width of the accepted return pull, two steps of a 10 g scale
    read_mm=0.5,            # how well the loop length can be read through the lid slot
)
OVER, SCATTER = 1.25, 1.1 / 0.9   # project rules: ../../release/calibrate.py. SCATTER is highest over lowest break
CAP, CEILING, UNDER_WEAK = 8.0, 12.0, 0.5
SLACK, PLAY, SETTLE, SPARE = 1.5, 0.3, 0.5, 1.0     # as ../short_lanes/travel.py
RADIUS, SWEEPS = 6.75, (120, 150, 180)
NOW = dict(preload=6.9, rate=0.473, limit=7.0)      # ../short_lanes
LOOP = dict(preload=0.0, rate=0.80, limit=None)     # this folder, wanted value
RATE_OK = (0.60, 1.00)
LIGHT = dict(preload=3.6, rate=0.27, limit=7.0)     # existing cartridge, unrated 0.6 x 9 x 35 mm spring, about 4 mm of rings
LEAD_D, FORK = 0.70, 8.2                            # pencil lead, inside width of the fork
LEAD_MPA = (160.0, 220.0, 320.0)                    # as ../equalizer/balance.py: published minimum, guess, strong lot


def side(line):
    return line.endswith("_side") and line[:-5] in FINGERS


@cache
def files():
    g = json.loads((HW / "splay/geometry.json").read_text())
    t = {(r["case"], r["line"][:-5]): r for r in json.loads((GRIP / "short_lanes/travel.json").read_text())["rows"] if side(r["line"])}
    b = json.loads((HW / "layout/budget.json").read_text())
    m = {(r["case"], r["channel"][:-5]): float(r["wrap_deg"]) for r in csv.DictReader((PERSONAL / "shopping/budget/motion.csv").open()) if side(r["channel"])}
    tube = {r["tube"][:-5]: r for r in csv.DictReader((GRIP / "bench_fit/lines.csv").open()) if side(r["tube"])}
    return g, t, b, m, tube


def have(sweep):
    return (RADIUS - 0.15) * radians(sweep - 8) - 0.5


def friction(n, case="nominal", mu=None):
    """Desk pull over hand pull while pulling. While letting out it is the same factor the other way."""
    _, _, b, wrap, _ = files()
    mu = b["assumptions"][case]["mu"] if mu is None else mu
    return exp(mu * radians(b["channels"][case][n + "_side"]["hand_turn_deg"] + wrap[case, n]))


def give(n, case="nominal"):
    """Line stretch and tube squash, mm per N at the desk."""
    r = files()[1][case, n]
    return r["stretch_mm"] / r["pull_N"]


def pin(*pulls, a=ASSUMED):
    return a["pin_mu"] * a["pin_r"] * (a["main_N"] + a["assist_N"] + sum(pulls))


def curl(n, a=ASSUMED):
    """Sideways torque of both bend lines on the spread hinge. Taken as opposing whichever way the finger moves."""
    return files()[0][n]["curl_Nmm"] * a["main_N"] / 10 + a["assist_arm"] * a["assist_N"]


def rest_pull(n, a=ASSUMED, tilt=1.0):
    """Least return pull that closes the finger while it curls, and the band to set it to when new.
    tilt = share of the finger's weight that may pull it open. 1 = any way up."""
    g = files()[0][n]
    least = (tilt * g["gravity_Nmm"] * a["glove_mass"] + curl(n, a) + pin(1.5, a=a) + a["drag_N"] * g["side_arm_mm"][0]) / g["cord_arm_mm"][0]
    low = least / (1 - a["relax"])
    return least, low, low + a["set_band_N"]


def full_pull(n, rest, a=ASSUMED, span=None):
    """Return pull at the spread stop. Same law as splay/settings.py."""
    g, e = files()[0][n], a["cord_strain"]
    return rest * (1 + (1 + e) / (e * (span or g["cord_free_mm"])) * g["cord_stretch_mm"])


def hand_need(n, rest=None, gravity=1.0, extra_Nmm=0.0, a=ASSUMED, span=None):
    """Line pull at the finger that holds the spread stop. gravity 1 = spreading straight up. extra = glove, against spreading."""
    g = files()[0][n]
    rest = rest_pull(n, a)[2] if rest is None else rest
    full = full_pull(n, rest, a, span)
    side = gravity * g["gravity_Nmm"] * a["glove_mass"] + curl(n, a) + extra_Nmm
    f = 4.0
    for _ in range(20):
        f = (full * g["cord_arm_mm"][1] + side + pin(full, f, a=a)) / g["side_arm_mm"][1]
    return f


def coupler(c, f):
    return max(0.0, f - c["preload"]) / c["rate"]


def series(n, c, case="nominal"):
    return 1 / (1 / c["rate"] + give(n, case))


def working(n, c, need, case="nominal", a=ASSUMED):
    """Setting and highest working pull at the desk: aim one reading error above the need, so the highest is two above."""
    e = a["read_mm"] * series(n, c, case)
    return max(need, c["preload"]) + e, max(need, c["preload"]) + 2 * e


def line_need(n, c, f, case="nominal"):
    return files()[0][n]["stroke_mm"] + SLACK + PLAY + SETTLE + give(n, case) * f + coupler(c, f)


def sweep_for(mm):
    return degrees((mm + 0.5) / (RADIUS - 0.15)) + 8


def pull_at(n, c, mm, moved, case="nominal"):
    """Desk pull after the drum has taken in mm of line, with the finger able to move only `moved` mm."""
    lo, hi = 0.0, 400.0
    for _ in range(60):
        f = (lo + hi) / 2
        x = coupler(c, f)
        if c["limit"]:
            x = min(x, c["limit"])
        lo, hi = (f, hi) if moved + SLACK + PLAY + SETTLE + give(n, case) * f + x < mm else (lo, f)
    return lo


def cap_desk(n, case="nominal"):
    """Highest break at the desk that keeps the hand end of the tube at 8 N when the finger is forced from outside."""
    return CAP * float(files()[4][n][f"hand_share_{case}"])


def window(work, cap):
    room = cap / (OVER * work)
    return dict(work_N=work, floor_N=OVER * work, cap_N=cap, room=room, spread_allowed_pct=max(0.0, 200 * (room - 1) / (room + 1)), open=room >= SCATTER)


def glove_room(n, c, gravity, a=ASSUMED, steps=25):
    """Most glove resistance at the spread stop, N mm on the finger, that leaves a window for a 20 % spread of breaks."""
    lo, hi = 0.0, 60.0
    ok = lambda q: window(working(n, c, hand_need(n, gravity=gravity, extra_Nmm=q, a=a) * friction(n), a=a)[1], cap_desk(n))["open"]  # noqa: E731
    if not ok(0.0):
        return None
    for _ in range(steps):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if ok(mid) else (lo, mid)
    return lo


def lane(n, c):
    out = {}
    for name, grav in (("hand_flat", 0.0), ("spreading_straight_up", 1.0)):
        need = hand_need(n, gravity=grav) * friction(n)
        aim, top = working(n, c, need)
        mm = line_need(n, c, aim)
        w = window(top, cap_desk(n))
        out[name] = dict(holds_stop_hand_N=need / friction(n), holds_stop_desk_N=need, aim_N=aim) | w | dict(
            loop_mm=coupler(c, aim), line_mm=mm, sweep_deg=sweep_for(mm + SPARE), spare_mm={s: have(s) - mm for s in SWEEPS},
            finger_locked_same_drum_N=pull_at(n, c, mm, 0.0), glove_allowed_Nmm=glove_room(n, c, grav))
    return out


def lead_break(web, mpa, d=LEAD_D):
    """../equalizer formula: two loads at the web edges, two supports at the fork cheeks."""
    return 4 * pi * d**3 / 32 * mpa / (FORK - web)


def web_for(newton, mpa, d=LEAD_D):
    return FORK - 4 * pi * d**3 / 32 * mpa / newton


def lets_go(n):
    """Letting the line out: desk pull at which the finger first leaves the spread stop, and at which it is home. Hand flat."""
    g = files()[0][n]
    rest = rest_pull(n)[1]
    full = full_pull(n, rest)
    leave = (full * g["cord_arm_mm"][1] - curl(n) - pin(full, 1.0)) / g["side_arm_mm"][1] / friction(n)
    home = (rest * g["cord_arm_mm"][0] - curl(n) - pin(rest)) / g["side_arm_mm"][0] / friction(n)
    return dict(leaves_stop_desk_N=max(0, leave), home_desk_N=max(0, home))


def stuck(n, c, web_break):
    """Finger held at rest by the lock or a jam. Drum at its normal end mark, then run on to the end of 150 and 180 degrees."""
    normal = lane(n, c)["hand_flat"]["line_mm"]
    out = {"normal_mark_N": pull_at(n, c, normal, 0.0)}
    for s in (150, 180):
        out[f"runs_on_to_{s}_deg_if_the_pin_never_breaks_N"] = pull_at(n, c, have(s), 0.0)
    out["pin_breaks_N"] = web_break
    out["torque_on_the_lock_at_break_Nmm"] = web_break * files()[0][n]["side_arm_mm"][0]
    return out


CHANGES = {
    "as assumed": {}, "return cord 25 % stretched": dict(cord_strain=0.25), "return cord 100 % stretched": dict(cord_strain=1.0),
    "dowel friction 0.4": dict(pin_mu=0.4), "cord loses 25 % in a day": dict(relax=0.25), "finger and glove 25 % heavier": dict(glove_mass=1.35),
    "loop read to 1 mm": dict(read_mm=1.0),
}


def sensitivity():
    """Room (highest allowed break over lowest allowed break) with one thing changed. 1.22 or more is needed for a 20 % spread."""
    out = {}
    for k in CHANGES:
        a = ASSUMED | CHANGES[k]
        out[k] = {n: window(working(n, LOOP, hand_need(n, gravity=0, a=a) * friction(n), a=a)[1], cap_desk(n))["room"] for n in FINGERS}
    for q in (5.0, 10.0, 20.0):
        out[f"glove resists {q:g} N mm"] = {n: window(working(n, LOOP, hand_need(n, gravity=0, extra_Nmm=q) * friction(n))[1], cap_desk(n))["room"] for n in FINGERS}
    for rate in RATE_OK:
        out[f"loop {rate:.1f} N/mm"] = {n: window(working(n, LOOP | dict(rate=rate), hand_need(n, gravity=0) * friction(n))[1], cap_desk(n))["room"] for n in FINGERS}
    out["tube friction 0.21"] = {n: window(working(n, LOOP, hand_need(n, gravity=0) * friction(n, "adverse"), "adverse")[1], cap_desk(n, "adverse"))["room"] for n in FINGERS}
    out["tube friction 0.04"] = {n: window(working(n, LOOP, hand_need(n, gravity=0) * friction(n, mu=0.04))[1], CAP / friction(n, mu=0.04))["room"] for n in FINGERS}
    return out


def tilted(n, tilt=0.5):
    """Weaker return that closes the finger unless the hand is tipped more than 30 degrees the wrong way. Offered, not chosen."""
    rest = rest_pull(n, tilt=tilt)
    need = {k: hand_need(n, rest[2], gravity=g) * friction(n) for k, g in (("hand_flat", 0.0), ("spreading_straight_up", 1.0))}
    return dict(return_pull_N=rest[1:], room={k: window(working(n, LOOP, v)[1], cap_desk(n))["room"] for k, v in need.items()})


def costs():
    """Only the coupler changes. Prices from ../order and ../spring_options, before tax and postage."""
    order = {r["id"]: r for r in csv.DictReader((GRIP / "order/parts.csv").open())}
    lo, hi, roll = float(order["D6"]["low_usd"]), float(order["D6"]["high_usd"]), float(order["H6"]["low_usd"])
    total = (271.48, 411.57)  # ../order/README.md, horizontal build with catalog springs
    return dict(
        four_lanes_usd={"cord loop and lead pin, this folder": [0.0, roll], "Century 71041CS": lo, "Lee LC 026E 12 M": hi,
                        "0.7 x 9 x 35 mm pack of ten, price from a search result": 3.15, "0.6 x 9 x 35 mm pack of ten, price from a search result": 3.61},
        already_on_the_order=["H6 1 mm elastic", "D2 0.7 mm HB lead"], second_roll_if_the_first_runs_out=roll,
        horizontal_build_usd=dict(before=total, after=[round(total[0] - lo, 2), round(total[1] - hi + roll, 2)]))


def cord():
    """Loop length for a cord of stiffness EA (N per unit strain), four strands."""
    return {f"{ea:g} N": dict(post_to_post_mm=4 * ea / LOOP["rate"], strain_at_4p5_N=4.5 / (4 * ea)) for ea in (3.2, 4.0, 5.0, 6.5, 8.0)}


def rounded(v):
    if isinstance(v, bool) or v is None or isinstance(v, (str, int)):
        return v
    if isinstance(v, float):
        return round(v, 2)
    if isinstance(v, dict):
        return {str(k): rounded(w) for k, w in v.items()}
    return [rounded(w) for w in v]


def report():
    lanes, target = {n: lane(n, LOOP) for n in FINGERS}, {}
    for n in FINGERS:
        w = lanes[n]["hand_flat"]
        target[n] = (w["floor_N"] * w["cap_N"]) ** 0.5
    return rounded(dict(
        status="Calculated on assumed friction, cord and glove. Nothing printed, pulled or measured. No rating, unpowered only.",
        assumed=ASSUMED, rules=dict(release_over_work=OVER, highest_over_lowest=SCATTER, line_cap_N=CAP),
        return_cord={n: dict(least_N=rest_pull(n)[0], set_new_N=rest_pull(n)[1:], set_new_g=[round(v / 9.80665e-3) for v in rest_pull(n)[1:]],
                             at_spread_stop_N=full_pull(n, rest_pull(n)[2]), now_N=[2.5, 3.0]) for n in FINGERS},
        loop=LOOP | dict(accept=RATE_OK, lengths=cord()), lanes=lanes, break_target_N=target,
        weakest_part_must_hold_N={n: cap_desk(n) / UNDER_WEAK for n in FINGERS},
        web_mm={n: {f"{int(s)} MPa": web_for(target[n], s) for s in LEAD_MPA} for n in FINGERS},
        letting_out={n: lets_go(n) for n in FINGERS}, stuck={n: stuck(n, LOOP, target[n]) for n in FINGERS},
        sensitivity_room=sensitivity(), weaker_return_30deg={n: tilted(n) for n in FINGERS},
        other_couplers={"as designed now, new return cord": {n: lane(n, NOW) for n in FINGERS}, "existing cartridge, 0.6 mm wire spring": {n: lane(n, LIGHT) for n in FINGERS}},
        costs=costs()))


def main():
    rep = report()
    (HERE / "report.json").write_text(json.dumps(rep, indent=1) + "\n")
    for n in FINGERS:
        for k, v in rep["lanes"][n].items():
            print(f"{n:7}{k:22} hold {v['holds_stop_desk_N']:.2f} top {v['work_N']:.2f} window {v['floor_N']:.2f}-{v['cap_N']:.2f} room {v['room']:.2f} sweep {v['sweep_deg']:.0f} glove {v['glove_allowed_Nmm']}")
    for k in ("return_cord", "break_target_N", "web_mm", "letting_out", "stuck", "sensitivity_room", "weaker_return_30deg", "loop", "costs"):
        print(k, json.dumps(rep[k]))


if __name__ == "__main__":
    main()
