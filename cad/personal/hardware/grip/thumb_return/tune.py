"""How tight should the thumb's swing elastic be? Statics on geometry.json. Two seconds.

    python tune.py        writes report.json and window.png

mm, N, N mm, degrees. Positive swing and torque move the thumb OUT. Friction, fading and drag in CASES are guesses, nothing is measured.
"cord" = N in ONE of the two strands, as set at the clamp with the thumb at rest.
"rise" = force at full swing over force at rest, for the same strand.
"""

import csv
import json
from math import exp, radians
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
GRIP, HW = HERE.parent, HERE.parents[1]
G = 9.80665
CASES = {  # mu: line in tube and guides, as ../../layout/budget.py. pin: dowel. rim: cord on the tongue. drag: N left on a released line
    "likely": dict(mu=0.12, pin=0.2, rim=0.3, fade=0.15, drag=0.15),
    "bad": dict(mu=0.21, pin=0.3, rim=0.6, fade=0.30, drag=0.30),
}
PIN_R, CORD_D = 1.5, 1.0
BEND = json.loads((HW / "dynamics/trimmed.json").read_text())["rest_N"][4]  # N on the bend line that keeps the natural thumb curl
CORD, RISE = 1.2, 1.35       # chosen setting, and the most rise the hang test may show
LIMIT = 4.0                  # N at the desk, ../release_check. The pull has to stay BELOW it
SPARE = 1.0                  # N mm left to bring the thumb home
OLD = dict(rest=30.0, rate=0.3)  # side spring assumed in ../../dynamics/model.py and used by ../study/vertical.py
GUIDE = 2.0                  # N per strand in ../../thumb/README.md and the printed build guide
STUDY_G = 650.0              # weight in ../study/vertical.py
TAUT_BENCH, TAUT_UP = "bench, palm down", "upright station"
E_FILM = {"soft": 1.9, "middle": 3.8, "stiff": 10.6}  # MPa, ../glove/film.py
FILM, SIZES, CROTCH = 0.12, {"S": 170.0, "M": 190.0, "L": 210.0}, (34.0, 46.0, 58.0)

GEO = json.loads((HERE / "geometry.json").read_text())
SWING = np.array(GEO["swing_deg"])
ARM = np.array(GEO["line_arm_mm"])
BEND_ARM = np.array(GEO["bend_line_arm_mm"])  # the thumb's bend line crosses the hinge too: it pulls home near rest and OUT near full swing
TURN = np.radians(GEO["line_turn_deg"])
DOWN = {k: np.array(v) for k, v in GEO["gravity"]["outward_Nmm"].items()}
SPAN = GEO["cord"]["bar_to_clamp_mm"]
CORD_ARM = GEO["cord"]["fit"][f"{CORD_D} mm"]["arm_mm"]
WRAP = np.radians(SWING + GEO["cord"]["rest_gap_deg"])
LONGER = 1 + CORD_ARM * WRAP[-1] / SPAN   # strand length at full swing over length at rest


def rows(path):
    with (GRIP / path).open(newline="") as f:
        return list(csv.DictReader(f))


TUBE = radians(float(next(r for r in rows("bench_fit/lines.csv") if r["tube"] == "thumb_side")["wrap_deg"]))
ROUTE = next(r for r in rows("upright/routes.csv") if r["line"] == "thumb_side")


def strand(cord, rise, case, back=False):
    """N in one strand where it crosses the hinge. The tongue holds some stretch back, so it is higher going out than coming home."""
    beyond = (SPAN - 7.8) / SPAN
    sign = 1 if back else -1
    stuck = 1 / ((1 - beyond) + beyond * np.exp(sign * case["rim"] * WRAP))
    return cord * (1 + (rise - 1) * WRAP / WRAP[-1]) * stuck * ((1 - case["fade"]) if back else 1.0)


def old_strand(back=False):
    """The assumed side spring, written as the same two strands. Without friction, as it is used there."""
    return (OLD["rest"] + OLD["rate"] * SWING) / (2 * CORD_ARM)


def pull_at_hinge(two, case, down, extra=0.0):
    """Line pull at the hinge that just moves the thumb out. The dowel carries both pulls, and its friction resists."""
    f = case["pin"] * PIN_R
    return np.maximum(two * (CORD_ARM + f) - down + extra, 0) / (ARM - f)


def desk_pull(two, case, down, extra=0.0):
    return pull_at_hinge(two, case, down, extra) * np.exp(case["mu"] * (TURN + TUBE))


def homeward(two, case, down, bend=0.0):
    """N mm left to bring the thumb home on a released side line. Has to stay positive all the way to the rest stop."""
    f = case["pin"] * PIN_R
    return two * (CORD_ARM - f) - down - case["drag"] * (ARM + f) - bend * BEND_ARM


def torque_available(case, desk=LIMIT):
    """N mm at the hinge from a desk pull, at each swing."""
    return desk * np.exp(-case["mu"] * (TURN + TUBE)) * ARM


def check(cord, rise, case, down):
    out = desk_pull(2 * strand(cord, rise, case), case, down)
    two = 2 * strand(cord, rise, case, back=True)
    home, held = homeward(two, case, down), homeward(two, case, down, BEND)
    return {"desk_N": out[-1], "most_on_the_way_N": out.max(), "homeward_Nmm": min(home.min(), held.min()), "homeward_all_lines_slack_Nmm": home.min(),
            "homeward_bend_line_tight_Nmm": held.min()}


def window(rise, case, down, limit=LIMIT):
    """Lowest cord force that always comes home and highest that stays below the desk limit."""
    s = np.arange(0.1, 4.0, 0.005)
    c = [check(x, rise, case, down) for x in s]
    low = next((x for x, v in zip(s, c) if v["homeward_Nmm"] >= SPARE), None)
    high = max([x for x, v in zip(s, c) if v["most_on_the_way_N"] < limit], default=None)
    return {"lowest_N": low, "highest_N": high, "works": low is not None and high is not None and low <= high}


def one_at_a_time():
    """Bench, chosen setting, one bad value at a time. Which guess can sink it?"""
    out = {}
    for k in CASES["bad"]:
        out[k] = check(CORD, RISE, CASES["likely"] | {k: CASES["bad"][k]}, DOWN[TAUT_BENCH])
    out["all of them"] = check(CORD, RISE, CASES["bad"], DOWN[TAUT_BENCH])
    return out


def rubber(e_mpa, cord=CORD, d=CORD_D):
    """Stretch at rest and rise of a round cord of ideal rubber, E in MPa."""
    area, x = np.pi * d * d / 4, np.linspace(1.0, 6.0, 50001)
    force = e_mpa / 3 * area * (x - x**-2)
    at = float(np.interp(cord, force, x))
    return {"E_MPa": e_mpa, "stretch_at_rest": at - 1, "rise": float(np.interp(at * LONGER, x, force) / cord)}


def gent(shore):
    """E in MPa from Shore A. Textbook estimate, good to about 30 %."""
    return 0.0981 * (56 + 7.66 * shore) / (0.137505 * (254 - 2.54 * shore))


def tpu(points, cord=CORD, d=CORD_D):
    """The same for TPU from the published stresses at 20 and 100 % in ../../return_tuning/calibrate.py."""
    e = np.linspace(0, 1, 1001)
    force = np.interp(e, (0, 0.2, 1), (0, *points)) * np.pi * d * d / 4
    at = float(np.interp(cord, force, e))
    return {"stretch_at_rest": at, "rise": float(np.interp((1 + at) * LONGER - 1, e, force) / cord)}


def materials():
    out = {f"silicone or soft rubber {s}A": rubber(gent(s)) for s in (40, 50, 60, 70)}
    out |= {f"TPU {k}": tpu(v) for k, v in {"85A": (2.5, 6), "90A": (5, 9), "95A": (6, 10)}.items()}
    for v in out.values():
        v["ok"] = v["rise"] <= RISE
        v["bench_desk_N"] = {c: check(CORD, v["rise"], CASES[c], DOWN[TAUT_BENCH])["desk_N"] for c in CASES}
    return out


def glove():
    """Torque of a film stretched like a tape around palm and thumb base. Upper-side estimate: real film also slides and sags."""
    high, girth = np.array(GEO["girth"]["height_mm"]), np.array(GEO["girth"]["by_swing_mm"])
    out = {}
    for size, relaxed in SIZES.items():
        for top in CROTCH:
            x = np.maximum(girth[:, high <= top] / relaxed, 1.0)
            energy = 0.5 * (x**2 + x**-2 - 2).sum(1) * (high[1] - high[0]) * relaxed * FILM
            back = np.gradient(energy, np.radians(SWING))[-1]
            out.setdefault(size, {})[f"film joined up to {top:g} mm"] = {k: e / 3 * back for k, e in E_FILM.items()}
    room = {}
    for c, case in CASES.items():
        d, f = DOWN[TAUT_BENCH], case["pin"] * PIN_R
        bare = 2 * strand(CORD, RISE, case) * (CORD_ARM + f) - d
        have = torque_available(case) * (ARM - f) / ARM
        room[c] = {"with_this_cord_Nmm": (have - bare)[-1], "with_no_cord_Nmm": (have + d)[-1]}
    return {"room_below_limit_at_full_swing": room, "estimated_glove_torque_Nmm": out}


def upright():
    """Weight on the thumb's side line at the upright station."""
    share = {"likely": float(ROUTE["share_nominal"]), "bad": float(ROUTE["share_adverse"])}
    out = {"never_more_than_g": float(ROUTE["most_grams"]), "study_g": STUDY_G, "most_N_if_forced_open": STUDY_G * G / 1000 / share["bad"]}
    for c, case in CASES.items():
        per_g = G / 1000 * share[c] * exp(-case["mu"] * TURN[-1])
        d = DOWN[TAUT_UP]
        need = lambda two, k=case: pull_at_hinge(two, k, d)[-1] / per_g  # noqa: E731
        plain = {**case, "pin": 0.0}
        out[c] = {
            "torque_of_study_weight_Nmm": STUDY_G * per_g * ARM[-1],
            "assumed_spring_at_36_Nmm": OLD["rest"] + OLD["rate"] * 36,
            "g_needed_assumed_spring_no_friction_no_weight": (OLD["rest"] + OLD["rate"] * 36) / ARM[-1] / per_g,
            "g_needed_assumed_spring": need(2 * old_strand(), plain),
            "g_needed_guide_2N": need(2 * strand(GUIDE, RISE, case)),
            "g_needed_this_setting": need(2 * strand(CORD, RISE, case)),
            "left_on_the_seat_at_study_weight_Nmm": (STUDY_G * per_g - pull_at_hinge(2 * strand(CORD, RISE, case), case, d)[-1]) * (ARM[-1] - case["pin"] * PIN_R),
            "homeward_all_lines_slack_Nmm": homeward(2 * strand(CORD, RISE, case, back=True), case, d).min(),
        }
    return out


def travel(desk):
    """Line travel left on the thumb-side drum at a smaller pull, from ../short_lanes/travel.json."""
    t = json.loads((GRIP / "short_lanes/travel.json").read_text())["rows"]
    out = {}
    for name, key in (("likely", "nominal"), ("bad", "adverse")):
        r = next(x for x in t if x["line"] == "thumb_side" and x["case"] == key)
        less = r["stretch_mm"] * (1 - desk[name] / r["pull_N"])
        out[name] = {"finger_mm": r["finger_mm"], "stretch_mm": r["stretch_mm"] - less} | {f"left_{s}_deg_servo_mm": r[f"spare_{s}_mm"] + less for s in (150, 120)}
    return out


def report():
    bench = DOWN[TAUT_BENCH]
    now = {
        "budget": {c: json.loads((GRIP / "short_lanes/travel.json").read_text())["rows"][i]["pull_N"] for c, i in (("likely", 0), ("bad", 12))},
        "assumed_spring_true_leverage_no_gravity_no_friction": {
            c: (2 * old_strand() * CORD_ARM / ARM * np.exp(k["mu"] * (TURN + TUBE)))[-1] for c, k in CASES.items()},
        "guide_2N_per_strand": {c: check(GUIDE, RISE, k, bench) for c, k in CASES.items()},
    }
    out = {
        "status": "Calculated. Nothing built, pulled or measured. No load rating and no permission to connect power.",
        "limit": {"desk_N": LIMIT, "hinge_torque_at_36_Nmm": {c: torque_available(k)[-1] for c, k in CASES.items()}},
        "assumed": CASES,
        "geometry": {"cord_arm_mm": CORD_ARM, "strand_mm": SPAN, "strand_longer_at_36": LONGER, "line_arm_mm": [ARM[0], ARM[-1]], "tube_turn_deg": np.degrees(TUBE),
                     "hinge_turn_deg": [np.degrees(TURN[0]), np.degrees(TURN[-1])], "bend_line_arm_mm": [BEND_ARM[0], BEND_ARM[-1]], "bend_line_at_rest_N": BEND, "moving_g": GEO["gravity"]["grams"], "gravity_any_way_up_Nmm": GEO["gravity"]["any_way_up_Nmm"]},
        "today": now,
        "chosen": {"cord_N_per_strand": CORD, "rise_at_most": RISE, "both_tails_g": 2 * CORD * 1000 / G,
                   "torque_rest_and_36_Nmm": [2 * CORD * CORD_ARM, 2 * CORD * RISE * CORD_ARM]},
        "each_way_up": {o: {c: check(CORD, RISE, k, d) for c, k in CASES.items()} for o, d in DOWN.items()},
        "window": {o: {c: window(RISE, k, d) for c, k in CASES.items()} for o, d in DOWN.items()},
        "one_bad_value": one_at_a_time(),
        "materials": materials(),
        "glove": glove(),
        "upright": upright(),
    }
    out["travel"] = travel({c: v["desk_N"] for c, v in out["each_way_up"][TAUT_BENCH].items()})
    return out


def rounded(v):
    if isinstance(v, dict):
        return {k: rounded(w) for k, w in v.items()}
    if isinstance(v, (list, tuple, np.ndarray)):
        return [rounded(w) for w in v]
    if isinstance(v, (bool, np.bool_)):
        return bool(v)
    return round(float(v), 3) if isinstance(v, (float, np.floating)) else v


def chart(path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    ink, soft, blue, orange = "#191919", "#666666", "#257de0", "#f47230"
    plt.rcParams.update({"font.family": "Helvetica", "font.size": 11, "text.color": ink, "axes.labelcolor": soft, "xtick.color": soft, "ytick.color": soft})
    fig, ax = plt.subplots(figsize=(9, 5), dpi=150)
    s, d = np.linspace(0.6, 2.4, 80), DOWN[TAUT_BENCH]
    for c, color in (("likely", blue), ("bad", orange)):
        k = CASES[c]
        low = window(RISE, k, d)["lowest_N"]
        y = np.array([check(x, RISE, k, d)["most_on_the_way_N"] for x in s])
        ax.plot(s, np.where(s < low, y, np.nan), color=color, lw=1.5, dashes=(2, 2))
        ax.plot(s, np.where(s >= low, y, np.nan), color=color, lw=2.5)
        ax.text(2.43, y[-1], f"{c} friction", color=color, va="center")
    ax.axhline(LIMIT, color=ink, lw=1.2)
    ax.text(0.61, LIMIT + 0.1, "4 N desk limit", va="bottom")
    for x, name in ((CORD, "this setting, 1.2 N"), (GUIDE, "build guide, 2 N")):
        ax.axvline(x, color=soft, lw=1, dashes=(4, 3))
        ax.text(x + 0.015, 0.25, name, color=soft)
    ax.set(xlim=(0.6, 2.75), ylim=(0, 9), xlabel="pull in each strand at rest, N", ylabel="desk pull to swing the thumb fully out, N")
    ax.set_title("Bare hand on the bench. Dotted: too weak to bring the thumb home", loc="left", fontsize=12.5, fontweight="bold", color=ink)
    ax.spines[["top", "right"]].set_visible(False)
    ax.tick_params(length=0)
    fig.text(0.01, 0.01, "Calculated, not measured.", color=soft, fontsize=9.5)
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    fig.savefig(path)


if __name__ == "__main__":
    data = rounded(report())
    (HERE / "report.json").write_text(json.dumps(data, indent=1) + "\n")
    chart(HERE / "window.png")
    print(json.dumps(data, indent=1))
