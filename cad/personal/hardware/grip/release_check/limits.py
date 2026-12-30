"""How hard may each drive be pulled by hand, and can a break link protect the lines? Arithmetic on the existing reports.

    python limits.py        writes report.json and windows.png, a few seconds

Every pull here is a calculation. Nothing is measured, rated or allowed to be powered. N, mm, degrees.
Friction and groove errors come from ../equalizer, sheath drag from ../bench_fit, loads from ../study.
"""

import csv
import json
import sys
from functools import cache
from itertools import product
from math import floor
from pathlib import Path

HERE = Path(__file__).resolve().parent
GRIP, HW = HERE.parent, HERE.parents[1]
sys.path += [str(p) for p in (GRIP / "equalizer", GRIP / "fixture", HW / "release") if str(p) not in sys.path]
import balance as eq
import calibrate
import card  # noqa: F401  used by sheets.py
import loads as fixture

CAP = fixture.CAP                       # hand test stops: main 8, assist 5, thumb 8
TIP = 5.0                               # fingertip, ../../START.md
CEILING, OVER = calibrate.CEILING, calibrate.OVER_WORK  # 12 N, never qualified by a test here. 1.25 x working pull
SCATTER = (1 + calibrate.SPREAD / 2) / (1 - calibrate.SPREAD / 2)  # highest over lowest release at the 20 % spread allowed
DR, MUS = 0.15, (0.1, 0.2, 0.35)        # groove radius error and axle friction, as in ../equalizer/check.py
STRAND = 0.6                            # rubber strand on the tray, top of the 0.4 to 0.6 in ../equalizer step 5
THIN_TONGUE = 1.0                       # narrowest printed tongue, ../equalizer
LOOP_LB = 2.0                           # line on the parts list, row D3
FINGERS = eq.FINGERS
SPREADS = tuple(f + "_side" for f in FINGERS)
THUMB = ("thumb_side", "thumb_flex")


@cache
def data(path):
    return json.loads((GRIP / path).read_text())


@cache
def tubes():
    with (GRIP / "bench_fit/lines.csv").open(newline="") as f:
        return {r["tube"]: r for r in csv.DictReader(f)}


def carries(line, case="adverse"):
    """Desk pull over hand pull when the finger is forced open. Friction in the tube then adds to the hand side."""
    return float(tubes()[line][f"hand_share_{case}"])


@cache
def corners():
    """(tray pull per N of drum, assist share, main share), highest and lowest, for every friction and groove corner."""
    hi, lo = [], []
    for mu in MUS:
        for a, b, c, d in product((-DR, DR), repeat=4):
            rm, ra, ri, rg = eq.R_MAIN + a, eq.R_ASSIST + b, eq.R_IN + c, eq.R_GROUND + d
            j = mu * eq.AXLE_R / (rm + ra)
            hi.append(((ri + rg) / (rg - mu * eq.AXLE_R), rm / (rm + ra) + j, ra / (rm + ra) + j))
            lo.append(((ri + rg) / (rg + mu * eq.AXLE_R), rm / (rm + ra) - j, ra / (rm + ra) - j))
    return hi, lo


EXTRA = eq.DRAG + STRAND                # N on the tray that the drum scale does not show
WHICH = {"assist": 1, "main": 2}


def branch(drum, line, high=True):
    """Most, or least, pull a drum pull can put in one tendon while both pulleys turn."""
    hi, lo = corners()
    if high:
        return max((k[0] * drum + EXTRA) * k[WHICH[line]] for k in hi)
    return max(0.0, min((k[0] * drum - eq.DRAG) * k[WHICH[line]] for k in lo))


def drum_for(pull, line):
    """Largest drum pull that keeps one tendon at or below `pull` in every corner."""
    return min((pull / k[WHICH[line]] - EXTRA) / k[0] for k in corners()[0])


def drum_if_jammed(pull):
    """The same with the output pulley stuck: one tendon then takes the whole tray."""
    return min((pull - EXTRA) / k[0] for k in corners()[0])


def down(x):
    return floor(max(x, 0) * 10 + 1e-9) / 10


def predicted():
    """The study's default input: 8.75 N on each long drum, 5.75 N on the thumb bend."""
    run = next(r for r in data("study/trials.json") if r["label"] == "nominal")
    rig, given = run["rig"], run["result"]["input_n"]
    tray = given[0] * rig["pulley_gain"] * rig["pulley_eff"]
    return {"long": given[0], "thumb": given[4], "assist": tray * rig["assist_share"], "main": tray * (1 - rig["assist_share"])}


def short(line, case="nominal"):
    return next(r for r in data("short_lanes/travel.json")["rows"] if r["line"] == line and r["case"] == case)


def tip_per_line():
    """Thumb pad force per N of bend line while the bottle still stands on the table. Worst simulated run."""
    good = [r["result"] for r in data("study/trials.json") if r["result"]["seating_drive_n"][4] > 1]
    return max(r["seating_contact_n"][15] / r["seating_drive_n"][4] for r in good)


def needs():
    """Drum pull for an empty hand, nominal friction, from ../returns."""
    gain = next(r for r in data("study/trials.json") if r["label"] == "nominal")["rig"]
    k = gain["pulley_gain"] * gain["pulley_eff"]
    f = data("returns/report.json")["fingers"]
    return {n: {p: f[n]["nominal"][p]["carriage_N"] / k for p in ("rest", "fist")} for n in FINGERS}


def provisional():
    """Hand pull limits for each drive, rounded down to 0.1 N.

    stop:   pulleys checked free. A person watches the scale and stops there. No link enforces it.
    first:  still under every cap if the output pulley sticks. Use it for the first pull.
    linked: a tested link could hold the working pull with 1.25 in hand and still part under the cap.
    """
    out = {}
    for n in FINGERS:
        a, m = CAP["assist"] * carries(n + "_assist"), CAP["main"] * carries(n + "_flex")
        out[n + "_flex"] = {
            "stop": down(min(CAP["main"], drum_for(a, "assist"), drum_for(m, "main"))),
            "first": down(min(drum_if_jammed(a), drum_if_jammed(m))),
            "linked": down(min(drum_for(a / OVER / SCATTER, "assist"), drum_for(m / OVER / SCATTER, "main"))),
        }
    for n in THUMB:
        cap = CAP["thumb"] * carries(n)
        tip = TIP / tip_per_line() if n == "thumb_flex" else 99.0
        linked = down(min(cap / OVER / SCATTER, tip))
        out[n] = {"stop": linked, "first": linked, "linked": linked}
    return out | {n: {"stop": 0.0, "first": 0.0, "linked": 0.0} for n in SPREADS}


def window(work, cap):
    """Room between 1.25 x the working pull and the cap. 1.22 is needed for a link with 20 % spread."""
    room = cap / (OVER * work)
    return {"link_floor_N": OVER * work, "cap_at_desk_N": cap, "room": room,
            "verdict": "impossible, works above the cap" if work > cap else "impossible, floor above the cap" if room < 1
            else "too narrow for 20 % spread" if room < SCATTER else "possible"}


def outputs():
    """All fourteen lines at the study's default input."""
    p, rows = predicted(), {}
    for line, t in tubes().items():
        drive = t["command"]
        base = {"drive": drive, "lane": int(t["lane"])}
        if line in SPREADS:
            pull = short(line)["pull_N"]
            rows[line] = base | {"in_grip_N": 0.0, "if_ever_pulled_N": pull} | window(pull, CAP["main"] * carries(line))
        elif line in THUMB:
            pull = p["thumb"] if line == "thumb_flex" else short(line)["pull_N"]
            worst, cap = max(pull, short(line, "adverse")["pull_N"]), CAP["thumb"] * carries(line)
            rows[line] = base | {"working_N": pull, "worst_N": worst} | window(pull, cap) | {"room_worst": window(worst, cap)["room"]}
        else:
            kind = "assist" if line.endswith("assist") else "main"
            worst, cap = branch(p["long"], kind), CAP[kind] * carries(line)
            rows[line] = base | {"working_N": p[kind], "worst_N": worst} | window(p[kind], cap) | {"room_worst": window(worst, cap)["room"]}
    return rows


def without_caps():
    """The same links judged only by the 12 N ceiling. That ceiling needs a weakest part above 24 N, which nobody has tested."""
    p = predicted()
    out = {}
    for kind in ("assist", "main"):
        for name, work in (("as_drawn", p[kind]), ("worst_unit", branch(p["long"], kind))):
            out[f"{kind}_{name}"] = {"working_N": work, "floor_N": OVER * work, "room": CEILING / OVER / work, "ok": CEILING / OVER / work >= SCATTER}
    out["highest_drum_for_every_unit_N"] = down(min(drum_for(CEILING / OVER / SCATTER, k) for k in WHICH))
    return out


def link_reach():
    """What each kind of link can be set to, against what the caps would need."""
    p = provisional()
    need = {}
    for n in FINGERS:
        top = CAP["assist"] * carries(n + "_assist")
        need[n + "_assist"] = [OVER * branch(p[n + "_flex"]["linked"], "assist"), top]
    for n in THUMB:
        need[n] = [OVER * p[n]["linked"], CAP["thumb"] * carries(n)]
    weakest = eq.pin_break(THIN_TONGUE, min(eq.LEAD_MPA.values()))
    flats = [r for r in json.loads((HW / "release/force.json").read_text())["settings"]]
    mid = {n: [r["flats"] for r in flats if need[n][0] <= r["nominal_n"] <= need[n][1]] for n in THUMB}
    return {"window_needed_N": need, "weakest_lead_link_N": weakest, "lead_fits_assist_cap": weakest <= max(v[1] for k, v in need.items() if "assist" in k),
            "loop_two_strands_at_label_N": 2 * LOOP_LB * 4.448, "magnet_flats_whose_estimate_fits": mid,
            "magnet_real_over_estimate": [flats[0]["low_n"] / flats[0]["nominal_n"], flats[0]["high_n"] / flats[0]["nominal_n"]],
            "magnet_room_in_equalizer": False}


def failures():
    """Where the load goes when one thing fails, per path."""
    p, servo = predicted(), json.loads((GRIP / "power/design.json").read_text())["servo"]
    k = max(c[0] for c in corners()[0])
    stall = {n: s["stall_kgcm"]["4.8"] * 98.0665 / s["drum_mm"] for n, s in servo.items()}
    trip = OVER * p["long"]
    return {
        "output_pulley_stuck_at_default_N": k * p["long"] + EXTRA,
        "drum_link_at_its_floor_N": trip,
        "tendon_when_that_drum_link_parts_pulleys_free_N": branch(trip, "assist"),
        "tendon_when_that_drum_link_parts_pulley_stuck_N": k * trip + EXTRA,
        "drum_link_that_would_hold_5N_with_pulley_stuck_N": drum_if_jammed(CAP["assist"]),
        "one_tendon_link_parted": "The other goes slack until the loose half meets its lane end. Then it can load again, up to its own link",
        "stall_large_drum_N": stall["MG996R"], "stall_small_drum_N": stall["MG90S"], "tendon_at_large_stall_pulley_stuck_N": k * stall["MG996R"] + EXTRA,
        "drum_N_per_mm": next(r for r in data("study/trials.json") if r["label"] == "nominal")["case"]["line_n_mm"],
    }


def motion(p):
    """Drum travel left at the fist at the provisional stop, and thumb travel at the default pull and at the stop."""
    out = {}
    for n in FINGERS:
        t, need = p[n + "_flex"]["stop"], needs()[n]
        a, m = branch(t, "assist"), branch(t, "main")
        spare = {c: eq.channel(n, "fist", c, a, m)["spare_mm"] for c in ("nominal", "adverse")}
        out[n] = {"assist_arm_mm": eq.ARM[n], "knuckle_torque_at_5N_Nmm": eq.ARM[n] * CAP["assist"], "tube_drag_worst_pct": 100 * (1 - carries(n + "_assist")),
                  "drum_rest_N": need["rest"], "drum_fist_N": need["fist"], "fist_fits": need["fist"] <= t, "fist_fits_first": need["fist"] <= p[n + "_flex"]["first"],
                  "drum_spare_mm": spare}
    for n, pulls in (("thumb_flex", (predicted()["thumb"], p["thumb_flex"]["stop"])), ("thumb_side", (short("thumb_side")["pull_N"], p["thumb_side"]["stop"]))):
        rows = {}
        for case in ("nominal", "adverse"):
            r = short(n, case)
            for f in pulls:
                more = r["stretch_mm"] * (f / r["pull_N"] - 1)
                rows[f"{case} {f:.2f} N"] = {s: r[f"spare_{s}_mm"] - more for s in (150, 120)}
        out[n] = {"needs_N": short(n)["pull_N"], "travel_left_mm": rows}
    return out


def grip():
    """What the study says a bottle needs."""
    t = {r["label"]: r["result"] for r in data("study/trials.json")}
    row = next(r for r in data("study/balance.json") if r["design"] == "assisted" and r["fit"] == 0)["load_factors"]
    keep = {"nominal": "8.75", "less_pretension": "8.00", "coupon_limit": "5.56"}
    return {"slide_mm_by_drum_N": {v: t[k]["max_travel_mm"] for k, v in keep.items()}, "passes_2mm_screen": {v: t[k]["screen"] for k, v in keep.items()},
            "static_least_drum_N": {f"{f}x weight": max(row[f]["friction_sweep"]["0.8"]["input_n"][:4]) for f in ("1", "2")},
            "most_drive_pull_in_any_run_N": {"long": max(max(r["peak_drive_n"][:4]) for r in t.values()), "thumb": max(r["peak_drive_n"][4] for r in t.values())},
            "thumb_pad_N": {"nominal": t["nominal"]["max_tip_n"], "sudden_release": t["abrupt_release"]["max_tip_n"], "double_weight": t["double_mass"]["max_tip_n"]}}


def spread():
    """Why no spread line is pulled in this check."""
    s = data("short_lanes/parts.json")
    f, sp = s["force"], s["spring"]
    top = f["accept"][1] + 1.5 * sp["rate"] * (1 + sp["rate_tol"])
    return {"springs": 4, "springs_per_lane": 1, "preload_N": f["preload"], "normal_pull_N": f["at_1p5"], "normal_pull_highest_accepted_N": top,
            "hard_stop_N": [f["at_take_up_limit"], f["at_take_up_limit_stiffest"]], "link_floor_N": OVER * f["at_1p5"], "hand_cap_N": CAP["main"]}


def controller():
    """The shipped motor table. Pulse limits only, so it could not hold a pull limit even when filled in."""
    text = (GRIP / "control/firmware/main/calibration.h").read_text().split("LIMITS[N] = {")[1].split("};")[0]
    return {"motors": text.count("*/"), "motors_with_limits": text.count("*/") - text.count("UNSET"), "limits_force": False}


def budget():
    rows = {r["id"]: r for r in csv.DictReader((GRIP / "economy/bom.csv").open(newline=""))}
    scale = next(r for r in csv.DictReader((GRIP / "savings/deltas.csv").open(newline="")) if r["set"] == "scale")
    cost = lambda r: [float(r["low_usd"]), float(r["high_usd"])]
    core = data("savings/totals.json")["cases"]["recommended"]["core"]
    return {"core_unchanged_usd": core, "lead_D2_usd": cost(rows["D2"]), "loop_line_D3_usd": cost(rows["D3"]), "scale_T1_usd": [cost(scale)[0], cost(rows["T1"])[1]],
            "core_if_D3_waits_usd": [round(a - b, 2) for a, b in zip(core, cost(rows["D3"]))], "two_magnet_modules": "not priced"}


def rounded(v):
    if isinstance(v, bool) or v is None:
        return v
    if isinstance(v, float):
        return round(v, 2)
    if isinstance(v, dict):
        return {str(k): rounded(w) for k, w in v.items()}
    return [rounded(w) for w in v] if isinstance(v, (list, tuple)) else v


def report():
    p = provisional()
    return rounded({
        "status": "Calculated. Nothing printed, pulled or powered. No rating, and no permission to power anything.",
        "caps_N": CAP | {"fingertip": TIP, "link_ceiling": CEILING, "link_ceiling_qualified": False},
        "margins": {"release_over_work": OVER, "highest_over_lowest_release": SCATTER, "tray_extra_N": EXTRA},
        "split": {"assist_per_drum_N": [branch(1000, "assist", False) / 1000, branch(1000, "assist") / 1000],
                  "main_per_drum_N": [branch(1000, "main", False) / 1000, branch(1000, "main") / 1000],
                  "stuck_pulley_per_drum_N": max(c[0] for c in corners()[0])},
        "default_input_N": predicted(), "outputs_at_default": outputs(), "judged_by_12N_only": without_caps(), "provisional_drum_N": p,
        "one_number_long_N": {k: min(p[n + "_flex"][k] for n in FINGERS) for k in ("stop", "first", "linked")},
        "thumb_pad_per_line": tip_per_line(), "link_reach": link_reach(), "failures": failures(), "motion": motion(p), "bottle": grip(), "spread_lanes": spread(), "controller": controller(), "budget": budget()})


def chart(r, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np
    ink, soft, faint, blue, orange = "#191919", "#666666", "#e4e4e4", "#257de0", "#f47230"
    plt.rcParams.update({"font.family": "Helvetica", "font.size": 11, "text.color": ink, "axes.labelcolor": soft, "xtick.color": soft, "ytick.color": soft})
    fig, ax = plt.subplots(figsize=(9, 5.2), dpi=150)
    x = np.linspace(0, 10, 60)
    hi = np.array([branch(t, "assist") for t in x])
    ax.fill_between(x, [branch(t, "assist", False) for t in x], hi, color=blue, alpha=0.18, lw=0, label="Assist pull, all tolerances")
    ax.plot(x, OVER * hi, color=orange, lw=2, label="A link must hold at least this (1.25 x the highest pull)")
    for y, t in ((CAP["assist"], "5 N  assist hand test cap"), (CEILING, "12 N  link ceiling, not qualified")):
        ax.axhline(y, color=soft, lw=1.2, dashes=(4, 2.7), zorder=1)
        ax.text(0.12, y + 0.15, t, va="bottom", color=soft, fontsize=10)
    one, big = r["one_number_long_N"]["stop"], r["default_input_N"]["long"]
    for t, name in ((one, f"{one} N\nprovisional\nhand pull"), (big, f"{big} N\nbottle study")):
        ax.plot([t, t], [0, branch(t, "assist")], color=ink, lw=1.2)
        ax.plot(t, branch(t, "assist"), "o", ms=8, color=blue, mec="white", mew=2, zorder=4)
        ax.text(t + 0.12, 0.25, name, va="bottom", fontsize=10)
    ax.set(xlim=(0, 10), ylim=(0, 14), xlabel="pull on the drum line, N", ylabel="pull on the assist line at the desk, N")
    ax.set_title("At the bottle load, a link cannot hold and still protect the 5 N assist line", loc="left", fontsize=13, fontweight="bold", color=ink)
    ax.legend(frameon=False, loc="upper left", bbox_to_anchor=(0, 0.84), fontsize=10)
    ax.grid(axis="y", color=faint, lw=1)
    ax.set_axisbelow(True)
    ax.tick_params(length=0)
    ax.spines[["top", "right", "left"]].set_visible(False)
    ax.spines["bottom"].set_color(faint)
    fig.text(0.01, 0.01, "Calculated, not measured.", color=soft, fontsize=10)
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    fig.savefig(path)


if __name__ == "__main__":
    out = report()
    (HERE / "report.json").write_text(json.dumps(out, indent=1) + "\n")
    chart(out, HERE / "windows.png")
    print(json.dumps(out, indent=1))
