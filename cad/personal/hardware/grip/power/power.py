"""Power, wiring and pin checks for the ten-motor PWM hand. Never talks to a board.

python power.py           # rebuild the tables, report.json, wiring.svg and layout.svg
python power.py --check   # verify only
"""

import argparse
import csv
import io
import json
from math import log
from pathlib import Path

import layout as L

HERE = Path(__file__).resolve().parent
D = json.loads((HERE / "design.json").read_text(encoding="utf-8"))
CH, SERVO, REG, PS = D["channels"], D["servo"], D["regulator"], D["supply"]
W, STRANDS = D["wiring"], D["wiring"]["strands"]
KGCM = 98.0665  # N mm


def kind(channel):
    return (
        "MG996R" if channel.endswith("_flex") and channel != "thumb_flex" else "MG90S"
    )


def ohm(awg, metres):
    return D["wire"]["ohm_per_m"][str(awg)] * metres


# ---- current model
def stall_a(model, v):
    """Resistive motor at rest. Uses the higher published stall current."""
    return SERVO[model]["stall_a_6v"] * v / 6.0


def stall_kgcm(model, v):
    (v0, t0), (v1, t1) = sorted(
        (float(a), b) for a, b in SERVO[model]["stall_kgcm"].items()
    )
    return t0 + (t1 - t0) * (v - v0) / (v1 - v0)


def torque_kgcm(channel, force=None, radius=None):
    s = SERVO[kind(channel)]
    return (
        (force or D["line_N"][channel])
        * ((radius or s["drum_mm"]) + D["radius_allowance_mm"])
        / KGCM
    )


def hold_a(channel, v, factor=None, force=None, radius=None):
    """Torque share of stall current times an allowance for hunting, friction and clone spread. Not a measurement."""
    m = kind(channel)
    share = torque_kgcm(channel, force, radius) / stall_kgcm(m, v)
    return SERVO[m]["idle_a"] + min(
        1.0, (factor or D["hold_factor"]) * share
    ) * stall_a(m, v)


def bank(name):
    return [c for c, d in CH.items() if d["bank"] == name]


def bleed_ohm(ohm=None):
    """One bleeder with the 43k voltage divider beside it."""
    s, r = D["sense"], ohm or D["bleeder"]["ohm"]
    return 1 / (1 / r + 1 / (s["top_ohm"] + s["bottom_ohm"]))


def static_a():
    """Drawn by the bleeder and divider of one bank all the time, at the highest regulator voltage."""
    return REG["v"] * (1 + REG["tol_assumed"]) / bleed_ohm(D["bleeder"]["ohm"] * (1 - D["bleeder"]["tol"]))


def discharge():
    """Empty bank after the relay opens. C1 or C2 only: the regulator's own capacitors are not published."""
    b, err = D["bleeder"], W["adc_error_v"]
    r, c = bleed_ohm(b["ohm"] * (1 + b["tol"])), b["bank_cap_f"] * (1 + b["cap_tol"])
    allowed = b["firmware_off_limit_s"] - b["firmware_off_confirm_s"]
    high, low = D["sense"]["trip_high_v"] + err, b["firmware_off_v"] - err  # worst true voltages for the same readings
    s = D["sense"]
    return {
        "worst_start_v": high,
        "worst_end_v": low,
        "nominal_s": bleed_ohm() * b["bank_cap_f"] * log(REG["v"] / b["firmware_off_v"]),
        "worst_s": r * c * log(high / low),
        "allowed_s": allowed,
        "divider_alone_nominal_s": (s["top_ohm"] + s["bottom_ohm"]) * b["bank_cap_f"] * log(REG["v"] / b["firmware_off_v"]),
        "room_for_regulator_uf": 1e6 * (allowed / (r * log(high / low)) - c),
    }


def bleeder_heat():
    r = D["bleeder"]["ohm"] * (1 - D["bleeder"]["tol"])
    return {
        "bank_static_ma": 1e3 * static_a(),
        "normal_w": (REG["v"] * (1 + REG["tol_assumed"])) ** 2 / r,
        "regulator_shorted_to_12v_w": (PS["v"] * (1 + PS["tol"])) ** 2 / r,
        "rated_w": D["bleeder"]["rated_w"],
    }


def strand_ohm(use, metres):
    """Several 22 AWG strands side by side."""
    return ohm(W["awg"], metres) / STRANDS[use]


def feed_ohm():
    """Jack, both 12 V feed wires, input fuse and relay contact."""
    r, w, f = D["relay"], D["wire"], D["fuse"]
    j = D["panel"]["J0"]
    n = 2 * strand_ohm("feed", L.control_run((j["x"], D["panel"]["y"][0] + 20), j["z"], "F0") / 1000)
    return n + 2 * w["contact_ohm"] + f["input_ohm_assumed"] * f["hot_factor"] + f["holder_ohm"] + r["contact_ohm_max"]


def brick(amps, tol=None):
    """Rail amps to brick load, with the 12 V wiring loss. Low brick voltage gives the higher current."""
    v = PS["v"] * (1 - (PS["tol"] if tol is None else tol))
    watts = amps * REG["v"] * (1 + REG["tol_assumed"]) / REG["efficiency_assumed"]
    i = watts / v
    for _ in range(50):
        i = watts / (v - i * feed_ohm())
    i += PS["v"] / D["relay"]["coil_ohm"]
    return {"rail_a": amps, "input_w": i * v, "input_a": i}


# ---- resistance from the regulator to one servo
def tail_mm(channel):
    return L.tail(channel, SERVO[kind(channel)]["lead_plan_mm"])


def board_mm(channel):
    """Fuse to header, and header to the GND bus, under the board."""
    d = CH[channel]
    x = D["board"]["header_x0"] + D["board"]["header_pitch"] * (d["lane"] - 1)
    return L.on_board(L.centre(d["fuse"]), (x, D["board"]["header_y"]))


def bus_ohm():
    return strand_ohm("bus", W["bus_mm"] / 1000)


def path_ohm(channel, protection="fuse", contact=None):
    """Bus to servo and back. The longest published lead that would still need this lane's tail."""
    m = kind(channel)
    s, f, w = SERVO[m], D["fuse"], D["wire"]
    if protection == "fuse":
        p = f["branch"][m]["ohm"] * f["hot_factor"] + f["holder_ohm"]
    else:
        p = D["ptc_alternative"][m]["r1max_ohm"]
    size, t = "large" if m == "MG996R" else "small", tail_mm(channel)
    lead = min(s["lead_m"], L.route(channel)["need"] / 1000) if t else s["lead_m"]
    wires = (
        2 * strand_ohm(size, (board_mm(channel) + t) / 1000)
        + 2 * ohm(s["lead_awg"], lead)
    )
    c = w["contact_ohm"] if contact is None else contact
    return p + wires + W["mated_contacts"] * c + W["solder_joints"] * w["joint_ohm"]


def voltage(channel, bank_others_a, protection="fuse", state="start", contact=None, rail_v=None):
    """Servo voltage with the regulator at the bottom of its assumed tolerance."""
    v0 = REG["v"] * (1 - REG["tol_assumed"]) if rail_v is None else rail_v
    lead = 2 * ohm(REG["lead_awg"], REG["lead_m"]) + 2 * bus_ohm()
    m = kind(channel)
    rail = v0 - lead * bank_others_a
    r = lead + path_ohm(channel, protection, contact)
    if state == "start":
        motor = 6.0 / SERVO[m]["stall_a_6v"]
        return rail * motor / (motor + r)
    return rail - r * hold_a(channel, v0)


def accept(hold):
    """Readings that must hold on the real parts. Each comes from a limit in this design, not from a measurement."""
    out, low = {}, SERVO["MG996R"]["v"][0]
    big = [c for c in CH if kind(c) == "MG996R"]
    rest = {c: static_a() + sum(hold[k] for k in bank(CH[c]["bank"]) if k != c) for c in CH}
    lead = 2 * ohm(REG["lead_awg"], REG["lead_m"]) + 2 * bus_ohm()
    v0 = REG["v"] * (1 - REG["tol_assumed"])
    out["MG996R start current, most A"] = min(min((v0 - lead * rest[c] - low) / (lead + path_ohm(c)) for c in big), min(REG["continuous_a"] - rest[c] for c in big))
    motor = 6.0 / SERVO["MG996R"]["stall_a_6v"]
    out["bank bus during a large start, least V"] = max(low * (motor + path_ohm(c)) / motor for c in big)
    out["regulator output during a large start, least V"] = max(low * (motor + lead + path_ohm(c)) / motor + lead * rest[c] for c in big)
    # Contact resistance at which the worst large lane just reaches 4.8 V
    out["one mated plug contact, most ohm"] = min(D["wire"]["contact_ohm"] + (((v0 - lead * rest[c]) * motor / low) - motor - lead - path_ohm(c)) / W["mated_contacts"] for c in big)
    f = D["fuse"]
    out["MG90S hold average within one fuse group, most A"] = f["continuous_fraction"] * f["branch"]["MG90S"]["a"] / 3
    small = static_a() + sum(hold[c] for c in bank("A") if kind(c) == "MG90S")
    out["MG996R hold with the small motors as estimated, most A"] = (f["continuous_fraction"] * REG["continuous_a"] - small) / 2
    out["servo signal high at its header, V available"] = D["esp32"]["io_v"] * D["signal"]["pulldown_ohm"] / (D["signal"]["series_ohm"] + D["signal"]["pulldown_ohm"])
    out["bank reading error of the controller, V"] = W["adc_error_v"]
    out["empty bank down to 0.74 V after the relay opens, most s"] = discharge()["allowed_s"]
    return out


# ---- run-permit relay. A small truth simulation of the drawn circuit
def relay_step(closed, plug, start, stop_pressed, permit):
    """K1 coil is fed by START or by its own output through D1, and returns through S1 and Q1."""
    fed = plug and (start or closed)
    return bool(fed and not stop_pressed and permit)


def relay_checks():
    s = relay_step
    on = s(False, 1, 1, 0, 1)
    return {
        "plugging in does nothing": not s(False, 1, 0, 0, 1),
        "START does nothing without the controller permit": not s(False, 1, 1, 0, 0),
        "START closes it": on,
        "it stays closed when START is let go": s(on, 1, 0, 0, 1),
        "STOP wins over a held START": not s(on, 1, 1, 1, 1),
        "twisting STOP back out does not restart": not s(s(on, 1, 0, 1, 1), 1, 0, 0, 1),
        "power loss needs a new START": not s(s(on, 0, 0, 0, 1), 1, 0, 0, 1),
        "controller reset or USB loss opens it": not s(on, 1, 0, 0, 0),
    }


def pin_checks():
    e, aux = D["esp32"], D["aux_pins"]
    out = [d["gpio"] for d in CH.values()] + [aux["RUN_PERMIT"]]
    ins = [v for k, v in aux.items() if k != "RUN_PERMIT"]
    bad = set(e["strapping"]) | set(e["flash"]) | set(e["usb_serial"])
    return {
        "ten channels, no pin used twice": len(CH) == 10
        and len(set(out + ins)) == len(out + ins),
        "outputs float at reset, so the pull-downs hold them low": set(out)
        <= set(e["no_pull_at_reset"]),
        "no strapping, flash or USB serial pin": not bad & set(out + ins),
        "voltage inputs are on ADC1": set(ins) <= set(e["adc1"]),
        "enough PWM channels": len(CH) <= e["ledc_channels"],
    }


def fuse_checks():
    """Worst published opening time against what each servo lead survives, A2s. Short faults only."""
    w, out = D["wire"], {}
    for m, f in D["fuse"]["branch"].items():
        let = max(
            (float(ratio) * f["a"]) ** 2 * t
            for ratio, t in D["fuse"]["opening_max_s"].items()
            if float(ratio) >= 2
        )
        awg = SERVO[m]["lead_awg"]
        out[m] = {
            "fuse_a": f["a"],
            "let_through": let,
            "lead_awg": awg,
            "lead_limit": (w["k_pvc_70_to_160c"] * w["mm2"][str(awg)]) ** 2,
        }
    return out


def calculate():
    v0 = REG["v"] * (1 - REG["tol_assumed"])
    hold = {c: hold_a(c, v0) for c in CH}
    stall = {c: stall_a(kind(c), v0) for c in CH}
    banks = {}
    for b in "AB":
        cs = bank(b)
        h = static_a() + sum(hold[c] for c in cs)
        gain = sorted(
            (stall[c] - hold[c] for c in cs if kind(c) == "MG996R"), reverse=True
        )
        banks[b] = {
            "hold_a": h,
            "one_large_start_a": h + gain[0],
            "two_large_start_a": h + sum(gain),
            "all_stalled_a": static_a() + sum(stall[c] for c in cs),
        }
    total = 2 * static_a() + sum(hold.values())
    large = max(stall[c] - hold[c] for c in CH if kind(c) == "MG996R")
    small = max(stall[c] - hold[c] for c in CH if kind(c) == "MG90S")
    cases = {
        "nominal hold, allowance removed": brick(
            2 * static_a() + sum(hold_a(c, v0, factor=1.0) for c in CH)
        ),
        "all ten holding": brick(total),
        "holding, one large start": brick(total + large),
        "holding, two large start": brick(total + 2 * large),
        "holding, two large start, brick at 12.0 V": brick(total + 2 * large, 0.0),
        "holding, two large and two small start": brick(total + 2 * large + 2 * small),
        "holding, all four large start": brick(total + 4 * large),
        "all ten stalled": brick(2 * static_a() + sum(stall.values())),
    }
    volts = {}
    for c in CH:
        others = static_a() + sum(hold[k] for k in bank(CH[c]["bank"]) if k != c)
        volts[c] = {
            "hold_v": voltage(c, others, state="hold"),
            "start_v": voltage(c, others),
            "start_v_with_ptc": voltage(c, others, "ptc"),

        }
    fuses = {}
    for f in sorted({d["fuse"] for d in CH.values()}):
        cs = [c for c in CH if CH[c]["fuse"] == f]
        fuses[f] = {
            "feeds": cs,
            "rating_a": D["fuse"]["branch"][kind(cs[0])]["a"],
            "hold_a": sum(hold[c] for c in cs),
            "stall_a": sum(stall[c] for c in cs),
        }
    leads = fuse_checks()
    s, r, e = D["sense"], D["relay"], D["esp32"]
    div = s["bottom_ohm"] / (s["top_ohm"] + s["bottom_ohm"])
    sig = D["signal"]
    heat = {}
    for m, c in (("MG996R", "index_flex"), ("MG90S", "thumb_flex")):
        res = 6.0 / SERVO[m]["stall_a_6v"]
        heat[m] = {
            "copper_w": hold[c] ** 2 * res,
            "whole_servo_rise_30s_c": hold[c] ** 2
            * res
            * 30
            / (SERVO[m]["mass_g"] * 0.5),
        }
    report = {
        "status": D["status"],
        "channels": {
            c: {
                "line_N": D["line_N"][c],
                "torque_kgcm": torque_kgcm(c),
                "torque_share_of_stall": torque_kgcm(c) / stall_kgcm(kind(c), v0),
                "hold_a": hold[c],
                "stall_a": stall[c],
                "lead_need_mm": L.route(c)["need"],
                "tail_mm": tail_mm(c),
                **volts[c],
                "release_min_N": D["release_margin"] * D["line_N"][c],
            }
            for c in CH
        },
        "banks": banks,
        "brick": cases,
        "fuses": fuses,
        "one_regulator_instead": {
            "hold_a": total,
            "one_large_start_a": total + large,
            "rated_a": REG["continuous_a"],
        },
        "lead_protection_a2s": leads,
        "sense_mv": {
            "at_5v5": 5500 * div,
            "at_12v36": 1e3 * PS["v"] * (1 + PS["tol"]) * div,
            "trip_low": 1e3 * s["trip_low_v"] * div,
            "trip_high": 1e3 * s["trip_high_v"] * div,
        },
        "relay": {
            "coil_v_sealed": PS["v"] * (1 - PS["tol"])
            - r["diode_v"]
            - r["transistor_v"],
            "must_operate_v": r["operate_frac"] * PS["v"],
            "coil_ma": 1e3 * PS["v"] / r["coil_ohm"],
            "pins": r["pins"],
        },
        "bleeder": bleeder_heat(),
        "empty_bank_discharge": discharge(),
        "signal": {
            "high_v": e["io_v"]
            * sig["pulldown_ohm"]
            / (sig["series_ohm"] + sig["pulldown_ohm"]),
            "into_dead_servo_ma": 1e3 * (e["io_v"] - 0.6) / sig["series_ohm"],
        },
        "pwm": {
            "step_us": 1e6 / D["pwm"]["hz"] / 2 ** D["pwm"]["bits"],
            "divider": e["apb_hz"] / D["pwm"]["hz"] / 2 ** D["pwm"]["bits"],
        },
        "heat_guess": heat,
        "sensitivity": {
            "thumb line at 20 N": {
                "torque_share_of_stall": torque_kgcm("thumb_side", 20.0)
                / stall_kgcm("MG90S", v0),
                "hold_a": hold_a("thumb_side", v0, force=20.0),
            },
            "allowance 3 instead of 2, all holding": brick(
                2 * static_a() + sum(hold_a(c, v0, factor=3.0) for c in CH)
            ),
        },
        "accept_on_real_parts": accept(hold),
        "wire_m": wire_m(),
        "cost_usd": cost(),
    }
    smalls = [f for f in fuses.values() if len(f["feeds"]) > 1]
    report["checks"] = {
        **{f"pins: {k}": v for k, v in pin_checks().items()},
        **{f"relay: {k}": v for k, v in relay_checks().items()},
        "bank holding stays below 75 % of 6 A": all(
            b["hold_a"] <= 0.75 * REG["continuous_a"] for b in banks.values()
        ),
        "bank covers one large motor starting while the rest hold": all(
            b["one_large_start_a"] <= REG["continuous_a"] for b in banks.values()
        ),
        "brick covers a hold with one motor starting": cases[
            "holding, one large start"
        ]["input_a"]
        <= PS["rated_a"],
        "regulator offcuts cover both return buses": 2 * (W["bus_mm"] + 60) / 1000
        <= 2 * (REG["lead_supplied_m"] - REG["lead_m"]),
        "one wire kit covers every colour with 10 % spare": all(
            n * 1.1 <= KIT_M for n in report["wire_m"].values()
        ),
        **{f"layout: {k}": v for k, v in L.checks().items()},
        "every servo keeps 4.8 V while starting": all(
            v["start_v"] >= SERVO[kind(c)]["v"][0] for c, v in volts.items()
        ),
        "no servo above 6.0 V": REG["v"] * (1 + REG["tol_assumed"]) <= 6.0,
        "branch fuses carry the hold": all(
            f["hold_a"] <= D["fuse"]["continuous_fraction"] * f["rating_a"]
            for f in fuses.values()
        ),
        "branch fuse opens before a shorted servo lead is damaged": all(
            v["let_through"] <= v["lead_limit"] for v in leads.values()
        ),
        "small-motor groups stay below a header contact's 3 A": all(
            f["stall_a"] <= 3.0 for f in smalls
        ),
        "input fuse carries the hold": cases["all ten holding"]["input_a"]
        <= D["fuse"]["continuous_fraction"] * D["fuse"]["input_a"],
        "rail sense is in the ADC range at 5.5 V and safe at 12.4 V": D["esp32"][
            "adc_mv"
        ][0]
        < report["sense_mv"]["trip_low"]
        and report["sense_mv"]["trip_high"] < D["esp32"]["adc_mv"][1]
        and report["sense_mv"]["at_12v36"] < 1e3 * e["io_v"],
        "an empty bank reads off inside the firmware's 3 s": report["empty_bank_discharge"]["worst_s"]
        <= report["empty_bank_discharge"]["allowed_s"],
        "bleeders stay within their rating, even with 12 V on a bank": report["bleeder"]["regulator_shorted_to_12v_w"]
        <= report["bleeder"]["rated_w"],
        "relay coil stays sealed": report["relay"]["coil_v_sealed"]
        >= report["relay"]["must_operate_v"],
        "PWM step is finer than the servo dead band": report["pwm"]["step_us"]
        < D["pwm"]["dead_band_us"]
        and 1 <= report["pwm"]["divider"] < 1024,
    }
    # Things the design does not meet. Kept apart so a pass cannot hide them.
    report["unmet"] = {
        "brick stays within 5 A with two large motors starting during a hold": cases[
            "holding, two large start"
        ]["input_a"]
        <= PS["rated_a"],
        "planned stock leads reach the board without tails": not any(
            tail_mm(c) for c in CH
        ),
        "one regulator would cover a start during a full hold": total + large
        <= REG["continuous_a"],
        "brick covers two large and two small motors starting during a hold": cases[
            "holding, two large and two small start"
        ]["input_a"]
        <= PS["rated_a"],
        "brick covers all four large motors starting during a hold": cases[
            "holding, all four large start"
        ]["input_w"]
        <= PS["rated_w"],
        "a bank covers all five of its motors stalled": all(
            k["all_stalled_a"] <= REG["continuous_a"] for k in banks.values()
        ),
        "a branch fuse opens on one stalled large motor": max(stall.values())
        >= 1.35 * D["fuse"]["branch"]["MG996R"]["a"],
        "resettable fuses would keep 4.8 V at a start": all(
            v["start_v_with_ptc"] >= 4.8 for v in volts.values()
        ),
        "release window is open at 9.6 N": D["release_margin"] * 9.6
        < D["release_ceiling_N"],
    }
    return report


def cost():
    """This list against stage 4 of ../economy/bom.csv, which holds the rest of the hand."""
    with (HERE / "bom.csv").open(encoding="utf-8", newline="") as f:
        mine = list(csv.DictReader(f))
    core = [r for r in L.rows("economy/bom.csv") if r["status"] == "core"]
    out = {}
    for i, k in enumerate(("low_usd", "high_usd")):
        whole = sum(float(r[k]) * int(r["packs"]) for r in core)
        old = sum(float(r[k]) * int(r["packs"]) for r in core if r["stage"] == "4 power")
        own = sum(float(r[k]) for r in mine)
        for name, v in (("this_list", own), ("economy_stage_4", old), ("economy_core", whole), ("core_hand", whole - old + own)):
            out.setdefault(name, [0, 0])[i] = round(v, 2)
    return out


# ---- tables
def table(rows):
    out = io.StringIO()
    w = csv.DictWriter(out, fieldnames=list(rows[0]), lineterminator="\n")
    w.writeheader()
    w.writerows(rows)
    return out.getvalue()


def pins_csv():
    rows = [
        {
            "gpio": d["gpio"],
            "header": d["header"],
            "signal": c,
            "direction": "out",
            "servo": kind(c),
            "lane": d["lane"],
            "bank": d["bank"],
            "fuse": d["fuse"],
            "plug": f"P{d['lane']}",
            "note": "470 ohm in series, 10k to ground on the servo side",
        }
        for c, d in sorted(CH.items(), key=lambda i: i[1]["lane"])
    ]
    a = D["aux_pins"]
    for name, way, note, head in (
        (
            "RUN_PERMIT",
            "out",
            "1k to Q1 base, 10k from base to emitter. Low opens the motor relay",
            "J3",
        ),
        ("RAIL_A", "in", "33k over 10k from bank A, before the fuses", "J2"),
        ("RAIL_B", "in", "33k over 10k from bank B, before the fuses", "J2"),
        ("NTC_1", "in", "optional 10k thermistor with 10k to 3V3", "J2"),
        ("NTC_2", "in", "optional 10k thermistor with 10k to 3V3", "J2"),
    ):
        rows.append(
            {
                "gpio": a[name],
                "header": head,
                "signal": name,
                "direction": way,
                "servo": "",
                "lane": "",
                "bank": "",
                "fuse": "",
                "plug": "",
                "note": note,
            }
        )
    return table(rows)


KIT_M = 3.05  # 10 ft of each colour


def wires():
    """(from, to, awg, strands, colour, length mm, how)."""
    p, aux = D["panel"], D["aux_pins"]
    j0 = L.control_run((p["J0"]["x"], p["y"][0] + 20), p["J0"]["z"], "F0")
    s1 = L.control_run(p["S1"]["xy"], 20, "K1")
    s2 = L.control_run(p["S2"]["xy"], 20, "K1")
    n, g, under = STRANDS, W["awg"], "under board"
    offcut = "under board, cut-off regulator output lead"
    own, short = "regulator's own lead", "regulator's own lead, cut to 120"

    def gap(a, b):
        return L.on_board(L.centre(a), L.centre(b))

    w = [
        ("PS1 plug +", "J0 centre", "", "", "", 0, "brick's own cord"),
        ("J0 centre", "F0", g, n["feed"], "red", j0, "harness"),
        ("F0", "K1 contact in", g, n["feed"], "red", gap("F0", "K1"), under),
        ("K1 contact out", "U1 in +", 18, 1, "red", 90, own),
        ("K1 contact out", "U2 in +", 18, 1, "red", 90, own),
        ("J0 sleeve", "GND12 bus", g, n["feed"], "black", j0, "harness"),
        ("GND12 bus", "U1 in -", 18, 1, "black", 90, own),
        ("GND12 bus", "U2 in -", 18, 1, "black", 90, own),
        ("F0", "S2 START", g, 1, "yellow", s2, "harness"),
        ("S2 START", "K1 coil +", g, 1, "yellow", s2, "harness"),
        ("K1 contact out", "D1 anode", g, 1, "yellow", gap("K1", "Q1"), under),
        ("D1 cathode", "K1 coil +", g, 1, "yellow", gap("K1", "Q1"), under),
        ("K1 coil -", "S1 STOP", g, 1, "green", s1, "harness"),
        ("S1 STOP", "Q1 collector", g, 1, "green", s1, "harness"),
        ("Q1 emitter", "GND12 bus", g, 1, "black", 30, under),
        ("U1 out +", "BANK A bus", 20, 1, "red", 120, short),
        ("U2 out +", "BANK B bus", 20, 1, "red", 120, short),
        ("U1 out -", "GND bus", 20, 1, "black", 120, short),
        ("U2 out -", "GND bus", 20, 1, "black", 120, short),
        ("A1 GND", "GND bus", g, 1, "black", 80, under),
        (f"A1 GPIO{aux['RUN_PERMIT']}", "Q1 base via 1k", g, 1, "blue", gap("A1", "Q1"), under),
        (f"A1 GPIO{aux['RAIL_A']}", "divider A", g, 1, "blue", gap("A1", "RD"), under),
        (f"A1 GPIO{aux['RAIL_B']}", "divider B", g, 1, "blue", gap("A1", "RD"), under),
        ("BANK A bus", "BANK A bus end", g, n["bus"], "red", W["bus_mm"], under),
        ("BANK B bus", "BANK B bus end", g, n["bus"], "brown", W["bus_mm"], under),
        ("GND bus", "GND bus end", 20, 2, "black", W["bus_mm"], offcut),
        ("GND12 bus", "GND12 bus end", 20, 2, "black", 60, offcut),
    ]
    for f in sorted({d["fuse"] for d in CH.values()}):
        b = next(d["bank"] for d in CH.values() if d["fuse"] == f)
        w.append((f"BANK {b} bus", f, g, n["bus"], BANK_COLOUR[b], 20, under))
    for c, d in sorted(CH.items(), key=lambda i: i[1]["lane"]):
        k = n["large" if kind(c) == "MG996R" else "small"]
        x = D["board"]["header_x0"] + D["board"]["header_pitch"] * (d["lane"] - 1)
        t = tail_mm(c)
        how = "tail" if t else "board header"
        w += [
            (d["fuse"], f"P{d['lane']} V+ {c}", g, k, BANK_COLOUR[d["bank"]], board_mm(c), under),
            ("GND bus", f"P{d['lane']} GND {c}", g, k, "black", 20, under),
            (f"A1 GPIO{d['gpio']} via 470", f"P{d['lane']} SIG {c}", g, 1, "blue", L.on_board(L.centre("A1"), (x, D["board"]["header_y"])), under),
        ]
        if t:
            w += [(f"P{d['lane']} {q} {c}", f"T{d['lane']} {q} {c}", g, m, col, t, how)
                  for q, col, m in (("V+", BANK_COLOUR[d["bank"]], k), ("GND", "black", k), ("SIG", "white", 1))]
    # Added last, so the earlier wire numbers never change
    q1, own = L.centre("Q1"), "part's own lead"
    w.append(("GND12 bus", "GND bus", g, n["feed"], "black", L.on_board(q1, (q1[0], D["board"]["bus_y"]["GND bus"])), "under board, joins the two returns, never switched"))
    for b, r in BLEED.items():
        w += [(f"BANK {b} bus", f"{r} bleeder 1k end 1", "", "", "", 0, own), (f"{r} bleeder 1k end 2", "GND bus", "", "", "", 0, own + ", sleeved")]
    w += [("D2 cathode (band)", "K1 coil +", "", "", "", 0, own + ", at the relay"), ("D2 anode", "K1 coil -", "", "", "", 0, own + ", at the relay")]
    if k1 := D["relay"]["pins"]:
        pair = "K1 pins {} and {}, both".format
        w += [
            ("K1 contact in", pair(*k1["contact_in"]), g, n["feed"], "red", 10, "under board, joins the two pads"),
            ("K1 contact out", pair(*k1["contact_out"]), g, n["feed"], "red", 10, "under board, joins the two pads"),
            ("K1 coil +", f"K1 pin {k1['coil_plus']}", "", "", "", 0, "solder pad"),
            ("K1 coil -", f"K1 pin {k1['coil_minus']}", "", "", "", 0, "solder pad"),
        ]
    return w


BLEED = {"A": "RB1", "B": "RB2"}


def components_csv():
    """Every small part: which end goes where. The wire list shows only the wires between them."""
    aux, rows = D["aux_pins"], []

    def add(ref, value, one, two, way, check):
        rows.append({"ref": ref, "value": value, "end_1": one, "end_2": two, "orientation": way, "check_before_power": check})

    either, before = "no polarity, either way round", "with C1, C2, the bleeders, regulators, servos and A1 out"
    for c, d in sorted(CH.items(), key=lambda i: i[1]["lane"]):
        plug = f"P{d['lane']} SIG {c}"
        add(f"RS{d['lane']}", "470", f"A1 GPIO{d['gpio']}", plug, either + ", in series", f"470 ohm from the GPIO{d['gpio']} socket to {plug}")
        add(f"RP{d['lane']}", "10k", plug, "GND bus", either + ". Goes on the servo side of the 470", f"10k from {plug} to GND")
    add("RQ1", "1k", f"A1 GPIO{aux['RUN_PERMIT']}", "Q1 base", either + ", in series", f"1k from the GPIO{aux['RUN_PERMIT']} socket to Q1 base")
    add("RQ2", "10k", "Q1 base", "GND12 bus", either + ". Goes on the base side of the 1k", "10k from Q1 base to GND12, with Q1 out")
    for b in "AB":
        pin = f"A1 GPIO{aux['RAIL_' + b]}"
        add(f"RT{b}", "33k", f"BANK {b} bus", pin, "the 33k MUST be on the bank side. Swapped, the pin gets over 4 V", f"33k from BANK {b} to the {pin[3:]} socket, {before}")
        add(f"RG{b}", "10k", pin, "GND bus", "the 10k MUST be on the GND side", f"10k from the {pin[3:]} socket to GND, {before}")
    for b, r in BLEED.items():
        add(r, "1k 1/4 W", f"BANK {b} bus", "GND bus", either + ". On the bus, ahead of the fuses", f"about 980 ohm from BANK {b} to GND once fitted, with the regulators out")
    for b, c in (("A", "C1"), ("B", "C2")):
        add(c, "1000 uF 16 V", f"BANK {b} bus", "GND bus", "POLARISED. Long lead to the bank, striped side to GND", "look at the stripe")
    add("D1", "1N4007", "K1 contact out", "K1 coil +", "POLARISED. Band at K1 coil +", "loose, before soldering: conducts only with the red probe on the plain end")
    add("D2", "1N4007", "K1 coil -", "K1 coil +", "POLARISED. Band at K1 coil +, so it blocks in normal use", "loose, before soldering. In place the coil hides it, so check the band by eye")
    add("Q1", "PN2222A", "emitter GND12 bus, base RQ1 and RQ2", "collector S1 STOP", "flat side facing you, legs down: emitter, base, collector", "confirm the legs with a meter's transistor test or the maker's sheet. P2N2222A is reversed")
    return table(rows)


BANK_COLOUR = {"A": "red", "B": "brown"}


def wire_m():
    """22 AWG to buy, metres per colour."""
    out = {}
    for _, _, g, k, colour, n, how in wires():
        if g == W["awg"]:
            out[colour] = out.get(colour, 0) + k * n / 1000
    return dict(sorted(out.items()))


def wires_csv():
    return table(
        [
            {"id": f"W{i:02d}", "start": a, "end": b, "awg": g, "strands": k, "colour": c, "length_mm": n or "", "where": how}
            for i, (a, b, g, k, c, n, how) in enumerate(wires(), 1)
        ]
    )


# ---- drawing
R12, RA, RB, GND, SIG, INK, CTL = (
    "#c2410c",
    "#b91c1c",
    "#854625",
    "#111827",
    "#1d4ed8",
    "#111827",
    "#a16207",
)


def svg():
    o = [
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1280 1000" font-family="Helvetica,Arial,sans-serif" font-size="13" fill="#111827">',
        '<rect width="1280" height="1000" fill="#fff"/>',
    ]

    def text(x, y, s, size=13, weight=400, anchor="start", fill=INK):
        s = s.replace("&", "&amp;").replace("<", "&lt;")
        o.append(
            f'<text x="{x}" y="{y}" font-size="{size}" font-weight="{weight}" text-anchor="{anchor}" fill="{fill}">{s}</text>'
        )

    def box(x, y, w, h, lines, fill="#f8fafc", stroke=INK):
        o.append(
            f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="5" fill="{fill}" stroke="{stroke}" stroke-width="1.5"/>'
        )
        top = y + h / 2 - 8.5 * (len(lines) - 1) + 4.5
        for i, s in enumerate(lines):
            text(
                x + w / 2,
                top + 17 * i,
                s,
                13 if i == 0 else 12,
                700 if i == 0 else 400,
                "middle",
            )

    def line(color, *pts, w=3):
        o.append(
            f'<polyline points="{" ".join(f"{x},{y}" for x, y in pts)}" fill="none" stroke="{color}" stroke-width="{w}" stroke-linejoin="round"/>'
        )

    def dot(x, y, color):
        o.append(f'<circle cx="{x}" cy="{y}" r="4.5" fill="{color}"/>')

    text(30, 36, "Ten-motor hand: power and signals", 20, 700)
    text(
        30,
        57,
        "Design only. Not built or powered. Wire list: wires.csv. Pins: pins.csv. Places: layout.svg.",
        13,
    )

    # 12 V path
    y = 120
    box(30, 85, 130, 70, ["PS1 brick", "12 V, 5 A", "output floats"])
    box(200, 85, 110, 70, ["J0 plug", "pull to", "disconnect"], "#fef3c7")
    box(350, 85, 90, 70, ["F0", "5 A"])
    k1 = D["relay"]["pins"]
    box(490, 85, 120, 70, ["K1 contact", *(["in: 3 and 6", "out: 4 and 5"] if k1 else ["open at rest", "16 A"])], "#fef3c7")
    for a, b in ((160, 200), (310, 350), (440, 490), (610, 700)):
        line(R12, (a, y), (b, y))
    dot(465, y, R12)
    dot(650, y, R12)
    dot(700, y, R12)
    line(R12, (740, 105), (700, 105), (700, 420), (740, 420))
    box(740, 80, 150, 60, ["U1 regulator A", "5.5 V, 6 A"])
    box(740, 390, 150, 60, ["U2 regulator B", "5.5 V, 6 A"])

    # coil circuit
    cy = 235
    line(CTL, (465, y), (465, cy), (490, cy), w=2)
    box(490, cy - 25, 90, 50, ["S2 START", "push"], "#dcfce7")
    line(CTL, (580, cy), (650, cy), w=2)
    line(CTL, (650, y), (650, 160), w=2)
    box(612, 160, 76, 34, ["D1", "band down"])
    line(CTL, (650, 194), (650, cy), (650, 278), w=2)
    dot(650, cy, CTL)
    box(600, 278, 90, 48, ["K1 coil", "1 is +, 8 is -" if k1 else "D2 across"])
    line(CTL, (600, 302), (560, 302), w=2)
    box(440, 277, 120, 50, ["S1 STOP", "push opens"], "#fee2e2", RA)
    line(CTL, (440, 302), (400, 302), w=2)
    box(300, 277, 100, 50, ["Q1", "run permit"])
    line(GND, (300, 302), (255, 302), (255, 330), w=2)
    line(SIG, (350, 327), (350, 540), w=2)
    text(358, 372, f"GPIO{D['aux_pins']['RUN_PERMIT']} through 1k", 12, fill=SIG)

    # relay seen from below, with the coil diode
    text(395, 402, "K1 from below, D2 at the coil", 13, 700)
    o.append(f'<rect x="455" y="412" width="190" height="80" rx="4" fill="#f8fafc" stroke="{INK}" stroke-width="1.5"/>')
    line(CTL, (480, 432), (420, 432), (420, 472), (480, 472), w=2)
    o.append(f'<polygon points="410,461 430,461 420,445" fill="{CTL}"/><rect x="409" y="441" width="22" height="4" fill="{CTL}"/>')
    text(368, 449, "band", 12, 700)
    text(368, 465, "D2", 12, 700)
    text(490, 456, "coil", 12)
    pads = {1: (480, 432), 3: (590, 432), 4: (622, 432), 8: (480, 472), 6: (590, 472), 5: (622, 472)} if k1 else {"+": (480, 432), "-": (480, 472)}
    for (n, (px, py)) in pads.items():
        o.append(f'<circle cx="{px}" cy="{py}" r="9" fill="#fff" stroke="{INK}" stroke-width="1.5"/>')
        text(px, py + 4, str(n), 12, 700, "middle")
    if k1:
        line(R12, (590, 441), (590, 463))
        line(R12, (622, 441), (622, 463))
        text(395, 509, "1 = coil +, 8 = coil -. No polarity of its own; D2 sets it.", 11)
        text(395, 523, "3 and 6 from F0. 4 and 5 to U1, U2, D1. Not to scale.", 11)
    else:
        text(395, 509, "Take the pin numbers from this relay's own sheet.", 11)
        text(395, 523, "The G2RL numbers do not apply to it.", 11)

    # 12 V return
    line(GND, (255, 155), (255, 345), (725, 345))
    line(GND, (740, 128), (725, 128), (725, 436), (740, 436))
    dot(255, 302, GND)
    dot(725, 345, GND)
    text(262, 182, "12 V return, never switched", 12)

    # banks
    for b, y0, col in (("A", 110, RA), ("B", 420, RB)):
        line(col, (890, y0), (925, y0))
        o.append(f'<rect x="925" y="{y0 - 35}" width="10" height="250" fill="{col}"/>')
        text(
            941,
            y0 - 23,
            f"BANK {b}, 5.5 V.  C{1 if b == 'A' else 2} 1000 uF to GND",
            12,
            700,
            fill=col,
        )
        cs = sorted(bank(b), key=lambda c: (CH[c]["fuse"], CH[c]["lane"]))
        yy, seen = y0 - 12, {}
        for c in cs:
            d, h = CH[c], 38
            f = d["fuse"]
            if f not in seen:
                seen[f] = yy
                line(col, (935, yy + 17), (960, yy + 17), w=2.5)
                box(
                    960,
                    yy + 2,
                    58,
                    30,
                    [f"{f}  {D['fuse']['branch'][kind(c)]['a']:.0f} A"],
                )
            else:
                line(col, (1040, seen[f] + 17), (1040, yy + 17), w=2.5)
            line(
                col, (1018 if seen[f] == yy else 1040, yy + 17), (1064, yy + 17), w=2.5
            )
            box(
                1064,
                yy,
                186,
                34,
                [f"P{d['lane']}  {c}  ", f"{kind(c)}   GPIO{d['gpio']}"],
                "#eff6ff" if kind(c) == "MG996R" else "#f8fafc",
            )
            yy += h + 3
    # bleeders and the link between the two returns
    for b, y0, col in (("A", 205, RA), ("B", 510, RB)):
        line(col, (925, y0 + 17), (890, y0 + 17), w=2)
        box(790, y0, 100, 34, [f"{BLEED[b]} 1k", "bleeder"])
        line(GND, (790, y0 + 17), (768, y0 + 17), w=2)
        text(764, y0 + 21, "GND", 12, 700, "end")
    line(GND, (725, 436), (725, 480), (692, 480), (692, 867))
    text(735, 478, "GND12 to GND link,", 12, 700)
    text(735, 494, "3 strands, never switched", 12)
    text(740, 158, "cut the output lead to 120 mm", 12)
    text(740, 174, "and solder it to the board", 12)

    # controller
    box(300, 540, 330, 330, [""], "#f0f9ff", SIG)
    text(465, 566, "A1  ESP32-DevKitC-32E", 15, 700, "middle")
    left = [
        (D["aux_pins"]["RAIL_A"], "RAIL_A"),
        (D["aux_pins"]["RAIL_B"], "RAIL_B"),
    ] + [(d["gpio"], c) for c, d in CH.items() if d["header"] == "J2"]
    right = [(d["gpio"], c) for c, d in CH.items() if d["header"] == "J3"] + [
        (D["aux_pins"]["RUN_PERMIT"], "RUN_PERMIT")
    ]
    for x, title, items in ((315, "J2 side", left), (480, "J3 side", right)):
        text(x, 594, title, 12, 700)
        for i, (g, n) in enumerate(items):
            text(x, 618 + 22 * i, f"GPIO{g}", 13, 700, fill=SIG)
            text(x + 58, 618 + 22 * i, n, 13)
    text(465, 806, "5V pin: leave empty", 13, 700, "middle", RA)
    text(465, 828, "Signals pass 470 ohm, with 10k to ground", 12, 400, "middle")
    text(465, 846, "on the servo side", 12, 400, "middle")
    box(60, 640, 150, 60, ["Computer", "USB data and power"])
    line(SIG, (210, 670), (300, 670), w=2)
    line(SIG, (630, 700), (700, 700), w=2)
    text(634, 690, "10 signals", 11, fill=SIG)
    box(700, 670, 150, 60, ["470 and 10k", "one pair per servo"])
    line(SIG, (850, 700), (1157, 700), (1157, 632), w=2)
    text(870, 692, "to the P1 to P10 headers on the board edge", 12, fill=SIG)
    box(700, 760, 150, 60, ["Rail dividers", "33k over 10k"])
    line(SIG, (700, 790), (630, 790), w=2)
    text(870, 786, "from the BANK A and BANK B buses,", 12)
    text(870, 802, "ahead of the fuses", 12)

    # servo return
    o.append(f'<rect x="700" y="862" width="550" height="10" fill="{GND}"/>')
    line(GND, (630, 855), (660, 855), (660, 867), (700, 867), w=2)
    text(
        700,
        892,
        "GND bus: ten servo returns, U1 and U2 outputs, C1, C2, bleeders, dividers, A1 GND, link to GND12",
        12,
    )
    text(
        30,
        930,
        "START needs the controller permit. STOP, a pulled plug, a brick shutdown or a controller reset all open K1, and it stays open until START is pressed again.",
        13,
    )
    text(
        30,
        951,
        "Opening K1 removes motor power. It does not slacken the lines, and a held object can drop. This is not a safety-rated stop.",
        13,
    )
    text(
        30,
        972,
        "Never join the two bank buses. Leave the controller's 5V pin empty. Which end of each small part goes where: components.csv.",
        13,
    )
    o.append("</svg>")
    return "\n".join(o) + "\n"


def tidy(v):
    if isinstance(v, dict):
        return {k: tidy(x) for k, x in v.items()}
    if isinstance(v, list):
        return [tidy(x) for x in v]
    return round(v, 4) if isinstance(v, float) else v


def outputs():
    r = tidy(calculate())
    return r, {
        "report.json": json.dumps(r, indent=1) + "\n",
        "pins.csv": pins_csv(),
        "wires.csv": wires_csv(),
        "components.csv": components_csv(),
        "wiring.svg": svg(),
        "layout.svg": L.svg(),
        "leads.csv": table(L.leads()),
        "drill.csv": table(L.drill()),
    }


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--check", action="store_true")
    a = p.parse_args()
    r, files = outputs()
    for name, body in files.items():
        if a.check:
            assert (HERE / name).read_text(encoding="utf-8") == body, (
                f"{name} is stale. Run power.py"
            )
        else:
            (HERE / name).write_text(body, encoding="utf-8")
    failed = [k for k, ok in r["checks"].items() if not ok]
    print(f"{len(r['checks']) - len(failed)} of {len(r['checks'])} checks pass")
    for k in failed:
        print("FAIL ", k)
    for k, ok in r["unmet"].items():
        if not ok:
            print("UNMET", k)
    raise SystemExit(bool(failed))


if __name__ == "__main__":
    main()
