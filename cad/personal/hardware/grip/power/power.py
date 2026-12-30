"""Power, wiring and pin checks for the ten-motor PWM hand. Never talks to a board.

python power.py           # rebuild report.json, pins.csv, wires.csv, wiring.svg
python power.py --check   # verify only
"""

import argparse
import csv
import io
import json
from math import hypot
from pathlib import Path

HERE = Path(__file__).resolve().parent
D = json.loads((HERE / "design.json").read_text(encoding="utf-8"))
CH, SERVO, REG, PS = D["channels"], D["servo"], D["regulator"], D["supply"]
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


def brick(amps):
    """Rail amps to brick load. Low brick voltage gives the higher current."""
    r = D["relay"]
    v = PS["v"] * (1 - PS["tol"])
    watts = amps * REG["v"] * (1 + REG["tol_assumed"]) / REG["efficiency_assumed"]
    return {
        "rail_a": amps,
        "input_w": watts,
        "input_a": watts / v + PS["v"] / r["coil_ohm"],
    }


# ---- resistance from the regulator to one servo
def drop_mm(channel):
    x, y = D["drops"]["servo_xy"][channel]
    bx, by = D["drops"]["board_xy"]
    return (
        hypot(x - bx, y - by) + D["drops"]["sled_slack_mm"] + D["drops"]["service_mm"]
    )


def path_ohm(channel, protection="fuse"):
    s, f = SERVO[kind(channel)], D["fuse"]
    if protection == "fuse":
        p = f["branch"][kind(channel)]["ohm"] * f["hot_factor"] + f["holder_ohm"]
    else:
        p = D["ptc_alternative"][kind(channel)]["r1max_ohm"]
    wires = 2 * ohm(
        D["drops"]["awg"][kind(channel)], drop_mm(channel) / 1000
    ) + 2 * ohm(s["lead_awg"], s["lead_m"])
    return p + wires + 4 * D["wire"]["contact_ohm"]


def voltage(channel, bank_others_a, protection="fuse", state="start"):
    """Servo voltage with the regulator at the bottom of its assumed tolerance."""
    v0 = REG["v"] * (1 - REG["tol_assumed"])
    lead = 2 * ohm(REG["lead_awg"], REG["lead_m"])
    m = kind(channel)
    rail = v0 - lead * bank_others_a
    r = lead + path_ohm(channel, protection)
    if state == "start":
        motor = 6.0 / SERVO[m]["stall_a_6v"]
        return rail * motor / (motor + r)
    return rail - r * hold_a(channel, v0)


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
        h = sum(hold[c] for c in cs)
        gain = sorted(
            (stall[c] - hold[c] for c in cs if kind(c) == "MG996R"), reverse=True
        )
        banks[b] = {
            "hold_a": h,
            "one_large_start_a": h + gain[0],
            "two_large_start_a": h + sum(gain),
            "all_stalled_a": sum(stall[c] for c in cs),
        }
    total = sum(hold.values())
    large = max(stall[c] - hold[c] for c in CH if kind(c) == "MG996R")
    small = max(stall[c] - hold[c] for c in CH if kind(c) == "MG90S")
    cases = {
        "nominal hold, allowance removed": brick(
            sum(hold_a(c, v0, factor=1.0) for c in CH)
        ),
        "all ten holding": brick(total),
        "holding, two large start": brick(total + 2 * large),
        "holding, two large and two small start": brick(total + 2 * large + 2 * small),
        "holding, all four large start": brick(total + 4 * large),
        "all ten stalled": brick(sum(stall.values())),
    }
    volts = {}
    for c in CH:
        others = sum(hold[k] for k in bank(CH[c]["bank"]) if k != c)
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
                "drop_mm": drop_mm(c),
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
        },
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
                sum(hold_a(c, v0, factor=3.0) for c in CH)
            ),
        },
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
        "brick covers a hold with any two motors starting": cases[
            "holding, two large start"
        ]["input_w"]
        <= PS["rated_w"]
        and cases["holding, two large start"]["input_a"] <= PS["rated_a"],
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
        "relay coil stays sealed": report["relay"]["coil_v_sealed"]
        >= report["relay"]["must_operate_v"],
        "PWM step is finer than the servo dead band": report["pwm"]["step_us"]
        < D["pwm"]["dead_band_us"]
        and 1 <= report["pwm"]["divider"] < 1024,
    }
    # Things the design does not meet. Kept apart so a pass cannot hide them.
    b = D["budget_usd"]
    report["unmet"] = {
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
        "low estimate fits the earlier electronics range": report["cost_usd"][
            "electronics"
        ][0]
        <= b["electronics"][1],
        "low estimate keeps the hand at 200 with its own brick": report["cost_usd"][
            "hand_own_brick"
        ][0]
        <= 200.0,
        "high estimate keeps the hand at 200 with its own brick": report["cost_usd"][
            "hand_own_brick"
        ][1]
        <= 200.0,
    }
    return report


def cost():
    with (HERE / "bom.csv").open(encoding="utf-8", newline="") as f:
        rows = list(csv.DictReader(f))
    b = D["budget_usd"]
    own = [round(sum(float(r[k]) for r in rows), 2) for k in ("low_usd", "high_usd")]
    hand = [
        round(b["hand_own_brick"][i] - b["electronics"][i] + own[i], 2) for i in (0, 1)
    ]
    return {
        "electronics": own,
        "earlier_electronics": b["electronics"],
        "hand_own_brick": hand,
        "hand_spare_brick": [round(h - b["brick"], 2) for h in hand],
    }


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
            "1k to Q1 base, 10k to ground. Low opens the motor relay",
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


def wires():
    """(from, to, awg, colour, length mm)."""
    w = [
        ("PS1 plug +", "J0 centre", "", "red", 0),
        ("J0 centre", "F0", 18, "red", 200),
        ("F0", "K1 contact in", 18, "red bus", 40),
        ("K1 contact out", "U1 in +", 18, "red", 90),
        ("K1 contact out", "U2 in +", 18, "red", 90),
        ("J0 sleeve", "GND12 bus", 18, "black", 200),
        ("GND12 bus", "U1 in -", 18, "black", 90),
        ("GND12 bus", "U2 in -", 18, "black", 90),
        ("F0", "S2 START", 22, "yellow", 250),
        ("S2 START", "K1 coil +", 22, "yellow", 250),
        ("K1 contact out", "D1 anode", 22, "yellow", 30),
        ("D1 cathode", "K1 coil +", 22, "yellow", 30),
        ("K1 coil -", "S1 STOP", 22, "yellow", 250),
        ("S1 STOP", "Q1 collector", 22, "yellow", 250),
        ("Q1 emitter", "GND12 bus", 22, "black", 30),
        ("U1 out +", "BANK A bus", 20, "red", 120),
        ("U2 out +", "BANK B bus", 20, "red", 120),
        ("U1 out -", "GND bus", 20, "black", 120),
        ("U2 out -", "GND bus", 20, "black", 120),
        ("A1 GND", "GND bus", 22, "black", 150),
        (f"A1 GPIO{D['aux_pins']['RUN_PERMIT']}", "Q1 base via 1k", 22, "blue", 150),
        (f"A1 GPIO{D['aux_pins']['RAIL_A']}", "divider A", 22, "blue", 150),
        (f"A1 GPIO{D['aux_pins']['RAIL_B']}", "divider B", 22, "blue", 150),
    ]
    for f in sorted({d["fuse"] for d in CH.values()}):
        b = next(d["bank"] for d in CH.values() if d["fuse"] == f)
        w.append((f"BANK {b} bus", f, 18, "red bus", 20))
    for c, d in sorted(CH.items(), key=lambda i: i[1]["lane"]):
        n = 10 * round(drop_mm(c) / 10)
        g = D["drops"]["awg"][kind(c)]
        w += [
            (d["fuse"], f"P{d['lane']} V+ {c}", g, "red", n),
            ("GND bus", f"P{d['lane']} GND {c}", g, "black", n),
            (f"A1 GPIO{d['gpio']} via 470", f"P{d['lane']} SIG {c}", 22, "blue", n),
        ]
    return w


def wires_csv():
    return table(
        [
            {
                "id": f"W{i:02d}",
                "start": a,
                "end": b,
                "awg": g,
                "colour": c,
                "length_mm": n or "",
            }
            for i, (a, b, g, c, n) in enumerate(wires(), 1)
        ]
    )


# ---- drawing
R12, RA, RB, GND, SIG, INK, CTL = (
    "#c2410c",
    "#b91c1c",
    "#a21caf",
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
        "Design only. Not built or powered. Wire list: wires.csv. Pins: pins.csv.",
        13,
    )

    # 12 V path
    y = 120
    box(30, 85, 130, 70, ["PS1 brick", "12 V, 5 A", "output floats"])
    box(200, 85, 110, 70, ["J0 plug", "pull to", "disconnect"], "#fef3c7")
    box(350, 85, 90, 70, ["F0", "5 A"])
    box(490, 85, 120, 70, ["K1 contact", "open at rest", "16 A"], "#fef3c7")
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
    box(622, 160, 56, 34, ["D1"])
    line(CTL, (650, 194), (650, cy), (650, 278), w=2)
    dot(650, cy, CTL)
    box(600, 278, 90, 48, ["K1 coil", "D2 across"])
    line(CTL, (600, 302), (560, 302), w=2)
    box(440, 277, 120, 50, ["S1 STOP", "push opens"], "#fee2e2", RA)
    line(CTL, (440, 302), (400, 302), w=2)
    box(300, 277, 100, 50, ["Q1", "run permit"])
    line(GND, (300, 302), (255, 302), (255, 330), w=2)
    line(SIG, (350, 327), (350, 540), w=2)
    text(358, 372, f"GPIO{D['aux_pins']['RUN_PERMIT']} through 1k", 12, fill=SIG)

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
    text(640, 690, "10 signals", 12, fill=SIG)
    box(700, 670, 150, 60, ["470 and 10k", "one pair per servo"])
    line(SIG, (850, 700), (1157, 700), (1157, 632), w=2)
    text(870, 692, "to P1 to P10, one signal wire each", 12, fill=SIG)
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
        "GND bus: all ten servo returns, U1 and U2 output returns, C1, C2, dividers and A1 GND",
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
        "Never join the two bank buses. Leave the controller's 5V pin empty.",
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
        "wiring.svg": svg(),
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
