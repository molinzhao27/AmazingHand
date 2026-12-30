"""Build and check the hand's low-voltage electrical pack. Talks to no hardware.

    python electrical.py          rewrite wiring_*.svg, report.json and the README number tables
    python electrical.py --check  recompute everything, compare with the files on disk

The checker reads the SVG files back and traces the drawn wires, so a diagram that merely looks
right but is not connected right fails. It cannot check a built panel.

No servo register appears in any current or force figure: a torque setting is a duty setting, not a limit.
"""

import csv
import json
import math
import re
import sys
import xml.etree.ElementTree as ET
from html import escape
from pathlib import Path

HERE = Path(__file__).resolve().parent
D = json.loads((HERE / "design.json").read_text())
B, R, NAMES = D["bench"], D["rack"], D["channels"]
STS, SCS = "STS3215-C001", "SCS0009"
TRIP = B["trip_a"]
CHANNEL_COLUMNS = ["id", "name", "header", "fuse", "wire_plus", "wire_return", "wire_data", "first_used"]


# ---------------------------------------------------------------- numbers

def ohm_per_m(awg):
    """Copper resistance from the AWG diameter, with 3 % for stranding."""
    d = 0.127e-3 * 92 ** ((36 - awg) / 39)
    rho = 1.724e-8 * (1 + 0.00393 * (D["ambient_copper_c"] - 20))
    return 1.03 * rho / (math.pi * d * d / 4)


def loop_ohm(run):
    return 2 * run["one_way_m"] * ohm_per_m(run["awg"]) + run["extra_ohm"]


def pull_n(kgcm, radius_mm):
    return kgcm * 98.0665 / radius_mm


def stall_share(m, volts, supply_a):
    """Largest share of stall torque an ideal PWM bridge could make from a limited supply current.

    The bridge trades voltage for current, so the winding can carry more than the supply delivers:
    supply power = winding heat at standstill. Torque follows current above the no-load current.
    """
    winding_a = min(m["stall_a"], math.sqrt(volts * supply_a / m["winding_ohm"]))
    return (winding_a - m["no_load_a"]) / (m["stall_a"] - m["no_load_a"])


def bench_numbers():
    m, runs, ohm = D["servos"][STS], B["runs"], D["fuse"]["cold_ohm"]
    feed = loop_ohm(runs["feed"]) + ohm[str(B["main_fuse_a"])]
    branch = loop_ohm(runs["channel"]) + loop_ohm(runs["servo lead"]) + ohm[str(B["channel_fuse_a"])]
    rc = B["bleed_ohm"] * B["bulk_uf"] * 1e-6
    servos = {}
    for name, s in D["servos"].items():
        high = s["stall_kgcm"] * (1 + s["tolerance"])
        servos[name] = {
            "two_idle_a": 2 * s["idle_a"], "two_no_load_a": 2 * s["no_load_a"], "two_rated_a": 2 * s["rated_a"],
            "two_stall_max_a": 2 * s["stall_a"] * (1 + s["tolerance"]),
            "winding_limit_a": B["supply_v"] / s["winding_ohm"],
            "stall_pull_flexor_n": pull_n(high, D["spool_radius_mm"]["flexor"]),
            "stall_pull_side_n": pull_n(high, D["spool_radius_mm"]["side"]),
        }
    return {
        "servos": servos,
        "servo_v_at_one_moving_trip": B["supply_v"] - TRIP["one_moving"] * (feed + branch),
        "servo_v_at_two_moving_trip": B["supply_v"] - TRIP["two_moving"] * (feed + branch),
        "stall_share_possible_at_one_moving_trip": stall_share(m, B["supply_v"], TRIP["one_moving"]),
        "bleed_to_half_volt_s": rc * math.log(B["supply_v"] / 0.5),
        "bleed_w": B["supply_v"] ** 2 / B["bleed_ohm"],
        "panel_idle_a": B["supply_v"] / B["bleed_ohm"] + (B["supply_v"] - 2.0) / B["led_ohm"],
        "data_pullup_backfeed_ma": 1000 * 3.3 / B["adapter_pullup_ohm"],
    }


def divider(kohm, volts):
    """Lowest, nominal and highest trip voltage of a resistor divider on a comparator pin."""
    k, t = kohm[0] / kohm[1], R["efuse"]["resistor_tolerance"]
    return [volts[0] * (1 + k * (1 - t) / (1 + t)), volts[1] * (1 + k), volts[2] * (1 + k * (1 + t) / (1 - t))]


def rack_numbers():
    s, u, e, m = R["supply"], R["regulator"], R["efuse"], D["servos"][STS]
    bank, total = max(len(v) for v in R["banks"].values()), len(NAMES)
    v_hi, v_in = u["v"] * (1 + u["tolerance"]), s["v"] * (1 - s["tolerance"])
    trip, burst = e["trip_a"][2], e["trip_a"][2] * e["blanking_ratio"]
    watts = lambda amps: amps * v_hi / u["efficiency"]
    return {
        "bus_v": [u["v"] * (1 - u["tolerance"]), v_hi],
        "all_rated_a": total * m["rated_a"],
        "all_stalled_max_a_without_trips": total * m["stall_a"] * (1 + m["tolerance"]),
        "bank_at_trip_a": bank * trip, "bank_in_blanking_a": bank * burst,
        "total_at_trip_a": total * trip, "total_in_blanking_a": total * burst,
        "input_w_at_trip": watts(total * trip), "input_w_in_blanking": watts(total * burst),
        "input_a_at_trip": watts(total * trip) / v_in, "input_a_in_blanking": watts(total * burst) / v_in,
        "bank_input_a_at_trip": watts(bank * trip) / v_in, "bank_input_a_in_blanking": watts(bank * burst) / v_in,
        "blanking_ms": [dv * e["timer_nf"] / ua for dv, ua in zip(e["timer_dv"], e["timer_ua"])],
        "fast_trip_min_a": e["trip_a"][0] * e["blanking_ratio"],
        "overvoltage_off_v": divider(e["over_kohm"], e["rising_v"]),
        "undervoltage_off_v": divider(e["under_kohm"], e["falling_v"]),
        "undervoltage_on_v": divider(e["under_kohm"], e["rising_v"]),
        "stall_share_possible_at_trip": stall_share(m, v_hi, trip),
    }


def number_checks(b, r):
    sts, keep, contact = D["servos"][STS], D["fuse"]["continuous_fraction"], D["contact_limit_a"]
    s, u, e = R["supply"], R["regulator"], R["efuse"]
    return {
        "bench: supply cutoff is at least 0.5 V under the servo maximum": all(
            B["supply_cutoff_v"] <= m["v_max"] - 0.5 for m in D["servos"].values()),
        "bench: supply cutoff is at least 0.5 V over the set voltage": B["supply_cutoff_v"] >= B["supply_v"] + 0.5,
        "bench: no trip setting exceeds the main fuse's continuous rating":
            max(TRIP.values()) <= keep * B["main_fuse_a"],
        "bench: one-servo trip is under one published stall": TRIP["one_moving"] < sts["stall_a"] * (1 - sts["tolerance"]),
        "bench: two-servo trip still covers both at rated load": TRIP["two_moving"] > 2 * sts["rated_a"],
        "bench: channel fuse protects even a 28 AWG servo lead": B["channel_fuse_a"] <= contact["28"],
        "bench: channel fuse carries rated current continuously": all(
            m["rated_a"] <= keep * B["channel_fuse_a"] for m in D["servos"].values()),
        "bench: servo stays 1 V above its firmware low-voltage trip":
            b["servo_v_at_two_moving_trip"] > sts["firmware_low_v"] + 1,
        "bench: bleed resistor takes the bus under 0.5 V within 1 s": b["bleed_to_half_volt_s"] < 1,
        "bench: bleed resistor runs at half its rating or less": b["bleed_w"] <= B["bleed_w"] / 2,
        "bench: panel alone stays under the panel trip": b["panel_idle_a"] < TRIP["panel"] / 2,
        "rack: every servo is in exactly one bank": sorted(sum(R["banks"].values(), [])) == list(range(1, 11)),
        "rack: rated servo current is under 75 % of the lowest trip": sts["rated_a"] <= 0.75 * e["trip_a"][0],
        "rack: a bank regulator carries five channels at the highest trip": r["bank_at_trip_a"] <= 0.5 * u["continuous_a"],
        "rack: a bank regulator carries five channels in blanking": r["bank_in_blanking_a"] <= u["continuous_a"],
        "rack: supply carries ten channels at the highest trip": r["input_a_at_trip"] <= 0.5 * s["a"]
        and r["input_w_at_trip"] <= 0.5 * s["w"],
        "rack: supply carries ten channels in blanking": r["input_a_in_blanking"] <= s["a"]
        and r["input_w_in_blanking"] <= s["w"],
        "rack: fuses carry the steady load": r["input_a_at_trip"] <= keep * R["main_fuse_a"]
        and r["bank_input_a_at_trip"] <= keep * R["bank_fuse_a"] and e["trip_a"][2] <= keep * R["channel_fuse_a"],
        "rack: channel fuse protects a 26 AWG servo lead": R["channel_fuse_a"] <= contact["26"],
        "rack: stop switch is rated above the main fuse": R["stop_switch_a"] > R["main_fuse_a"],
        "rack: overvoltage switch-off sits between the bus and the servo maximum":
            r["bus_v"][1] + 0.3 < r["overvoltage_off_v"][0] and r["overvoltage_off_v"][2] < sts["v_max"] - 0.3,
        "rack: channel turns on at the lowest bus voltage": r["undervoltage_on_v"][2] < r["bus_v"][0],
        "rack: channel turns off above the servo's firmware low-voltage trip":
            r["undervoltage_off_v"][0] > sts["firmware_low_v"] + 0.5,
        "rack: a shorted regulator stays inside the channel switch's input range": s["cutoff_v"][1] < e["input_max_v"],
    }


# ---------------------------------------------------------------- diagram

COLOR = {"SRC+": "#c2410c", "IN+": "#c2410c", "SW+": "#c2410c", "RUN+": "#c2410c", "FA+": "#c2410c", "FB+": "#c2410c",
         "6V+": "#b91c1c", "6VA+": "#b91c1c", "6VB+": "#b91c1c", "CH+": "#b91c1c",
         "RET": "#111827", "DATA": "#1d4ed8", "USB_HOST": "#7c3aed", "USB_ISO": "#7c3aed"}
W, H = 1700, 1240
GREY, RED, BLUE, GREEN = "#475569", "#b91c1c", "#1d4ed8", "#047857"
P_FILL, N_FILL, D_FILL, U_FILL = "#fecaca", "#d1d5db", "#bfdbfe", "#ddd6fe"
FUSE_FILL = "#fef3c7"


class Sheet:
    def __init__(self):
        self.boxes, self.wires, self.pins, self.texts = [], [], [], []

    def text(self, x, y, s, size=15, anchor="middle", weight=400, fill="#111827"):
        self.texts.append(f'<text x="{x}" y="{y}" font-size="{size}" text-anchor="{anchor}" '
                          f'font-weight="{weight}" fill="{fill}">{escape(s)}</text>')

    def box(self, name, x, y, w, h, lines=(), fill="#f8fafc", stroke="#475569", dash=False, top=24, size=15):
        d = ' stroke-dasharray="8 6"' if dash else ""
        self.boxes.append(f'<rect data-box="{name}" x="{x}" y="{y}" width="{w}" height="{h}" rx="6" '
                          f'fill="{fill}" stroke="{stroke}" stroke-width="2"{d}/>')
        for i, s in enumerate(lines):
            self.text(x + w / 2, y + top + i * (size + 5), s, size if i else size + 1, weight=400 if i else 700)

    def pin(self, name, x, y, fill="#ffffff"):
        self.pins.append(f'<circle data-pin="{name}" cx="{x}" cy="{y}" r="5" fill="{fill}" stroke="#111827" '
                         'stroke-width="2"/>')

    def bar(self, name, x, y, w, h, net):
        self.boxes.append(f'<rect data-bar="{name}" x="{x}" y="{y}" width="{w}" height="{h}" fill="{COLOR[net]}"/>')

    def joint(self, net, x, y):
        self.pins.append(f'<circle cx="{x}" cy="{y}" r="6" fill="{COLOR[net]}"/>')

    def wire(self, net, points, width=3):
        pts = " ".join(f"{x},{y}" for x, y in points)
        self.wires.append((net, f'<polyline points="{pts}" fill="none" stroke="#ffffff" stroke-width="{width + 6}"/>',
                                f'<polyline data-net="{net}" points="{pts}" fill="none" stroke="{COLOR[net]}" '
                                f'stroke-width="{width}" stroke-linejoin="round"/>'))

    def svg(self, title, desc):
        # Per net: all white gaps first, then all lines. Crossings get a gap, joints of one net do not.
        nets = sorted({w[0] for w in self.wires}, key=lambda k: ({"DATA": 0, "RET": 1}.get(k, 2), k))
        wires = [w[layer] for net in nets for layer in (1, 2) for w in self.wires if w[0] == net]
        return "\n".join([
            f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" '
            'font-family="Helvetica, Arial, sans-serif">',
            f"<title>{escape(title)}</title><desc>{escape(desc)}</desc>",
            f'<rect width="{W}" height="{H}" fill="#ffffff"/>',
            *wires, *self.boxes, *self.pins, *self.texts, "</svg>", ""])


def data_side(s, top, lines):
    """Adapter, USB isolator and computer. Returns nothing; the DATA bus must already reach (100, top)."""
    s.box("ADAPTER", 60, top, 330, 130, lines, top=62)
    s.pin("ADAPTER.DATA", 100, top, D_FILL)
    s.pin("ADAPTER.V+", 200, top)
    s.pin("ADAPTER.GND", 300, top, N_FILL)
    s.text(200, top - 12, "V+ : no wire", 14, weight=700, fill=RED)
    s.text(100, top + 25, "DATA", 13)
    s.text(300, top + 25, "GND", 13)
    y = top + 75
    s.box("ISO", 500, y - 50, 200, 100, ["U2 USB isolator", "Adafruit 2107", "not a safety barrier"], fill="#f5f3ff", top=34, size=14)
    s.box("HOST", 810, y - 50, 180, 100, ["Computer", "USB in last,", "USB out first"], fill="#f5f3ff", top=34, size=14)
    for name, x in (("ADAPTER.USB", 390), ("ISO.HAND", 500), ("ISO.HOST", 700), ("HOST.USB", 810)):
        s.pin(name, x, y, U_FILL)
    s.wire("USB_ISO", [(390, y), (500, y)])
    s.wire("USB_HOST", [(700, y), (810, y)])


def servo(s, i, cx, y, lines, bus_y, ret_y, w=132):
    s.box(f"SERVO{i}", cx - w / 2, y, w, 112, lines, fill="#eff6ff", top=34, size=14)
    s.pin(f"SERVO{i}.V+", cx, y, P_FILL)
    s.pin(f"SERVO{i}.DATA", cx - 34, y + 112, D_FILL)
    s.pin(f"SERVO{i}.GND", cx + 34, y + 112, N_FILL)
    s.wire("DATA", [(cx - 34, y + 112), (cx - 34, bus_y)])
    s.joint("DATA", cx - 34, bus_y)
    s.wire("RET", [(cx + 34, y + 112), (cx + 34, ret_y)])
    s.text(cx + 41, y + 176, f"{i}N", 14, "start")
    s.text(cx - 40, y + 136, f"{i}D", 14, "end", fill=BLUE)


def fuse(s, name, cx, y, amps):
    s.box(name, cx - 42, y, 84, 44, [f"{name}: {amps:g} A"], fill=FUSE_FILL, top=28)
    s.pin(f"{name}a", cx, y, P_FILL)
    s.pin(f"{name}b", cx, y + 44, P_FILL)


def legend(s, entries):
    for i, (net, label) in enumerate(entries):
        x, y = 1290 + (i % 2) * 200, 46 + (i // 2) * 22
        s.texts.append(f'<line x1="{x}" y1="{y - 5}" x2="{x + 30}" y2="{y - 5}" stroke="{COLOR[net]}" stroke-width="5"/>')
        s.text(x + 38, y, label, 14, "start")


def notes(s, y, items):
    for i, note in enumerate(items):
        s.text(60, y + i * 26, f"{i + 1}. {note}", 16, "start")


def bench_diagram():
    s = Sheet()
    s.text(40, 46, "Bench panel: one, then two STS3215-C001 at 6.0 V", 26, "start", 700)
    s.text(40, 74, "Bench use only, attended, never more than two servos. Not a section of the ten-servo rack.", 16, "start", fill=GREY)
    legend(s, [("6V+", "6.0 V servo bus"), ("RET", "return"), ("DATA", "servo data"), ("USB_HOST", "USB"), ("SRC+", "6.0 V feed")])

    s.box("PSU", 40, 120, 220, 180, ["Lab supply", f"{B['supply_v']:.1f} V", f"voltage cutoff {B['supply_cutoff_v']} V", "current trip: see table",
                                     "output floating"], top=50)
    s.box("J0", 330, 120, 90, 180, ["J0", "XT30", "keyed"], top=80)
    s.box("F0", 480, 135, 90, 50, [f"F0: {B['main_fuse_a']} A"], fill=FUSE_FILL, top=31)
    s.box("S1", 630, 125, 110, 70, ["S1  STOP", "20 A DC"], fill="#fee2e2", top=30)
    for name, x in [("PSU+", 260), ("J0+a", 330), ("J0+b", 420), ("F0a", 480), ("F0b", 570), ("S1a", 630), ("S1b", 740)]:
        s.pin(name, x, 160, P_FILL)
    for name, x in [("PSU-", 260), ("J0-a", 330), ("J0-b", 420)]:
        s.pin(name, x, 260, N_FILL)
    for name, x, lines in [("C1", 850, ["C1", f"{B['bulk_uf']} µF 16 V"]), ("R1", 1000, ["R1 bleed", f"{B['bleed_ohm']} Ω {B['bleed_w']} W"]),
                           ("LED", 1150, [f"LED + {B['led_ohm']} Ω", "on = live"])]:
        s.box(name, x - 60, 185, 120, 50, lines, top=20, size=13)
        s.pin(f"{name}+", x, 185, P_FILL)
        s.pin(f"{name}-", x, 235, N_FILL)
        s.wire("6V+", [(x, 160), (x, 185)])
        s.wire("RET", [(x, 235), (x, 260)])
        s.joint("6V+", x, 160)
        s.joint("RET", x, 260)
    s.wire("SRC+", [(260, 160), (330, 160)], 5)
    s.wire("SRC+", [(420, 160), (480, 160)], 5)
    s.wire("IN+", [(570, 160), (630, 160)], 5)
    s.wire("6V+", [(740, 160), (1290, 160), (1290, 350), (450, 350), (450, 420)], 5)
    s.wire("RET", [(260, 260), (330, 260)], 5)
    s.wire("RET", [(420, 260), (1350, 260), (1350, 390), (870, 390), (870, 780)], 5)
    s.text(640, 284, "18 AWG feed and return. Return is never switched or fused", 14, fill=GREY)
    s.text(295, 150, "+", 18, weight=700)
    s.text(295, 250, "\u2212", 18, weight=700)

    s.bar("BUS+", 180, 420, 540, 16, "6V+")
    s.bar("BUS-", 180, 780, 760, 16, "RET")
    s.text(300, 408, "+6.0 V", 14, fill=GREY)
    s.text(500, 816, "Return bar: single common point", 14, fill=GREY)
    for i, cx in zip(B["channels"], (300, 600)):
        fuse(s, f"F{i}", cx, 464, B["channel_fuse_a"])
        s.wire("6V+", [(cx, 436), (cx, 464)])
        s.wire("CH+", [(cx, 508), (cx, 590)])
        s.text(cx + 8, 552, f"{i}P", 14, "start", fill=RED)
        servo(s, i, cx, 590, [f"ID {i}  {NAMES[i - 1]}", STS, "HAND 6 V", f"plug J{i}"], 745, 780, w=170)
    s.text(520, 836, "Each P and N pair: 22 AWG, twisted, under 0.6 m", 14, fill=GREY)
    s.wire("DATA", [(566, 745), (100, 745), (100, 880)])
    s.wire("RET", [(300, 880), (300, 796)])
    data_side(s, 880, ["A1 Bus Servo Adapter (A)", "jumper B (USB)", "power jack and screws: EMPTY"])

    x, rows = 1010, [
        ("Stage", "Supply current trip", 700),
        ("A  Panel only", f"{TRIP['panel']} A", 400),
        ("B  One STS3215, torque off", f"{TRIP['one_idle']} A", 400),
        ("B  One STS3215, moving", f"{TRIP['one_moving']:.1f} A", 400),
        ("C  Two STS3215, index trial", f"{TRIP['two_moving']} A", 400),
        ("Option: two SCS0009 instead", f"{TRIP['two_scs']:.1f} A", 400)]
    s.box("STAGES", x, 440, 640, 250, fill="#ecfdf5", stroke=GREEN)
    for k, (a, b, weight) in enumerate(rows):
        s.text(x + 24, 474 + k * 30, a, 16, "start", weight)
        s.text(x + 400, 474 + k * 30, b, 16, "start", weight)
    s.text(x + 24, 672, "Set the supply to trip off and stay off, not to hold a limit.", 15, "start", fill=GREEN)
    s.box("ARM", 1070, 880, 580, 130, ["Talon arm: no connection of any kind", "Its servos use the same 3-pin plug at a higher voltage.",
                                       "Tag every hand plug HAND 6 V."], fill="#fff1f2", stroke="#be123c", dash=True, top=40)
    notes(s, 1066, [
        "S1 is the stop. It removes power, but a geared servo may keep its tendon tight. Fit a hand release for every tendon.",
        "The supply trip and the fuses protect wiring. They do not limit finger force: a servo can still pull hard below the trip.",
        "Go by function, not pin number: Feetech numbers this plug both ways round. V+ is the middle contact. Prove each one with a meter.",
        "Power on: S1, supply, then USB. Power off: torque off, USB out, supply, S1. In trouble: S1 first, then USB out.",
        "Never mix servo families. SCS0009 uses the same plug with a different register map.",
    ])
    return s.svg("Bench panel for one or two hand servos", "Lab supply, stop, two fused channels, return and isolated data wiring")


def rack_diagram():
    s, e = Sheet(), R["efuse"]
    s.text(40, 46, "Ten-servo rack: architecture only, not a build drawing", 26, "start", 700, RED)
    s.text(40, 74, "Needs a designed circuit board, a mechanical force limiter and the bench results listed in the README.", 16, "start", fill=GREY)
    legend(s, [("SRC+", "12 V"), ("6VA+", "6.0 V"), ("RET", "return"), ("DATA", "servo data"), ("USB_HOST", "USB")])

    s.box("PSU", 40, 110, 200, 130, ["PS1 desktop supply", R["supply"]["part"], "12 V, 15 A", "\u2212 is mains earth"], top=40, size=14)
    s.box("F0", 290, 125, 90, 50, [f"F0: {R['main_fuse_a']} A"], fill=FUSE_FILL, top=31)
    s.box("S1", 430, 125, 100, 50, ["S1  STOP"], fill="#fee2e2", top=31)
    s.box("K1", 580, 125, 110, 50, ["K1  RUN"], fill="#fee2e2", top=31)
    s.box("CTRL", 40, 270, 600, 100, ["K1 run relay", "Closes only on a START press. Drops out if 12 V is lost, S1 opens",
                                       "or any channel reports a fault, and stays out until the next START."], fill="#fff7ed", stroke="#c2410c",
          dash=True, top=32, size=14)
    chain = [("PSU+", 240), ("F0a", 290), ("F0b", 380), ("S1a", 430), ("S1b", 530), ("K1a", 580), ("K1b", 690)]
    for name, x in chain:
        s.pin(name, x, 150, P_FILL)
    s.pin("PSU-", 240, 210, N_FILL)
    s.wire("SRC+", [(240, 150), (290, 150)], 5)
    s.wire("IN+", [(380, 150), (430, 150)], 5)
    s.wire("SW+", [(530, 150), (580, 150)], 5)
    s.wire("RUN+", [(690, 150), (800, 150)], 5)
    s.wire("RUN+", [(760, 150), (760, 290), (800, 290)], 5)
    s.joint("RUN+", 760, 150)
    for bank, y in (("B", 150), ("A", 290)):
        s.box(f"F{bank}", 800, y - 25, 90, 50, [f"F{bank}: {R['bank_fuse_a']} A"], fill=FUSE_FILL, top=31)
        s.pin(f"F{bank}a", 800, y, P_FILL)
        s.pin(f"F{bank}b", 890, y, P_FILL)
        s.box(f"REG{bank}", 940, y - 40, 180, 120, [f"U1{bank} regulator", R["regulator"]["part"], "6.0 V out"], top=54, size=14)
        s.pin(f"REG{bank}_IN", 940, y, P_FILL)
        s.pin(f"REG{bank}_OUT", 1120, y, P_FILL)
        s.pin(f"REG{bank}_GND_IN", 940, y + 60, N_FILL)
        s.pin(f"REG{bank}_GND_OUT", 1120, y + 60, N_FILL)
        s.wire(f"F{bank}+", [(890, y), (940, y)], 5)
    s.wire("RET", [(240, 210), (940, 210)], 5)
    s.wire("RET", [(720, 210), (720, 350), (940, 350)], 5)
    s.joint("RET", 720, 210)
    s.wire("RET", [(1120, 210), (1660, 210), (1660, 878)], 5)
    s.wire("RET", [(1120, 350), (1660, 350)], 5)
    s.joint("RET", 1660, 350)
    s.wire("6VA+", [(1120, 290), (1170, 290), (1170, 400), (455, 400), (455, 440)], 5)
    s.wire("6VB+", [(1120, 150), (1250, 150), (1250, 440)], 5)
    s.text(1440, 236, "Return is never switched or fused", 14, fill=GREY)

    s.bar("BUSA+", 80, 440, 750, 16, "6VA+")
    s.bar("BUSB+", 845, 440, 750, 16, "6VB+")
    s.bar("BUS-", 140, 870, 1530, 16, "RET")
    s.text(250, 430, "Bank A, +6.0 V", 14, fill=GREY)
    s.text(1440, 430, "Bank B, +6.0 V", 14, fill=GREY)
    data_x = []
    for bank, ids in R["banks"].items():
        for i in ids:
            cx = 151 + (i - 1) * 152
            s.box(f"E{i}", cx - 58, 478, 116, 62, [f"E{i} switch", f"trips at {e['trip_a'][1]:.1f} A"], fill="#dcfce7", stroke=GREEN, top=27, size=13)
            s.pin(f"E{i}a", cx, 478, P_FILL)
            s.pin(f"E{i}b", cx, 540, P_FILL)
            fuse(s, f"F{i}", cx, 564, R["channel_fuse_a"])
            s.wire(f"6V{bank}+", [(cx, 456), (cx, 478)])
            s.wire("CH+", [(cx, 540), (cx, 564)])
            s.wire("CH+", [(cx, 608), (cx, 680)])
            s.text(cx + 8, 650, f"{i}P", 14, "start", fill=RED)
            servo(s, i, cx, 680, [f"ID {i}", NAMES[i - 1], STS, f"plug J{i}"], 835, 870)
            data_x.append(cx - 34)
    s.text(900, 908, "Return bar: single common point. Each P and N pair: 22 AWG, twisted", 14, fill=GREY)
    s.wire("DATA", [(max(data_x), 835), (100, 835), (100, 960)])
    s.wire("RET", [(300, 960), (300, 886)])
    data_side(s, 960, ["A1 Bus Servo Adapter (A)", "jumper B (USB)", "power jack and screws: EMPTY"])
    s.box("EFUSE", 1070, 950, 580, 150, [f"E1 to E10: {e['part']}, one per servo", "Latches off on overcurrent. Switches off over 6.8 V or under 5.0 V.",
                                        "Blocks reverse current, so braking energy stays at the servo:", "size each channel's capacitor from bench measurements."],
          fill="#dcfce7", stroke=GREEN, top=40, size=14)
    notes(s, 1130, [
        "The current budget is the sum of ten hardware trips. No servo setting and no staggered motion is counted.",
        "Nothing here limits finger force or releases a tendon. Both need mechanical parts.",
        "S1 and K1 are not a safety-rated emergency stop.",
        "One data line for ten servos is unproven. If the signal is poor, split it into one line per bank.",
    ])
    return s.svg("Ten-servo rack architecture", "12 V supply, stop, run relay, two 6 V banks, ten protected channels, return and isolated data")


# ---------------------------------------------------------------- reading the drawing back

def read(svg):
    root = ET.fromstring(svg)
    tag = lambda e: e.tag.split("}")[-1]
    f = lambda e, *k: tuple(float(e.get(a)) for a in k)
    pins, bars, boxes, wires, texts = {}, {}, {}, [], []
    for e in root.iter():
        if e.get("data-pin"):
            assert e.get("data-pin") not in pins, "duplicate pin " + e.get("data-pin")
            pins[e.get("data-pin")] = f(e, "cx", "cy")
        elif e.get("data-bar"):
            bars[e.get("data-bar")] = f(e, "x", "y", "width", "height")
        elif e.get("data-box"):
            boxes[e.get("data-box")] = f(e, "x", "y", "width", "height")
        elif e.get("data-net"):
            wires.append((e.get("data-net"), [tuple(map(float, p.split(","))) for p in e.get("points").split()]))
        elif tag(e) == "text":
            texts.append((f(e, "x", "y", "font-size"), e.get("text-anchor"), e.get("font-weight"), e.text))
    return pins, bars, boxes, wires, texts


def on_segment(p, a, b, tol=0.6):
    return (min(a[0], b[0]) - tol <= p[0] <= max(a[0], b[0]) + tol
            and min(a[1], b[1]) - tol <= p[1] <= max(a[1], b[1]) + tol
            and (abs(a[0] - b[0]) < tol or abs(a[1] - b[1]) < tol))


def segments(points):
    return list(zip(points, points[1:]))


def graph(pins, bars, wires, internal, cut=()):
    """Connected groups. Wires join pins and bars they end on, and same-net wires they end on (tees)."""
    parent = {}

    def find(a):
        parent.setdefault(a, a)
        while parent[a] != a:
            a = parent[a]
        return a

    def join(a, b):
        parent[find(a)] = find(b)

    for k, (net, pts) in enumerate(wires):
        me = f"wire{k}"
        find(me)
        for end in (pts[0], pts[-1]):
            for name, p in pins.items():
                if math.dist(p, end) < 1:
                    join(me, name)
            for name, (x, y, w, h) in bars.items():
                if x - 1 <= end[0] <= x + w + 1 and y - 1 <= end[1] <= y + h + 1:
                    join(me, name)
            for j, (other, q) in enumerate(wires):
                if j != k and any(on_segment(end, a, b) for a, b in segments(q)):
                    assert net == other, f"{net} wire touches {other} at {end}"
                    join(me, f"wire{j}")
    for part, a, b in internal:
        if part not in cut:
            join(a, b)
    return find


BENCH_PARTS = {"J0": ("J0+a", "J0+b"), "J0-": ("J0-a", "J0-b"), "F0": ("F0a", "F0b"), "S1": ("S1a", "S1b")}
RACK_PARTS = {"F0": ("F0a", "F0b"), "S1": ("S1a", "S1b"), "K1": ("K1a", "K1b")}
for _b in "AB":
    RACK_PARTS |= {f"F{_b}": (f"F{_b}a", f"F{_b}b"), f"U1{_b}": (f"REG{_b}_IN", f"REG{_b}_OUT"),
                   f"U1{_b}-": (f"REG{_b}_GND_IN", f"REG{_b}_GND_OUT")}
DIAGRAMS = {
    "wiring_bench.svg": (bench_diagram, B["channels"], BENCH_PARTS, ["F0", "S1"], ["F{}"], {}),
    "wiring_rack.svg": (rack_diagram, list(range(1, 11)), RACK_PARTS, ["F0", "S1", "K1"], ["E{}", "F{}"], R["banks"]),
}


def drawing_checks(svg, ids, parts, series, per_channel, banks):
    pins, bars, boxes, wires, texts = read(svg)
    own = {k.format(i): (f"{k.format(i)}a", f"{k.format(i)}b") for i in ids for k in per_channel}
    internal = [(name, a, b) for name, (a, b) in (parts | own).items()]
    positive = [n for n in parts | own if not n.endswith("-")]

    def fed(*cut):
        g = graph(pins, bars, wires, internal, cut)
        return [i for i in ids if g("PSU+") == g(f"SERVO{i}.V+")]

    g = graph(pins, bars, wires, internal)
    bare = graph(pins, bars, wires, internal, positive)
    groups = {n: g(n) for n in ("PSU+", "PSU-", "ADAPTER.DATA", "ADAPTER.USB", "HOST.USB", "ADAPTER.V+")}
    touched = [p for _, pts in wires for p in (pts[0], pts[-1])]
    loose = [p for p in pins if p != "ADAPTER.V+" and not any(math.dist(pins[p], t) < 1 for t in touched)]

    crossing, overlap, spill, extents, covered = [], [], [], [], []
    for net, pts in wires:
        for a, b in segments(pts):
            for name, (x, y, w, h) in boxes.items():
                if (max(a[0], b[0]) > x + 1 and min(a[0], b[0]) < x + w - 1
                        and max(a[1], b[1]) > y + 1 and min(a[1], b[1]) < y + h - 1):
                    crossing.append((net, name))
    flat = [(net, a, b) for net, pts in wires for a, b in segments(pts)]
    for i, (n1, a, b) in enumerate(flat):
        for n2, c, d in flat[i + 1:]:
            for k in (0, 1):
                if n1 != n2 and a[k] == b[k] == c[k] == d[k]:
                    o = 1 - k
                    if min(max(a[o], b[o]), max(c[o], d[o])) - max(min(a[o], b[o]), min(c[o], d[o])) > 1:
                        overlap.append((n1, n2))
    for (x, y, size), anchor, weight, text in texts:
        w = len(text) * size * (0.58 if weight == "700" else 0.53)
        left = {"start": x, "middle": x - w / 2, "end": x - w}[anchor]
        inside = [b for b in boxes.values() if b[0] <= x <= b[0] + b[2] and b[1] <= y <= b[1] + b[3]]
        lo, hi = (inside[0][0], inside[0][0] + inside[0][2]) if inside else (0, W)
        if left < lo or left + w > hi or y > H - 8:
            spill.append(text)
        extents.append((left, y - 0.75 * size, left + w, y + 0.2 * size, text))
        lines = [(min(a[0], b[0]), min(a[1], b[1]), max(a[0], b[0]), max(a[1], b[1])) for _, a, b in flat]
        solid = [] if inside else [(bx, by, bx + bw, by + bh) for bx, by, bw, bh in [*boxes.values(), *bars.values()]]
        if any(left < c[2] and c[0] < left + w and y - 0.75 * size < c[3] and c[1] < y + 0.2 * size for c in lines + solid):
            covered.append(text)
    clash = [(a[4], b[4]) for i, a in enumerate(extents) for b in extents[i + 1:]
             if a[0] < b[2] and b[0] < a[2] and a[1] < b[3] and b[1] < a[3]]
    checks = {
        "every servo V+ is fed": fed() == ids,
        "each part in the main feed unpowers every servo": all(fed(p) == [] for p in series),
        "each channel part unpowers only its own servo": all(
            fed(k.format(i)) == [j for j in ids if j != i] for i in ids for k in per_channel),
        "each bank fuse and regulator unpowers only its own bank": all(
            fed(p) == [i for i in ids if i not in members] for b, members in banks.items() for p in (f"F{b}", f"U1{b}")),
        "every servo ground reaches the supply return": all(g(f"SERVO{i}.GND") == groups["PSU-"] for i in ids),
        "no fuse, switch or relay in the return": all(bare(f"SERVO{i}.GND") == bare("PSU-") for i in ids),
        "every servo data pin reaches the adapter": all(g(f"SERVO{i}.DATA") == groups["ADAPTER.DATA"] for i in ids),
        "supply, return, data and both USB sides are separate": len(set(groups.values())) == len(groups),
        "adapter V+ has no wire": not any(math.dist(pins["ADAPTER.V+"], t) < 6 for t in touched),
        "adapter ground reaches the return bar": g("ADAPTER.GND") == groups["PSU-"],
        "no unconnected pins": not loose,
        "no wire runs through a part": not crossing,
        "no two nets drawn on top of each other": not overlap,
        "text stays inside its box": not spill,
        "no text overlaps other text": not clash,
        "no text sits on a wire or part edge": not covered,
    }
    if "C1+" in pins:
        after = graph(pins, bars, wires, internal, ("S1",))
        checks["capacitor, bleed and LED sit after S1"] = all(
            after(f"{c}+") == after("S1b") != after("S1a") and g(f"{c}-") == groups["PSU-"] for c in ("C1", "R1", "LED"))
    return checks, {"clash": clash, "loose": loose, "crossing": crossing, "overlap": overlap, "spill": spill, "covered": covered}


# ---------------------------------------------------------------- files

def bench_table(b):
    s, c = b["servos"][STS], b["servos"][SCS]
    row = lambda label, key, fmt: f"| {label} | {fmt.format(s[key])} | {fmt.format(c[key])} |"
    return "\n".join([
        "| Two servos at 6.0 V, from the data sheets | STS3215-C001 | SCS0009 |", "| --- | ---: | ---: |",
        row("Idle", "two_idle_a", "{:.2f} A"),
        row("Moving, no load", "two_no_load_a", "{:.2f} A"),
        row("At rated load", "two_rated_a", "{:.1f} A"),
        row("Both stalled, +10 %", "two_stall_max_a", "{:.1f} A"),
        row("Stall pull, +10 %, 6.5 mm core radius", "stall_pull_flexor_n", "{:.0f} N"),
        row("Stall pull, +10 %, 3 mm core radius", "stall_pull_side_n", "{:.0f} N"),
        "",
        f"At the {TRIP['two_moving']} A trip a servo still sees about {b['servo_v_at_two_moving_trip']:.1f} V. After switch-off the bleed resistor "
        f"brings the bus under 0.5 V in about {b['bleed_to_half_volt_s']:.1f} s. The panel alone draws about {1000 * b['panel_idle_a']:.0f} mA.",
    ])


def rack_table(r):
    s, u, e = R["supply"], R["regulator"], R["efuse"]
    span = lambda v, d=1: f"{v[0]:.{d}f} to {v[-1]:.{d}f}"
    return "\n".join([
        "| Check | Worst case | Part rating |", "| --- | --- | --- |",
        f"| Ten servos at rated load | {r['all_rated_a']:.1f} A at 6 V | |",
        f"| Ten stalled with no trips, +10 % | {r['all_stalled_max_a_without_trips']:.0f} A at 6 V | why trips are needed |",
        f"| One channel trip, {e['rilm_kohm']} kΩ | {span(e['trip_a'], 2)} A | servo rated {D['servos'][STS]['rated_a']} A |",
        f"| Short burst let through | 2 × trip for {span(r['blanking_ms'], 0)} ms | set by {e['timer_nf']} nF |",
        f"| Bank, five channels at trip | {r['bank_at_trip_a']:.1f} A | {u['continuous_a']} A continuous, typical |",
        f"| Bank, five in a burst together | {r['bank_in_blanking_a']:.1f} A | {u['continuous_a']} A continuous, typical |",
        f"| Supply, ten channels at trip | {r['input_a_at_trip']:.1f} A, {r['input_w_at_trip']:.0f} W | {s['a']:.0f} A, {s['w']} W |",
        f"| Supply, ten in a burst together | {r['input_a_in_blanking']:.1f} A, {r['input_w_in_blanking']:.0f} W | {s['a']:.0f} A, {s['w']} W |",
        f"| Channel off, voltage too high | {span(r['overvoltage_off_v'])} V | servo maximum {D['servos'][STS]['v_max']} V |",
        f"| Channel off, voltage too low | {span(r['undervoltage_off_v'])} V | servo firmware trips at {D['servos'][STS]['firmware_low_v']:.0f} V |",
        f"| Regulator failed short | up to {s['cutoff_v'][1]} V in | channel switch rated {e['input_max_v']} V |",
    ])


def force_line(b, r):
    return (f"With an ideal motor driver, a servo held still on a {TRIP['one_moving']:.0f} A supply trip could still reach about "
            f"{100 * b['stall_share_possible_at_one_moving_trip']:.0f} % of stall torque. At the rack's highest channel trip it is about "
            f"{100 * r['stall_share_possible_at_trip']:.0f} %.")


def channel_rows():
    return [[str(i), n, f"J{i}", f"F{i}", f"{i}P", f"{i}N", f"{i}D", "bench" if i in B["channels"] else "rack"]
            for i, n in enumerate(NAMES, 1)]


def rounded(x):
    if isinstance(x, dict):
        return {k: rounded(v) for k, v in x.items()}
    if isinstance(x, list):
        return [rounded(v) for v in x]
    return round(x, 4) if isinstance(x, float) else x


def build():
    b, r = bench_numbers(), rack_numbers()
    files, checks = {}, {"numbers": number_checks(b, r)}
    for name, (draw, *spec) in DIAGRAMS.items():
        files[name] = draw()
        checks[name], detail = drawing_checks(files[name], *spec)
        for k, v in detail.items():
            if v:
                print(f"{name} {k}: {v}")
    files["report.json"] = json.dumps({"status": "design only: nothing built, bought or powered", "bench": rounded(b), "rack": rounded(r),
                                       "checks": checks}, indent=1, ensure_ascii=False) + "\n"
    text, counts = (HERE / "README.md").read_text(), []
    for tag, body in (("bench", bench_table(b)), ("rack", rack_table(r)), ("force", force_line(b, r))):
        text, count = re.subn(rf"(<!-- {tag} -->\n).*?(<!-- /{tag} -->)", lambda k, body=body: k[1] + body + "\n" + k[2], text, flags=re.S)
        counts.append(count)
    files["README.md"] = text
    checks["readme"] = {"each generated block is present once": counts == [1, 1, 1]}
    return files, checks


def main():
    files, checks = build()
    with open(HERE / "channels.csv", newline="") as fh:
        rows = list(csv.DictReader(fh))
    checks["files"] = {"channels.csv has the fixed names, IDs and labels": [
        [r[c] for c in CHANNEL_COLUMNS] for r in rows] == channel_rows()}
    for doc in ("README.md", "BRINGUP.md"):
        text = (HERE / doc).read_text()
        links = [k for k in re.findall(r"\]\((?!https?:|#)([^)#]+)", text) if not (HERE / k).exists()]
        checks["files"][f"{doc} local links exist"] = not links
    bringup = (HERE / "BRINGUP.md").read_text()
    wanted = [f"{TRIP['panel']} A", f"{TRIP['one_idle']} A", f"{TRIP['one_moving']:.1f} A", f"{TRIP['two_moving']} A",
              f"{B['supply_v']:.1f} V", f"{B['supply_cutoff_v']} V"]
    checks["files"]["BRINGUP.md uses the supply settings in design.json"] = all(k in bringup for k in wanted)
    checks["files"]["no home folder paths"] = not any(
        re.search(r"/(Users|home)/\w", p.read_text()) for p in HERE.iterdir() if p.suffix in {".md", ".json", ".csv", ".svg", ".py"})
    if "--check" in sys.argv:
        for name, text in files.items():
            checks["files"][f"{name} matches a fresh build"] = (HERE / name).read_text() == text
    else:
        for name, text in files.items():
            (HERE / name).write_text(text)
    bad = [f"{group}: {k}" for group, c in checks.items() for k, ok in c.items() if not ok]
    total = sum(len(c) for c in checks.values())
    print(f"{total - len(bad)}/{total} checks pass")
    for b in bad:
        print("FAIL", b)
    return bool(bad)


if __name__ == "__main__":
    sys.exit(main())
