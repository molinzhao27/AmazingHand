"""Build and check the hand's low-voltage electrical pack. Talks to no hardware.

    python electrical.py          rewrite wiring_*.svg, report.json and the README number table
    python electrical.py --check  recompute everything, compare with the files on disk

The checker reads the SVG files back and traces the drawn wires, so a diagram
that merely looks right but is not connected right fails.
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
NAMES = D["channels"]
RACK, MICRO = "STS3215-C001", "SCS0009"
DIAGRAMS = {
    "wiring_rack.svg": (RACK, list(range(1, 11))),
    "wiring_finger.svg": (MICRO, [1, 6]),
}
CHANNEL_COLUMNS = ["id", "name", "header", "fuse", "wire_plus", "wire_return", "wire_data"]


# ---------------------------------------------------------------- numbers

def ohm_per_m(awg):
    """Copper resistance from the AWG diameter, with 3 % for stranding."""
    d = 0.127e-3 * 92 ** ((36 - awg) / 39)
    rho = 1.724e-8 * (1 + 0.00393 * (D["ambient_copper_c"] - 20))
    return 1.03 * rho / (math.pi * d * d / 4)


def loop_ohm(run):
    r = D["runs"][run]
    return 2 * r["one_way_m"] * ohm_per_m(r["awg"]) + r["extra_ohm"]


def numbers():
    s, reg, lim = D["supply"], D["regulator"], D["limits"]
    out = {}
    # Worst case: supply at its low tolerance, regulator at its high tolerance.
    main = loop_ohm("inlet to regulator") + D["fuse_ohm"]["7.5"]
    v_in = s["v"] * (1 - s["tolerance"]) - s["a"] * main
    v_hi, v_lo = (reg["v"] * (1 + k * reg["tolerance"]) for k in (1, -1))
    out["regulator_input_v_at_6a"] = v_in
    out["regulator_headroom_v"] = v_in - v_hi - reg["dropout_v_at_6a"]
    out["available_a_at_6v"] = s["a"] * v_in * reg["efficiency_assumed"] / v_hi
    out["bus_v_range"] = [v_lo, v_hi]
    out["input_a_sustained"] = lim["sustained_bus_a"] * v_hi / (reg["efficiency_assumed"] * v_in)
    out["regulator_failed_short_v"] = s["v"] * (1 + s["tolerance"])
    out["supply_overload_a"] = [s["a"] * p / 100 for p in s["overload_pct"]]
    out["loads"] = {}
    for name, m in D["servos"].items():
        n = 10 if name == RACK else 2
        stall = m["stall_a"] * (1 + m["tolerance"])
        cap = lim["torque_cap"] / 1000
        path = loop_ohm("fuse block to landing strip") + loop_ohm("servo lead") + D["fuse_ohm"]["2"]
        shared = loop_ohm("regulator to fuse block")
        peak = min(reg["v"] / m["winding_ohm"], 10.0)
        i2t = 8.0  # A²s, 2 A blade fuse
        rated_in = n * m["rated_a"] * v_hi / (reg["efficiency_assumed"] * v_in)
        out["loads"][name] = {
            "servos": n,
            "idle_a": n * m["idle_a"],
            "free_running_a": n * m["no_load_a"],
            "rated_a": n * m["rated_a"],
            "all_stalled_at_cap_a": n * stall * cap,
            "all_stalled_uncapped_a": n * m["stall_a"],
            "one_uncapped_stall_plus_rest_rated_a": stall + (n - 1) * m["rated_a"],
            "supply_loading_at_rated": rated_in / s["a"],
            "torque_at_cap_kgcm": m["stall_kgcm"] * cap,
            "tendon_n_at_cap": m["stall_kgcm"] * cap * 0.0980665 / (D["tendon"]["drum_radius_mm"] / 1000),
            "tendon_n_uncapped": m["stall_kgcm"] * 0.0980665 / (D["tendon"]["drum_radius_mm"] / 1000),
            "channel_drop_at_stall_v": stall * path,
            "servo_v_at_stall": v_lo - lim["bus_a"] * shared - stall * path,
            "winding_limited_peak_a": peak,
            "fuse_ride_through_ms_at_peak": 1000 * i2t / peak ** 2,
            "tendon_mm_per_count": math.radians(m["deg_per_count"]) * D["tendon"]["drum_radius_mm"],
        }
    c, r = D["bulk_uf"] * 1e-6, D["led_ohm"]
    out["bus_below_1v_after_s"] = r * c * math.log(v_hi)
    out["data_backfeed_ma"] = 1000 * 3.3 / D["bus_pullup_ohm"]
    return out


def number_checks(n):
    lim, wires = D["limits"], D["conductor_limit_a"]
    rack, micro = n["loads"][RACK], n["loads"][MICRO]
    fuse = D["channel_fuse_a"]
    checks = {
        "bus limit fits what the supply can feed": lim["bus_a"] <= n["available_a_at_6v"],
        "bus limit fits the regulator": lim["bus_a"] <= D["regulator"]["continuous_a"],
        "regulator keeps headroom at 6 A in": n["regulator_headroom_v"] > 0.2,
        "bus stays inside every servo's range": all(
            m["v_min"] < n["bus_v_range"][0] and n["bus_v_range"][1] < m["v_max"] for m in D["servos"].values()),
        "all ten stalled at the torque cap fit the bus": rack["all_stalled_at_cap_a"] <= lim["bus_a"],
        "all ten at rated load fit the bus limit": rack["rated_a"] <= lim["bus_a"],
        "sustained limit loads the supply 80 % at most": n["input_a_sustained"] <= lim["input_loading"] * D["supply"]["a"],
        "sustained limit loads the main fuse 75 % at most": n["input_a_sustained"]
        <= lim["fuse_loading"] * D["main_fuse_a"],
        "torque cap is close to rated torque": rack["torque_at_cap_kgcm"] <= 1.05 * D["servos"][RACK]["rated_kgcm"],
        "torque cap still clears the simulated tendon cap": rack["tendon_n_at_cap"] > D["tendon"]["sim_tension_cap_n"],
        "main fuse protects 16 AWG": D["main_fuse_a"] <= wires["16 AWG"],
        "channel fuse protects the thinnest expected servo lead": fuse <= wires["26 AWG in 5264 contact"],
        "channel fuse protects the 22 AWG run": fuse <= wires["22 AWG in 5264 contact"],
        "rated servo current under 75 % of the channel fuse": all(
            m["rated_a"] <= lim["fuse_loading"] * fuse for m in D["servos"].values()),
        "short stall does not clear the channel fuse (110 % holds 100 h)": all(
            m["stall_a"] * (1 + m["tolerance"]) <= 1.1 * fuse + 1e-9 for m in D["servos"].values()),
        "weakest supply trip opens a channel fuse (over 200 %)": n["supply_overload_a"][0] > 2 * fuse,
        "servo stays above 4.8 V at full stall": min(rack["servo_v_at_stall"], micro["servo_v_at_stall"])
        > lim["undervoltage_v"],
        "a shorted regulator stays below the supply's 10.2 V trip ceiling": n["regulator_failed_short_v"]
        < D["supply"]["ovp_v"][1],
    }
    return checks


# ---------------------------------------------------------------- diagram

COLOR = {"SRC+": "#c2410c", "IN+": "#c2410c", "SW+": "#c2410c", "6V+": "#b91c1c", "RET": "#111827",
         "DATA": "#1d4ed8", "USB_HOST": "#7c3aed", "USB_ISO": "#7c3aed"}
W, H = 1700, 1180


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


def diagram(model, ids):
    m, s = D["servos"][model], Sheet()
    rack = model == RACK
    title = ("Desk rack: ten STS3215-C001 at 6.0 V" if rack
             else "One-finger option: two SCS0009 at 6.0 V, index only")
    s.text(40, 46, title, 26, "start", 700)
    s.text(40, 74, "Low voltage only. The mains side stays inside the sealed, certified desktop supply.", 16, "start",
           fill="#475569")

    # Source chain, + on y=160, return on y=260
    s.box("PSU", 40, 120, 220, 180, ["PS1 desktop supply", D["supply"]["part"], "7.5 V, 6 A", "output floats from earth"],
          top=70)
    s.box("J0", 330, 120, 90, 180, ["J0", "XT30", "keyed"], top=80)
    s.box("F0", 480, 135, 90, 50, ["F0: 7.5 A"], fill="#fef3c7", top=31)
    s.box("S1", 630, 125, 110, 70, ["S1  STOP", "20 A DC"], fill="#fee2e2", top=30)
    s.box("REG", 810, 120, 190, 180, ["U1 regulator", D["regulator"]["part"], "6.0 V out"], top=75)
    s.box("C1", 1060, 185, 100, 50, ["C1", "1000 µF 16 V"], top=20, size=13)
    s.box("LED", 1200, 185, 100, 50, ["LED + 470 Ω", "on = live"], top=20, size=13)
    plus = [("PSU+", 260), ("J0+a", 330), ("J0+b", 420), ("F0a", 480), ("F0b", 570), ("S1a", 630), ("S1b", 740),
            ("REG_IN", 810), ("REG_OUT", 1000)]
    for name, x in plus:
        s.pin(name, x, 160, "#fecaca")
    for name, x in [("PSU-", 260), ("J0-a", 330), ("J0-b", 420), ("REG_GND_IN", 810), ("REG_GND_OUT", 1000)]:
        s.pin(name, x, 260, "#d1d5db")
    for name, x in (("C1", 1110), ("LED", 1250)):
        s.pin(f"{name}+", x, 185, "#fecaca")
        s.pin(f"{name}-", x, 235, "#d1d5db")
        s.wire("6V+", [(x, 160), (x, 185)])
        s.wire("RET", [(x, 235), (x, 260)])
        s.joint("6V+", x, 160)
        s.joint("RET", x, 260)
    s.wire("SRC+", [(260, 160), (330, 160)], 5)
    s.wire("SRC+", [(420, 160), (480, 160)], 5)
    s.wire("IN+", [(570, 160), (630, 160)], 5)
    s.wire("SW+", [(740, 160), (810, 160)], 5)
    s.wire("RET", [(260, 260), (330, 260)], 5)
    s.wire("RET", [(420, 260), (810, 260)], 5)
    s.wire("6V+", [(1000, 160), (1400, 160), (1400, 420)], 5)
    s.wire("RET", [(1000, 260), (1660, 260), (1660, 788)], 5)
    s.text(615, 284, "16 AWG return, never switched or fused", 14, fill="#475569")
    s.text(1410, 330, "16 AWG", 14, "start", fill="#475569")
    s.text(1650, 640, "16 AWG", 14, "end", fill="#475569")

    for x in (295, 1030):
        s.text(x, 150, "+", 18, weight=700)
        s.text(x, 250, "\u2212", 18, weight=700)

    s.box("BENCH", 40, 325, 380, 66, ["First power-up: lab supply, not PS1",
                                      "7.5 V, current limit 0.3 A rising to 3 A, OVP 8.0 V"],
          fill="#ecfdf5", stroke="#047857", dash=True, top=28, size=14)
    s.text(500, 352, "J0 takes one plug, so only one source can be connected.", 14, "start", fill="#047857")
    s.text(1330, 60, "Colours", 15, "start", 700)
    for i, (net, label) in enumerate([("SRC+", "7.5 V feed"), ("6V+", "6.0 V servo bus"), ("RET", "return"),
                                      ("DATA", "servo data"), ("USB_HOST", "USB")]):
        x, y = 1330 + (i % 2) * 180, 82 + (i // 2) * 22
        s.texts.append(f'<line x1="{x}" y1="{y - 5}" x2="{x + 30}" y2="{y - 5}" stroke="{COLOR[net]}" stroke-width="5"/>')
        s.text(x + 38, y, label, 14, "start")

    # Distribution
    x0, step = 80, 152
    s.bar("BUS+", x0, 420, 1500, 16, "6V+")
    s.bar("BUS-", 140, 780, 1530, 16, "RET")
    s.text(500, 408, "+6.0 V bar of a 12-way blade fuse block", 14, fill="#475569")
    s.text(860, 816, "Return bar of the same fuse block: single common point", 14, fill="#475569")
    amps = f"{D['channel_fuse_a']:g} A"
    left = []
    for i in ids:
        cx = x0 + 71 + (i - 1) * step
        s.box(f"F{i}", cx - 42, 464, 84, 44, [f"F{i}: {amps}"], fill="#fef3c7", top=28)
        s.box(f"SERVO{i}", cx - 66, 590, 132, 112, [f"ID {i}", NAMES[i - 1], model, f"plug J{i}"], fill="#eff6ff", top=34,
              size=14)
        s.pin(f"F{i}a", cx, 464, "#fecaca")
        s.pin(f"F{i}b", cx, 508, "#fecaca")
        s.pin(f"SERVO{i}.V+", cx, 590, "#fecaca")
        s.pin(f"SERVO{i}.DATA", cx - 34, 702, "#bfdbfe")
        s.pin(f"SERVO{i}.GND", cx + 34, 702, "#d1d5db")
        s.wire("6V+", [(cx, 436), (cx, 464)])
        s.wire("6V+", [(cx, 508), (cx, 590)])
        s.wire("DATA", [(cx - 34, 702), (cx - 34, 745)])
        s.joint("DATA", cx - 34, 745)
        s.wire("RET", [(cx + 34, 702), (cx + 34, 780)])
        s.text(cx + 8, 552, f"{i}P", 14, "start", fill="#b91c1c")
        s.text(cx + 41, 766, f"{i}N", 14, "start")
        s.text(cx - 40, 726, f"{i}D", 14, "end", fill="#1d4ed8")
        left.append(cx - 34)
    s.text(860, 836, "Every P and N wire: 22 AWG, one twisted pair per servo", 14, fill="#475569")

    # Data side
    s.wire("DATA", [(max(left), 745), (100, 745), (100, 880)])
    s.box("ADAPTER", 60, 880, 330, 150, ["A1 Bus Servo Adapter (A)", "jumper B (USB)", "DC jack and screw terminal: EMPTY"],
          top=62)
    s.pin("ADAPTER.DATA", 100, 880, "#bfdbfe")
    s.pin("ADAPTER.V+", 200, 880, "#ffffff")
    s.pin("ADAPTER.GND", 300, 880, "#d1d5db")
    s.wire("RET", [(300, 880), (300, 796)])
    s.text(200, 868, "V+ : no wire", 14, weight=700, fill="#b91c1c")
    s.text(100, 905, "DATA", 13)
    s.text(300, 905, "GND", 13)
    s.box("ISO", 500, 900, 200, 110, ["U2 USB isolator", "100 mA side feeds A1", "breaks the USB ground"], fill="#f5f3ff",
          top=40, size=14)
    s.box("HOST", 810, 900, 180, 110, ["Computer", "separate USB port", "from the arm"], fill="#f5f3ff", top=40, size=14)
    s.pin("ADAPTER.USB", 390, 955, "#ddd6fe")
    s.pin("ISO.HAND", 500, 955, "#ddd6fe")
    s.pin("ISO.HOST", 700, 955, "#ddd6fe")
    s.pin("HOST.USB", 810, 955, "#ddd6fe")
    s.wire("USB_ISO", [(390, 955), (500, 955)])
    s.wire("USB_HOST", [(700, 955), (810, 955)])
    s.box("ARM", 1120, 860, 540, 170,
          ["Talon arm: no connection of any kind", "Its own supply, servo bus and USB adapter",
           "DANGER: arm servos use the same 5264-3P plug", "at 9 to 12.6 V. A mix-up can destroy hand servos.",
           "Tag every hand plug HAND 6 V."], fill="#fff1f2", stroke="#be123c", dash=True, top=36)
    notes = [
        f"S1 is the stop. Closing a program or unplugging USB leaves the servos holding their last goal. "
        "S1 removes power but a geared servo may not let go.",
        "Servo plug order is GND, V+, DATA. The adapter drawing numbers the same three pins from the other end, "
        "so check each contact with a meter.",
        f"Per servo at 6 V: {m['stall_a']:g} A stall, {m['rated_a']:g} A rated. Bus limit {D['limits']['bus_a']:g} A, {D['limits']['sustained_bus_a']:g} A sustained. "
        f"Write Max Torque = {D['limits']['torque_cap']} before any load.",
        ("Never put an SCS0009 on this bus: same plug, different register map." if rack
         else "Unplug all rack servos first: same plug, different register map. F2 to F5 and F7 to F10 stay out."),
    ]
    for i, note in enumerate(notes):
        s.text(60, 1072 + i * 26, f"{i + 1}. {note}", 16, "start")
    return s.svg(title, "Supply, stop, regulator, fused distribution, return and isolated data wiring")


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


def drawing_checks(svg, ids):
    pins, bars, boxes, wires, texts = read(svg)
    chain = [("J0", "J0+a", "J0+b"), ("J0-", "J0-a", "J0-b"), ("F0", "F0a", "F0b"), ("S1", "S1a", "S1b"),
             ("REG", "REG_IN", "REG_OUT"), ("REG-", "REG_GND_IN", "REG_GND_OUT")]
    internal = chain + [(f"F{i}", f"F{i}a", f"F{i}b") for i in ids]
    fed = lambda cut=(): [i for i in ids if (g := graph(pins, bars, wires, internal, cut))("PSU+")
                          == g(f"SERVO{i}.V+")]
    g = graph(pins, bars, wires, internal)
    groups = {n: g(n) for n in ("PSU+", "PSU-", "ADAPTER.DATA", "ADAPTER.USB", "HOST.USB", "ADAPTER.V+")}
    touched = [p for net, pts in wires for p in (pts[0], pts[-1])]
    loose = [p for p in pins if p != "ADAPTER.V+" and not any(math.dist(pins[p], t) < 1 for t in touched)]

    crossing = []
    for net, pts in wires:
        for a, b in segments(pts):
            for name, (x, y, w, h) in boxes.items():
                if (max(a[0], b[0]) > x + 1 and min(a[0], b[0]) < x + w - 1
                        and max(a[1], b[1]) > y + 1 and min(a[1], b[1]) < y + h - 1):
                    crossing.append((net, name))
    overlap = []
    flat = [(net, a, b) for net, pts in wires for a, b in segments(pts)]
    for i, (n1, a, b) in enumerate(flat):
        for n2, c, d in flat[i + 1:]:
            for k in (0, 1):
                if n1 != n2 and a[k] == b[k] == c[k] == d[k]:
                    o = 1 - k
                    if min(max(a[o], b[o]), max(c[o], d[o])) - max(min(a[o], b[o]), min(c[o], d[o])) > 1:
                        overlap.append((n1, n2))
    spill, extents = [], []
    for (x, y, size), anchor, weight, text in texts:
        w = len(text) * size * (0.58 if weight == "700" else 0.53)
        left = {"start": x, "middle": x - w / 2, "end": x - w}[anchor]
        inside = [b for b in boxes.values() if b[0] <= x <= b[0] + b[2] and b[1] <= y <= b[1] + b[3]]
        lo, hi = (inside[0][0], inside[0][0] + inside[0][2]) if inside else (0, W)
        if left < lo or left + w > hi or y > H - 8:
            spill.append(text)
        extents.append((left, y - 0.75 * size, left + w, y + 0.2 * size, text))
    clash = [(a[4], b[4]) for i, a in enumerate(extents) for b in extents[i + 1:]
             if a[0] < b[2] and b[0] < a[2] and a[1] < b[3] and b[1] < a[3]]
    return {
        "every servo V+ is fed": fed() == ids,
        "pulling F0 unpowers every servo": fed(("F0",)) == [],
        "opening S1 unpowers every servo": fed(("S1",)) == [],
        "each channel fuse unpowers only its own servo": all(
            fed((f"F{i}",)) == [j for j in ids if j != i] for i in ids),
        "every servo ground reaches the supply return": all(g(f"SERVO{i}.GND") == groups["PSU-"] for i in ids),
        "no fuse or switch in the return": all(
            graph(pins, bars, wires, internal, cut=[f"F{k}" for k in range(11)] + ["S1"])(f"SERVO{i}.GND")
            == graph(pins, bars, wires, internal, cut=[f"F{k}" for k in range(11)] + ["S1"])("PSU-") for i in ids),
        "every servo data pin reaches the adapter": all(g(f"SERVO{i}.DATA") == groups["ADAPTER.DATA"] for i in ids),
        "supply, return, data and both USB sides are separate": len(set(groups.values())) == len(groups),
        "adapter V+ has no wire": not any(math.dist(pins["ADAPTER.V+"], t) < 6 for t in touched),
        "adapter ground reaches the return bar": g("ADAPTER.GND") == groups["PSU-"],
        "capacitor and LED sit on the switched 6 V bus": all(
            g(f"{c}+") == g("REG_OUT") and g(f"{c}-") == groups["PSU-"] for c in ("C1", "LED")),
        "no unconnected pins": not loose,
        "no wire runs through a part": not crossing,
        "no two nets drawn on top of each other": not overlap,
        "text stays inside its box": not spill,
        "no text overlaps other text": not clash,
    }, {"clash": clash, "loose": loose, "crossing": crossing, "overlap": overlap, "spill": spill}


# ---------------------------------------------------------------- files

def table(n):
    r, f = n["loads"][RACK], n["loads"][MICRO]
    row = lambda label, key, fmt: f"| {label} | {fmt.format(r[key])} | {fmt.format(f[key])} |"
    return "\n".join([
        "| At 6.0 V | Rack, 10 × STS3215-C001 | Finger, 2 × SCS0009 |", "| --- | --- | --- |",
        row("Idle", "idle_a", "{:.2f} A"),
        row("All moving, no load", "free_running_a", "{:.1f} A"),
        row("All at rated load", "rated_a", "{:.1f} A"),
        row("All stalled at Max Torque 250 (upper bound)", "all_stalled_at_cap_a", "{:.1f} A"),
        row("All stalled, no cap", "all_stalled_uncapped_a", "{:.0f} A"),
        row("Torque at the cap (estimate)", "torque_at_cap_kgcm", "{:.1f} kg·cm"),
        row("Tendon pull at the cap, 10 mm drum radius", "tendon_n_at_cap", "{:.0f} N"),
        row("Tendon pull at full stall", "tendon_n_uncapped", "{:.0f} N"),
        row("Voltage lost, fuse block to servo, at full stall", "channel_drop_at_stall_v", "{:.2f} V"),
        row("Lowest servo voltage at full stall", "servo_v_at_stall", "{:.2f} V"),
        row("Tendon travel per position step, 10 mm drum radius", "tendon_mm_per_count", "{:.3f} mm"),
        "",
        f"The supply can feed about {n['available_a_at_6v']:.1f} A at 6 V in the worst case, so the bus limit is "
        f"{D['limits']['bus_a']:.0f} A short term and {D['limits']['sustained_bus_a']:.1f} A sustained. The regulator keeps {n['regulator_headroom_v']:.2f} V of spare headroom with "
        f"the supply 5 % low. With S1 open and all servo plugs out, the bus falls below 1 V in about "
        f"{n['bus_below_1v_after_s']:.1f} s.",
    ])


def channel_rows():
    return [[str(i), n, f"J{i}", f"F{i}", f"{i}P", f"{i}N", f"{i}D"] for i, n in enumerate(NAMES, 1)]


def rounded(x):
    if isinstance(x, dict):
        return {k: rounded(v) for k, v in x.items()}
    if isinstance(x, list):
        return [rounded(v) for v in x]
    return round(x, 4) if isinstance(x, float) else x


def build():
    n = numbers()
    files = {name: diagram(*spec) for name, spec in DIAGRAMS.items()}
    checks = {"numbers": number_checks(n)}
    for name, (_, ids) in DIAGRAMS.items():
        checks[name], detail = drawing_checks(files[name], ids)
        for k, v in detail.items():
            if v:
                print(f"{name} {k}: {v}")
    files["report.json"] = json.dumps({"numbers": rounded(n), "checks": checks}, indent=1, ensure_ascii=False) + "\n"
    readme = HERE / "README.md"
    if readme.exists():
        text, count = re.subn(r"(<!-- numbers -->\n).*?(<!-- /numbers -->)",
                              lambda k: k[1] + table(n) + "\n" + k[2], readme.read_text(), flags=re.S)
        files["README.md"] = text
        checks["readme"] = {"number table is present once": count == 1 and text.count(table(n)) == 1}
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
