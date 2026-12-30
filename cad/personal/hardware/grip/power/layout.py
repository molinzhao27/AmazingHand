"""Lead routes, board layout and mounting checks against the current rack and bench. Millimetres, rack frame.

Needs only the standard library. power.py uses it and writes layout.svg, leads.csv and drill.csv.
"""

import csv
import json
from math import hypot
from pathlib import Path

HERE = Path(__file__).resolve().parent
D = json.loads((HERE / "design.json").read_text(encoding="utf-8"))
RACK = json.loads((HERE.parent / "rack/rack.json").read_text(encoding="utf-8"))
W, B, P = D["wiring"], D["board"], D["panel"]
LANES = {q["channel"]: q for q in RACK["lanes"]}
SLACK, SLED_TOP = RACK["sled"]["slack_travel"], RACK["heights"]["sled_top_z"]
SLED_REAR = RACK["sled"]["y_run"][0]


def rows(path):
    with (HERE.parent / path).open(encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def world(x, y):
    return x + B["origin_xy"][0], y + B["origin_xy"][1]


def header(lane):
    """Middle pin of P1 to P10 along the front edge, in lane order."""
    return world(B["header_x0"] + B["header_pitch"] * (lane - 1), B["header_y"])


def path(channel, side):
    """Lead from the case front to its board header, sled fully forward, which is the longest state."""
    q = LANES[channel]
    m, (sx, sy) = q["servo"], q["shaft_xy"]
    s = RACK["servo_assumed"]["large" if m == "MG996R" else "small"]
    x, rear = sx + s["body_w"] / 2 + W["lead_beside_case_mm"], sy + W["cradle_rear_mm"][m]
    front = sy + s["shaft_to_front"]
    (tx, ty), (ax, ay) = W["sled_ties"][side], W["base_ties"][side]
    hx, hy = header(q["lane"])
    on_sled = W["wrap_front_mm"] + (front - rear) + abs(rear - ty) + abs(x - tx)
    loop = hypot(tx - ax, ty + SLACK - ay, SLED_TOP) + W["service_mm"]
    fixed = abs(hx - ax) + abs(hy - ay) + W["header_rise_mm"]
    pts = [(x, front), (x, rear), (x, rear), (tx, ty), (ax, ay), (hx, hy)]
    return {"on_sled": on_sled, "loop": loop, "fixed": fixed, "need": on_sled + loop + fixed, "side": side, "points": pts}


def route(channel):
    return min((path(channel, s) for s in W["sled_ties"]), key=lambda r: r["need"])


def tail(channel, lead_mm):
    """Extra three-wire tail. Its joint sits on the sled, past the tie, never in the moving loop."""
    r = route(channel)
    if lead_mm >= r["need"]:
        return 0
    n = max(r["need"] - lead_mm, r["fixed"] + r["loop"] + W["joint_past_tie_mm"])
    return int(-(-n // 10) * 10)


def leads():
    out = []
    for c, q in sorted(LANES.items(), key=lambda i: i[1]["lane"]):
        r, s = route(c), D["servo"][q["servo"]]
        row = {"plug": f"P{q['lane']}", "channel": c, "servo": q["servo"], "sled_tie": r["side"], "need_mm": round(r["need"]),
               "planned_stock_mm": s["lead_plan_mm"], "tail_mm": tail(c, s["lead_plan_mm"])}
        row.update({f"tail_if_{n}": tail(c, n) for n in (175, 250, 300, 320)})
        out.append(row)
    return out


def run(a, b, rise=0.0):
    return abs(a[0] - b[0]) + abs(a[1] - b[1]) + rise


def centre(part):
    x, y, w, h = B["parts"][part]["box"]
    return x + w / 2, y + h / 2


def on_board(a, b):
    return 10 * round((1.15 * run(a, b) + 10) / 10)


def control_run(xy, z, part):
    t = W["base_ties"]["controls"]
    n = run(xy, t, z) + run(t, world(*centre(part)), B["spacer_mm"]) + W["harness_slack_mm"]
    return int(-(-n // 10) * 10)


def tie_holes():
    s = W["tie_hole_pitch_mm"] / 2
    return [(f"tie {n}", x + d, y) for n, (x, y) in W["base_ties"].items() for d in (-s, s)]


def panel_screws():
    c = P["column"] / 2 + 1
    return [(x, y) for x in (P["x"][0] + c, P["x"][1] - c) for y in (P["y"][0] + c, P["y"][1] - c)]


def drill():
    """Extra holes in the wood base. The rack and bench holes stay as they are."""
    bx, by = -200.0, -220.0
    out = [("board spacer", *world(x, y), B["pilot_d_mm"], "pilot 10 deep from above, M3x16") for x, y in B["hole_xy"]]
    out += [(n, x, y, W["tie_hole_d_mm"], "through, for a 2.5 mm cable tie") for n, x, y in tie_holes()]
    out += [("control panel", x, y, 4.5, "through, countersink below, 4x30 wood screw") for x, y in panel_screws()]
    return [{"use": u, "rack_x_mm": x, "rack_y_mm": y, "from_left_edge_mm": x - bx, "from_motor_edge_mm": y - by, "diameter_mm": d, "note": n}
            for u, x, y, d, n in out]


def apart(a, b, gap=0.0):
    return a[0] + a[2] + gap <= b[0] or b[0] + b[2] + gap <= a[0] or a[1] + a[3] + gap <= b[1] or b[1] + b[3] + gap <= a[1]


def disc(x, y, d):
    return [x - d / 2, y - d / 2, d, d]


def checks():
    w, h = B["size_mm"]
    parts = {k: v["box"] for k, v in B["parts"].items()}
    small = 2.54
    parts.update({f"P{i}": [B["header_x0"] + B["header_pitch"] * (i - 1) - 1.5 * small, B["header_y"] - small / 2, 3 * small, small] for i in range(1, 11)})
    heads = {f"hole {i}": disc(x, y, B["screw_head_mm"]) for i, (x, y) in enumerate(B["hole_xy"])}
    everything = list({**parts, **heads}.values())
    pw = RACK["power_board"]
    x0, y0 = B["origin_xy"]
    old = [(float(r["rack_x_mm"]), float(r["rack_y_mm"]), 8.0 if float(r["diameter_mm"]) < 5 else float(r["diameter_mm"])) for r in rows("rack/drill.csv") if r["board"] == "base"]
    bench = rows("bench_fit/holes.csv")
    shift = json.loads((HERE.parent / "bench_fit/interface.json").read_text(encoding="utf-8"))["hand_from_rack_mm"]
    old += [(float(r["hand_x"]) - shift[0], float(r["hand_y"]) - shift[1], 9.0) for r in bench if r["board"] == "base" and r["use"].startswith("screw")]
    new = [(q["rack_x_mm"], q["rack_y_mm"], 9.0 if q["diameter_mm"] == 4.5 else q["diameter_mm"]) for q in drill()]
    blocks = [[float(r["hand_x0"]) - shift[0], float(r["hand_y0"]) - shift[1], float(r["size_x"]), float(r["size_y"])] for r in rows("bench_fit/blocks.csv")]
    from_below = [q for q in drill() if q["diameter_mm"] > 3]
    board = [x0, y0, w, h]
    panel = [P["x"][0], P["y"][0], P["x"][1] - P["x"][0], P["y"][1] - P["y"][0]]
    base = [-200.0, -220.0]
    s1, s2, j0 = P["S1"], P["S2"], P["J0"]
    bodies = [disc(*s1["xy"], 2 * s1["body_r"]), disc(*s2["xy"], 2 * s2["body_r"]), [j0["x"] - j0["body_r"], P["y"][0], 2 * j0["body_r"], j0["depth"]],
              *[disc(x, y, P["column"]) for x, y in panel_screws()]]
    ties = {tuple(float(v) for v in (r["rack_x_mm"], r["rack_y_mm"])) for r in rows("rack/drill.csv") if r["use"] == "lead tie"}
    s = W["tie_hole_pitch_mm"] / 2
    top = B["spacer_mm"] + B["thickness_mm"] + max(v["h"] for v in B["parts"].values())
    return {
        "board parts and screw heads do not overlap": all(apart(a, b) for i, a in enumerate(everything) for b in everything[:i]),
        "board parts stay on the board": all(a[0] >= 0 and a[1] >= 0 and a[0] + a[2] <= w and a[1] + a[3] <= h for a in everything),
        "board and its parts fit the rack's reserved space": pw["x"][0] <= x0 and x0 + w <= pw["x"][1] and pw["y"][0] <= y0 and y0 + h <= pw["y"][1] and top <= pw["z"][1],
        "sled ties are the rack's own holes": all((x + d, y) in ties for x, y in W["sled_ties"].values() for d in (-s, s)),
        "loop ties sit between the sled and the board": all(y0 + h + 2 < W["base_ties"][k][1] < SLED_REAR - 2 for k in W["sled_ties"]),
        "new base holes miss every old hole and each other": all(hypot(a[0] - b[0], a[1] - b[1]) > (a[2] + b[2]) / 2 + 2 for i, a in enumerate(new) for b in old + new[:i]),
        "ties and panel screws can be reached between the blocks": all(apart(disc(q["rack_x_mm"], q["rack_y_mm"], 9.0 if q["diameter_mm"] == 4.5 else q["diameter_mm"]), b) for q in from_below for b in blocks),
        "control panel misses board and sled and stays on the base": apart(panel, board, 20) and P["y"][1] < SLED_REAR - 5 and P["x"][1] <= 200,
        "switch and jack bodies fit under the panel": all(apart(a, b, 0.5) for i, a in enumerate(bodies) for b in bodies[:i]) and max(s1["depth"], s2["depth"]) <= P["h"] - P["t"],
        "wood is not pierced past the base edge": all(base[0] + 5 <= q["rack_x_mm"] <= 195 and base[1] + 5 <= q["rack_y_mm"] for q in drill()),
    }


# ---- drawing
def svg():
    o = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1280 1420" font-family="Helvetica,Arial,sans-serif" font-size="13" fill="#111827">', '<rect width="1280" height="1420" fill="#fff"/>']

    def text(x, y, s, size=12, weight=400, anchor="start", fill="#111827"):
        o.append(f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" font-weight="{weight}" text-anchor="{anchor}" fill="{fill}">{s}</text>')

    def rect(x, y, w, h, fill="#fff", stroke="#111827", sw=1.2, extra=""):
        o.append(f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}" {extra}/>')

    def circle(x, y, r, fill="#fff", stroke="#111827"):
        o.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="{r:.1f}" fill="{fill}" stroke="{stroke}"/>')

    text(30, 34, "Where the wires and the board go", 20, 700)
    text(30, 55, "Seen from above, motor end at the bottom. Design only, not built. All ten leads are drawn with the sled in RUN.", 13)
    k = 3.0

    def at(x, y):
        return 40 + (x + 200) * k, 90 + (5 - y) * k

    def area(x0, x1, y0, y1, **a):
        rect(*at(x0, y1), (x1 - x0) * k, (y1 - y0) * k, **a)

    area(-200, 200, -220, 5, fill="#f7f1e5", stroke="#a8977a")
    area(-188, 188, SLED_REAR, -1, fill="#ece2cc", stroke="#a8977a")
    text(*at(-185, -8), "sled, slides 40 mm away from the board", 12)
    for c, q in LANES.items():
        s = RACK["servo_assumed"]["large" if q["servo"] == "MG996R" else "small"]
        (x, y), rear = q["shaft_xy"], W["cradle_rear_mm"][q["servo"]]
        front = 26.0 if q["servo"] == "MG996R" else 20.0
        half = 17.75 if q["servo"] == "MG996R" else 14.5
        area(x - half, x + half, y + rear, y + front, fill="#dbe4ee", stroke="#64748b")
        text(at(x, 0)[0], at(0, y + 4)[1], q["lane"], 16, 700, "middle")
        text(at(x, 0)[0], at(0, y + 14)[1], c.replace("_", " "), 10, 400, "middle")
    px, py = RACK["sled"]["pin_xy_run"]
    circle(*at(px, py), 6 * k, "#fecaca", "#b91c1c")
    text(at(px, 0)[0], at(0, py)[1] + 4, "pin", 11, 400, "middle")
    x0, y0 = B["origin_xy"]
    w, h = B["size_mm"]
    area(x0, x0 + w, y0, y0 + h, fill="#e3f1e6", stroke="#166534")
    text(at(0, 0)[0], at(0, -172)[1], "power board, 120 x 80 mm", 15, 700, "middle", "#166534")
    area(*P["x"], *P["y"], fill="#fff7d6", stroke="#a16207")
    for n, col in (("S1", "#dc2626"), ("S2", "#16a34a")):
        circle(*at(*P[n]["xy"]), P[n]["body_r"] * k, col, "#111827")
        text(at(P[n]["xy"][0], 0)[0], at(0, P[n]["xy"][1])[1] + 4, {"S1": "STOP", "S2": "START"}[n], 13 if n == "S1" else 9, 700, "middle", "#fff")
    area(P["J0"]["x"] - 6, P["J0"]["x"] + 6, P["y"][0] - 8, P["y"][0], fill="#c2410c")
    text(at(P["J0"]["x"], 0)[0], at(0, P["y"][0] - 15)[1], "J0, plug pulls out here", 12, 700, "middle", "#c2410c")
    text(at(107, 0)[0], at(0, -175)[1], "printed control panel", 11)
    for c, q in LANES.items():
        r = route(c)
        col = "#1d4ed8" if r["side"] == "left" else "#7c3aed"
        off = (q["lane"] - 5.5) * 0.8
        p = r["points"]
        if q["servo"] == "MG996R":
            mid = [p[0], (p[1][0], -76 + off), (p[3][0], -76 + off)]
        else:
            mid = [p[0], (p[1][0], -109.5 + off / 3), (p[3][0], -109.5 + off / 3)]
        o.append(f'<polyline points="{" ".join("%.1f,%.1f" % at(*v) for v in [*mid, *p[3:]])}" fill="none" stroke="{col}" stroke-width="1.8" stroke-linejoin="round"/>')
        circle(*at(*p[-1]), 4, col)
    for x, y in [*W["sled_ties"].values(), *W["base_ties"].values()]:
        area(x - 5, x + 5, y - 1.6, y + 1.6, fill="#111827")
    text(*at(-196, -140), "Black bars: cable ties through 3.4 mm holes.", 12)
    text(*at(-196, -147), "The 40 mm slide is taken by the loop between", 12)
    text(*at(-196, -152.5), "the sled ties and the base ties. No joint there.", 12)
    text(*at(66, -186), "harness tie", 10)
    text(*at(82, -209), "USB tie", 10)

    top, k2, left = 830, 6.4, 40
    text(30, top - 28, "Power board, parts side", 17, 700)
    text(262, top - 28, "Plain perfboard. Front edge, toward the motors, is at the top. Fuse holder sizes are reserved, not confirmed.", 12)

    def bt(x, y):
        return left + x * k2, top + (h - y) * k2

    rect(left, top, w * k2, h * k2, "#eef7f0", "#166534", 2)
    bus = {"BANK A bus": "#b91c1c", "BANK B bus": "#854625", "GND bus": "#111827"}
    for n, y in B["bus_y"].items():
        rect(*bt(5, y + 0.6), W["bus_mm"] * k2, 1.2 * k2, bus[n], bus[n])
    link = [bt(54.5, 16), bt(63, 16), bt(63, B["bus_y"]["GND bus"])]
    o.append(f'<polyline points="{" ".join("%.1f,%.1f" % p for p in link)}" fill="none" stroke="#111827" stroke-width="4" stroke-dasharray="9 5"/>')
    for n, q in B["parts"].items():
        x, y, a, b = q["box"]
        rect(*bt(x, y + b), a * k2, b * k2, "#fff", "#334155")
        sub = q.get("sub", [])
        ty = bt(0, y + b / 2)[1] + 4 - 8 * len(sub)
        text(bt(x + a / 2, 0)[0], ty, q["label"], 12, 700, "middle")
        for i, s in enumerate(sub, 1):
            text(bt(x + a / 2, 0)[0], ty + 16 * i, s, 11, 400, "middle")
    for c, q in LANES.items():
        x = B["header_x0"] + B["header_pitch"] * (q["lane"] - 1)
        rect(*bt(x - 3.81, B["header_y"] + 1.27), 7.62 * k2, 2.54 * k2, "#1f2937")
        text(bt(x, 0)[0], bt(0, B["header_y"])[1] + 4, f"P{q['lane']}", 11, 700, "middle", "#fff")
    for x, y in B["hole_xy"]:
        circle(*bt(x, y), 1.6 * k2)
    text(*bt(98, 13), "12 V in", 11, 700, fill="#c2410c")
    text(*bt(119, 31), "USB", 11, 700, "end")
    lx, y = 850, top + 6
    notes = [("Buses, under the board", 700)] + [(f"{n.replace(' bus', '')}: {c}", 400) for n, c in (("BANK A bus", "red, 3 x 22 AWG, to F1 F2 F3"), ("BANK B bus", "brown, 3 x 22 AWG, to F4 F5 F6"), ("GND bus", "black, 2 x 20 AWG offcuts, all returns"))]
    notes += [("Dashed: GND12 to GND link, 3 x 22 AWG black,", 400), ("insulated, under both bank buses.", 400), ("RB1 bank A to GND, RB2 bank B to GND. Sleeve the leads.", 400)]
    notes += [("", 400), ("Lead needed, case to header", 700)] + [(f"{r['plug']} {r['channel'].replace('_', ' ')}: {r['need_mm']} mm" + (f", add {r['tail_mm']} mm tail" if r["tail_mm"] else ""), 400) for r in leads()]
    notes += [("", 400), ("Tails shown for 175 mm small and 300 mm large leads.", 400), ("Measure yours first, then use leads.csv.", 400), ("", 400), ("Board sits on 6 mm printed spacers.", 400), ("Tallest part 33.1 mm. Rack reserves 35 mm.", 400)]
    for s, wgt in notes:
        text(lx, y + 10, s, 13, wgt)
        y += 21
    o.append("</svg>")
    return "\n".join(o) + "\n"
