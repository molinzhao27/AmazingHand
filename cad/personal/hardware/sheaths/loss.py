"""Line travel lost in the bench sheath, by method, and what the one-line test says. mm, N.

    python loss.py                                   # all methods and all ten lines, assumed values
    python loss.py --ptfe 400 --tension 10 --mu 0.2  # your own values, one tension on every line
    python loss.py --readings readings.csv           # judge the test, then rescale it to all ten lines
    python loss.py --friction friction.csv           # friction coefficient from pull and pay-out
"""

import argparse
import csv
import json
import sys
from collections import defaultdict
from math import expm1, log, pi, radians
from pathlib import Path

HERE = Path(__file__).resolve().parent
LAYOUT = HERE.parent / "layout"
G = 9.80665e-3
SEATED = 25.5  # mm of tube inside the two seats, where no sleeve fits
AREA = pi * (2.0**2 - 1.0**2) / 4
SLEEVE = pi * (4.0**2 - 2.0**2) / 4  # 4 x 2 mm printer tube over the liner
COIL = dict(part="Lee LEC018A 24 S", od=3.18, wire=0.46, length=610.0)  # catalogue, not measured
STEEL = 193000.0 / (1 - 0.3**2)
END_SEAT = 0.1  # assumed settling of the two washers
PRELOAD_G = 100.0
# Pass marks for the coil at the heaviest load. The first keeps 2 mm of drum travel on the middle finger.
PASS = dict(lost_mm=1.0, share_of_ptfe=0.5, creep_mm=0.2, not_returned_mm=0.2)


def lines():
    turns = json.loads((LAYOUT / "layout.json").read_text())["lines"]
    budget = json.loads((LAYOUT / "budget.json").read_text())["channels"]["nominal"]
    return {c: dict(length=v["sheath_mm"], turn=radians(v["turn_deg"]), radius=v["min_radius_mm"], desk=budget[c]["desk_N"],
                    allowed=budget[c]["sheath_compression_mm"], left=budget[c]["drum_left_mm"]) for c, v in turns.items()}


def mean_tension(T, a):
    """Average along the sheath when friction lowers the desk tension T by exp(-a) at the hand."""
    return T * (-expm1(-a) / a if a > 1e-9 else 1.0)


def coil_squash(P, bend_radius, length):
    """Closed coil bent to bend_radius: neighbouring turns touch only on the inside of the bend.

    Hertz elliptical contact (Hamrock-Dowson fit) for each pair of turns, times the number of turns. Uneven winding
    adds to this, so treat it as a lower limit.
    """
    d, r = COIL["wire"], (COIL["od"] - COIL["wire"]) / 2
    rx, ry = d / 4, r * bend_radius / d
    k, m, f = 1.0339 * (ry / rx) ** 0.636, 1.0003 + 0.5968 * rx / ry, 1.5277 + 0.6023 * log(ry / rx)
    r_sum = 1 / (1 / rx + 1 / ry)
    # Two equal bodies: Hamrock-Dowson's E' = 2 / (1/E1 + 1/E2) with E = E/(1 - nu^2) is one body's value.
    return length / d * f * (4.5 / (m * r_sum) * (P / (pi * k * STEEL)) ** 2) ** (1 / 3)


def lost(method, v, T, E, mu):
    P = mean_tension(T, mu * v["turn"])
    if method == "ptfe":
        return P * v["length"] / (E * AREA)
    if method == "coil":
        return coil_squash(P, v["radius"], v["length"] - SEATED) + P * SEATED / (E * AREA) + END_SEAT
    if method == "ptfe_sleeve":
        return P * (v["length"] - SEATED) / (E * (AREA + SLEEVE)) + P * SEATED / (E * AREA)
    if method == "bare_line":
        return 0.0
    raise ValueError(method)


def table(E=600.0, mu=0.12, tension=None):
    out = {}
    for c, v in lines().items():
        T = tension or v["desk"]
        row = {m: lost(m, v, T, E, mu) for m in ("ptfe", "ptfe_sleeve", "coil")}
        out[c] = dict(desk_N=T, **row, left_ptfe=v["left"] + v["allowed"] - row["ptfe"], left_coil=v["left"] + v["allowed"] - row["coil"])
    return out


def rows_of(path, need):
    with open(path, newline="") as f:
        rows = [r for r in csv.DictReader(f) if any((x or "").strip() for x in r.values())]
    if not rows:
        raise SystemExit(f"{path}: no readings yet")
    for i, r in enumerate(rows, 2):
        for k in need:
            try:
                r[k] = float(r[k])
            except (TypeError, ValueError):
                raise SystemExit(f"{path} line {i}: {k} is missing or not a number") from None
    return rows


def judge(rows, mark_error=0.15):
    """rows: setup, dir (load, hold, unload), load_g, minutes, mark_mm. The mark number grows as the line comes out."""
    by = defaultdict(lambda: defaultdict(list))
    for r in rows:
        if r["setup"] not in ("bare_line", "ptfe", "coil") or r["dir"] not in ("load", "hold", "unload"):
            raise SystemExit(f"unknown setup or dir: {r['setup']}, {r['dir']}")
        by[r["setup"]][r["dir"], r["load_g"]].append(r["mark_mm"])
    mean = lambda v: sum(v) / len(v)
    problems, moved = [], {}
    for s in ("bare_line", "ptfe", "coil"):
        zero = by[s].get(("load", PRELOAD_G))
        if not zero:
            raise SystemExit(f"{s}: needs loading readings, starting at {PRELOAD_G:g} g")
        if min(len(v) for (d, _), v in by[s].items() if d == "load") < 3:
            problems.append(f"{s}: fewer than three loading runs")
        moved[s] = {k: mean(v) - mean(zero) for k, v in by[s].items()}
    loads = sorted(set.intersection(*({g for d, g in moved[s] if d == "load"} for s in moved)))
    if len(loads) < 4:
        raise SystemExit("the three setups need at least four loads in common")
    top, out = loads[-1], {}
    for s in ("ptfe", "coil"):
        net = {k: v - moved["bare_line"][k] for k, v in moved[s].items() if k in moved["bare_line"]}
        curve = [(g * G, net["load", g]) for g in loads]
        hold, back = net.get(("hold", top)), net.get(("unload", PRELOAD_G))
        if hold is None or back is None:
            problems.append(f"{s} or bare_line: no hold reading at {top:g} g, or no {PRELOAD_G:g} g reading after unloading")
        out[s] = dict(lost_mm_at_N={round(T, 2): round(x, 2) for T, x in curve}, creep_mm=None if hold is None else round(hold - net["load", top], 2),
                      not_returned_mm=None if back is None else round(back, 2))
        out[s]["_curve"] = curve
    v = lines()["index_flex"]
    span, bare, coil = (top - PRELOAD_G) * G, out["ptfe"]["_curve"][-1][1], out["coil"]["_curve"][-1][1]
    if bare <= 2 * mark_error:
        problems.append("bare tube loss is within reading error: check that it is pushed onto both stops")
    else:
        out["ptfe"]["effective_MPa"] = round(mean_tension(span, 0.12 * v["turn"]) * v["length"] / (bare * AREA))
    c = out["coil"]
    ok = {"lost_mm": coil + mark_error <= PASS["lost_mm"], "share_of_ptfe": bare > 0 and coil <= PASS["share_of_ptfe"] * bare,
          "creep_mm": c["creep_mm"] is not None and c["creep_mm"] <= PASS["creep_mm"],
          "not_returned_mm": c["not_returned_mm"] is not None and c["not_returned_mm"] <= PASS["not_returned_mm"]}
    left = {}
    for n, w in lines().items():
        got = {}
        for s in ("ptfe", "coil"):
            pts = [(0.0, 0.0), *((T - PRELOAD_G * G, x) for T, x in out[s]["_curve"][1:])]
            T = w["desk"]
            if T > pts[-1][0] + 1e-9:
                got[s] = None  # not tested that far
                continue
            (a, xa), (b, xb) = next((p, q) for p, q in zip(pts, pts[1:]) if p[0] <= T <= q[0])
            got[s] = round(w["left"] + w["allowed"] - (xa + (xb - xa) * (T - a) / (b - a)) * w["length"] / v["length"], 2)
        left[n] = got
    for s in ("ptfe", "coil"):
        del out[s]["_curve"]
    return dict(**out, coil_checks=ok, coil_passes=all(ok.values()) and not problems, drum_travel_left_mm=left), problems


def friction(rows):
    """mu from the same weight pulled up and let down, so an offset of the scale's hung weight cancels."""
    by, turn = defaultdict(list), lines()["index_flex"]["turn"]
    for r in rows:
        if not r["pull_n"] >= r["payout_n"] > 0:
            raise SystemExit("pull_n must be at least payout_n, both above 0")
        if abs((r["pull_n"] * r["payout_n"]) ** 0.5 / (r["load_g"] * G) - 1) > 0.1:
            raise SystemExit(f"{r['setup']}: scale and weight disagree by more than 10 %. Repeat")
        by[r["setup"]].append(log(r["pull_n"] / r["payout_n"]) / 2 / turn)
    return {s: dict(mu=round(sum(m) / len(m), 3), lowest=round(min(m), 3), highest=round(max(m), 3)) for s, m in by.items()}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ptfe", type=float, default=600.0, help="PTFE stiffness in MPa")
    ap.add_argument("--mu", type=float, default=0.12)
    ap.add_argument("--tension", type=float, help="desk tension on every line, N")
    ap.add_argument("--mark-error", type=float, default=0.15)
    ap.add_argument("--readings")
    ap.add_argument("--friction")
    a = ap.parse_args()
    if min(a.ptfe, a.mark_error, a.tension or 1) <= 0 or a.mu < 0:
        ap.error("values must be positive")
    if a.friction:
        print(json.dumps(friction(rows_of(a.friction, ("load_g", "pull_n", "payout_n"))), indent=1))
    if a.readings:
        out, problems = judge(rows_of(a.readings, ("load_g", "minutes", "mark_mm")), a.mark_error)
        print(json.dumps(out, indent=1))
        print("\n".join("CHECK: " + p for p in problems) or ("Coil passes." if out["coil_passes"] else "Coil does not pass."))
        return bool(problems) or not out["coil_passes"]
    if not a.friction:
        print("line           desk N | lost, mm: 2x1 PTFE  +4x2 PTFE  +steel coil | drum travel left: PTFE  coil")
        for c, r in table(a.ptfe, a.mu, a.tension).items():
            print(f"{c:13s} {r['desk_N']:7.2f} | {r['ptfe']:18.2f} {r['ptfe_sleeve']:10.2f} {r['coil']:12.2f} | {r['left_ptfe']:21.2f} {r['left_coil']:5.2f}")
        print("Drum travel left assumes every other term stays as in layout/budget.py nominal. Nothing here is measured.")
    return False


if __name__ == "__main__":
    sys.exit(main())
