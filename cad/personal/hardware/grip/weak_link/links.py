"""Break links wound from single 0.08 mm copper strands, for the low windows in ../release_check. N, mm.

    python links.py                              stl/, report.json, winding.png
    python links.py check my_card.csv my_outputs.csv     cap check that ../release_check/sheets.py does not make for the long fingers

One strand runs back and forth between two pegs. Each crossing is a leg and every leg carries its share, so the leg count sets the force.
Calculated only. No rating, no protection credit, no permission to power anything.
"""

import json
import sys
from math import exp, pi
from pathlib import Path
from statistics import mean, stdev

HERE = Path(__file__).resolve().parent
GRIP = HERE.parent
sys.path += [str(p) for p in (GRIP / "release_check", GRIP / "rack", GRIP / "short_lanes") if str(p) not in sys.path]
import limits as L  # noqa: E402  puts ../equalizer on the path
import sheets as S  # noqa: E402

STRAND = 0.08                                   # mm, 60 of them in the listed 22 AWG wire
UTS = {"low": 200.0, "middle": 230.0, "high": 280.0}   # MPa, soft copper. ASSUMED, the lot test decides
CV = 0.03                                       # ASSUMED scatter of a wound link
MIN_OF_TEN = 1.54                               # expected lowest of ten normal samples, in standard deviations
K = L.card.K_UPPER
PEG_CC = 4.7                                    # loop pegs of ../equalizer, checked in geometry.py
TRAY_CC = 10.0                                  # posts of the thumb tray. The rack draws 20, a shorter link stretches less
MOST_LEGS = 4                                   # one count is enough for main and thumb lines, and leaves them slack in hand
TURNS = 3                                       # turns round the first and the last peg. Friction holds the ends, no knot
HARDENING = (0.10, 0.35)                        # ASSUMED range of the copper hardening exponent, for stretch


def strand(uts="middle"):
    return pi * STRAND**2 / 4 * UTS[uts]


def cap(line):
    kind = "assist" if line.endswith("assist") else "thumb" if line.startswith("thumb") else "main"
    return L.CAP[kind] * L.carries(line)


def expected(n, s, cv=CV):
    """Lowest of ten breaks, mean, and likely highest, for n legs of strand strength s."""
    m = n * s
    return m * (1 - MIN_OF_TEN * cv), m, m * (1 + K * cv)


def legs_for(limit, s, cv=CV):
    """Most legs, up to four, whose likely highest break stays at or under the limit."""
    n = 0
    while n < MOST_LEGS and expected(n + 1, s, cv)[2] <= limit:
        n += 1
    return n


def finger_stop(finger, low_assist, low_main):
    """Drum pull that leaves 1.25 in hand on both links, never above the hand limit already set."""
    return L.down(min(L.provisional()[finger + "_flex"]["stop"], L.drum_for(low_assist / L.OVER, "assist"), L.drum_for(low_main / L.OVER, "main")))


def plan(s):
    """Legs and drum stops for one strand strength."""
    rows, need = {}, L.needs()
    for f in L.FINGERS:
        a, m = (legs_for(cap(f + k), s) for k in ("_assist", "_flex"))
        ea, em = expected(a, s), expected(m, s)
        stop = finger_stop(f, ea[0], em[0])
        rows[f + "_flex"] = {"assist_legs": a, "main_legs": m, "assist_break_N": ea, "assist_cap_N": cap(f + "_assist"), "main_break_N": em, "main_cap_N": cap(f + "_flex"),
                             "stop_N": stop, "hand_limit_N": L.provisional()[f + "_flex"]["stop"], "fist_needs_N": need[f]["fist"], "reaches_fist": stop >= need[f]["fist"]}
    for t in L.THUMB:
        n = legs_for(cap(t), s)
        e = expected(n, s)
        rows[t] = {"legs": n, "break_N": e, "cap_N": cap(t), "stop_N": min(L.provisional()[t]["stop"], L.down(e[0] / L.OVER)), "hand_limit_N": L.provisional()[t]["stop"]}
    return rows


def spreads(s):
    """No pull is allowed on a spread line. A link of the same four legs would part below both the cap and the spring preload."""
    return {t: {"likely_highest_break_N": expected(MOST_LEGS, s)[2], "cap_N": cap(t)} for t in L.SPREADS}


def manual_stop_gap():
    """Why no link at all fits the higher hand limits: 1.25 x the assist pull there is over the cap."""
    out = {}
    for f in L.FINGERS:
        stop = L.provisional()[f + "_flex"]["stop"]
        out[f] = {"hand_limit_N": stop, "assist_link_must_hold_N": L.OVER * L.branch(stop, "assist"), "assist_cap_N": cap(f + "_assist"),
                  "highest_stop_with_a_scatter_free_link_N": L.down(L.drum_for(cap(f + "_assist") / L.OVER, "assist")), "fist_needs_N": L.needs()[f]["fist"]}
    return out


def strain(load_ratio, n):
    """Engineering strain at a share of the breaking load, power-law hardening."""
    lo, hi = 0.0, n
    for _ in range(60):
        e = (lo + hi) / 2
        lo, hi = (e, hi) if (e / n) ** n * exp(n - e) < load_ratio else (lo, e)
    return exp(hi) - 1


def stretch():
    """One-time stretch at 80 % of break, all of the pull there is with 1.25 in hand. Pegs add about 1 mm of working wire each."""
    out = {}
    for k, cc in (("equalizer", PEG_CC), ("thumb_tray", TRAY_CC)):
        g = cc + 2.0
        out[k] = {"at_working_mm": [g * strain(1 / L.OVER, n) for n in HARDENING], "at_break_mm": [g * (exp(n) - 1) for n in HARDENING], "elastic_return_mm": g * UTS["high"] / 117000}
    a = out["equalizer"]["at_working_mm"][1]
    out["drum_travel_used_if_both_long_links_were_not_prestretched_mm"] = L.eq.RATIO * a
    out["least_long_drum_spare_mm"] = min(v["drum_spare_mm"]["adverse"] for k, v in L.motion(L.provisional()).items() if k in L.FINGERS)
    stop = L.provisional()["thumb_flex"]["stop"]
    t = L.motion(L.provisional())["thumb_flex"]["travel_left_mm"][f"adverse {stop:.2f} N"]
    out["thumb_bend_spare_adverse_before_and_after_that_stretch_mm"] = {str(k): [v, v - out["thumb_tray"]["at_working_mm"][1]] for k, v in t.items()}
    return out


def alternatives():
    lead5 = {t: [L.eq.pin_break(t, u, 0.5) for u in (190.0, 320.0)] for t in (1.0, 1.4, 1.8, 2.2, 2.6)}
    return {"thread_tex27_single_N": 9.9, "thread_tex27_loop_N": 19.8, "mono_2lb_loop_label_N": 2 * L.LOOP_LB * 4.448,
            "lead_0p7_weakest_N": L.eq.pin_break(L.THIN_TONGUE, 160.0), "lead_0p5_by_tongue_mm_N": lead5}


# ------------------------------------------------------------------ the cap check
def judge(finger, card, outs):
    """(highest drum stop in N or None, problems). Breaks must stay under the 5 N and 8 N hand caps, not just under 12 N."""
    bad, low = [], {}
    for kind, line in (("assist", finger + "_assist"), ("main", finger + "_flex")):
        share = S.tube(line, outs[line], bad)
        b = [S.num(card.get(f"break_{kind}_{i}_N")) for i in range(1, 11)]
        weakest = S.num(card.get("weakest_part_N"))
        if not all(b):
            bad.append(f"{line}: ten break readings are needed")
            continue
        if not weakest:
            bad.append(f"{line}: weakest part not measured")
            continue
        top = min(L.CAP["assist" if kind == "assist" else "main"] * share, weakest / 2)
        high = mean(b) + K * stdev(b)
        if high > top:
            bad.append(f"{line}: link could hold {high:.2f} N, limit {top:.2f} N. Use fewer legs")
        low[kind] = min(b)
    return (finger_stop(finger, low["assist"], low["main"]) if len(low) == 2 and not bad else None), bad


def check(card_path, outputs_path):
    cards, outs = S.read_cards(card_path), S.load(outputs_path, S.O_COLS, "output", list(L.tubes()))
    return {f: judge(f, cards[f], outs) for f in L.FINGERS}


def report():
    import geometry
    return L.rounded({
        "status": "Calculated. Nothing wound, pulled, printed or powered. No rating and no protection credit.",
        "assumed": {"strand_mm": STRAND, "strand_break_N": {k: strand(k) for k in UTS}, "scatter_cv": CV},
        "plans_by_strand_strength": {k: plan(strand(k)) for k in UTS}, "spread_lanes_if_pulled_by_mistake": {k: spreads(strand(k)) for k in UTS}, "why_not_the_full_hand_limit": manual_stop_gap(),
        "stretch": stretch(), "alternatives": alternatives(), "geometry": geometry.checks()})


def main():
    if sys.argv[1:2] == ["check"]:
        res = check(*sys.argv[2:4])
        for f, (stop, bad) in res.items():
            print(f"{f:7s} " + ("HOLD" if stop is None else f"links under the caps. Stop at {int(stop / S.G)} g or less, then run ../release_check/sheets.py"))
            for b in bad:
                print("        -", b)
        return 0 if all(v[0] is not None for v in res.values()) else 1
    import geometry
    geometry.export()
    rep = json.loads(json.dumps(report()))
    (HERE / "report.json").write_text(json.dumps(rep, indent=1) + "\n")
    print(json.dumps(rep, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
