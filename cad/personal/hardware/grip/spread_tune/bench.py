"""Judge the hand tests of the soft spread lanes. No device access. Readings in grams on a scale, lengths in mm.

    python bench.py blank                                   # writes lanes_blank.csv and breaks_blank.csv
    python bench.py web --web 3.1 --grams 480 505 512 --lane index    # which tongue to break next
    python bench.py check my_lanes.csv my_breaks.csv        # BLANK, HOLD or READY for each lane

READY means: this lane may be pulled BY HAND to the loop length shown. It is not a load rating and never permits power.
Readings can lower a limit, never raise it.
"""

import argparse
import csv
import json
import sys
from math import isfinite
from pathlib import Path
from statistics import mean

import model as m

HERE = Path(__file__).resolve().parent
GRAM = 9.80665e-3
NUMBERS = {
    "tube_up_g": "desk scale while 500 g on the hand end rises slowly", "tube_down_g": "the same while it sinks slowly",
    "loop_mm": "post to post, loop just straight", "loop_400g_mm": "with 400 g hung on it", "loop_600g_mm": "with 600 g",
    "reach_flat_g": "highest desk pull before the finger is on its spread stop, bare, back of the hand up", "reach_glove_g": "the same with the glove on",
    "drum_left_deg": "drum turn left before its end when the finger is held out", "hold_loss_mm": "loop shortening after 10 minutes held out",
    "weakest_g": "lowest pull that broke or slipped any spare part of this line: lug, knots, sheath end",
}
OPTIONAL = {"reach_up_g": "the same with the glove, finger spreading straight up. Leave empty to rule that position out"}
YES = {"locks_out": "all four locks backed out and checked", "returns": "gloved finger goes home by itself in all six hand positions, 5 out of 5"}
BREAKS, SPREAD, GRAMS_LEAST, LEFT_DEG, HOLD_MM = 10, 0.20, 50.0, 9.0, 1.0


def num(v):
    try:
        x = float(v)
    except (TypeError, ValueError):
        return None
    return x if isfinite(x) and x >= 0 else None


def judge(lane, row, breaks):
    """row: one line of the lane sheet. breaks: [(web, grams)] as text. Returns (state, reasons, numbers)."""
    given = [k for k in (*YES, *NUMBERS) if (row.get(k) or "").strip()]
    if not given and not breaks:
        return "BLANK", ["nothing entered"], {}
    why = [f"{k}: not yes" for k in YES if (row.get(k) or "").strip().lower() != "yes"]
    q = {k: num(row.get(k)) for k in (*NUMBERS, *OPTIONAL)}
    why += [f"{k}: missing or not a number" for k in NUMBERS if q[k] is None]
    if (row.get("reach_up_g") or "").strip() and q["reach_up_g"] is None:
        why.append("reach_up_g: not a number")
    why += [f"{k}: {v:g} g is too little, newtons entered?" for k, v in q.items() if k.endswith("_g") and v is not None and v < GRAMS_LEAST]
    pulls = [(num(w), num(g)) for w, g in breaks]
    if any(w is None or g is None or g < GRAMS_LEAST for w, g in pulls):
        why.append("breaks: a row is not a number, or is in newtons")
    if why:
        return "HOLD", why, {}

    if not q["tube_down_g"] <= 500 <= q["tube_up_g"]:
        why.append("tube: the sinking reading must be under 500 g and the rising one over")
    if not q["loop_mm"] < q["loop_400g_mm"] < q["loop_600g_mm"]:
        return "HOLD", why + ["loop: it must get longer with each weight"], {}
    if not m_loop[0] <= q["loop_mm"] <= m_loop[1]:
        why.append(f"loop: {q['loop_mm']:g} mm does not fit, use {m_loop[0]:g} to {m_loop[1]:g}")
    rate = 200 * GRAM / (q["loop_600g_mm"] - q["loop_400g_mm"])
    whole = 400 * GRAM / (q["loop_400g_mm"] - q["loop_mm"])
    if not m.RATE_OK[0] <= whole <= m.RATE_OK[1]:
        why.append(f"loop: {whole:.2f} N/mm to 400 g, wanted {m.RATE_OK[0]} to {m.RATE_OK[1]}. Try {q['loop_mm'] * whole / m.LOOP['rate']:.0f} mm post to post")
    if q["drum_left_deg"] < LEFT_DEG:
        why.append(f"drum: {LEFT_DEG:g} degrees (1 mm of line) must be left")
    if q["hold_loss_mm"] > HOLD_MM:
        why.append("loop: it creeps too much, stretch it for a day first or replace it")

    err = ASSUMED_READ * max(rate, whole)
    flat = max(q["reach_flat_g"], q["reach_glove_g"]) * GRAM
    up = q["reach_up_g"] * GRAM if q["reach_up_g"] is not None else None
    cap = min(m.CAP * min(q["tube_down_g"], 500) / 500, m.CEILING, m.UNDER_WEAK * q["weakest_g"] * GRAM)
    n = dict(work_N=flat + 2 * err, floor_N=m.OVER * (flat + 2 * err), cap_N=cap)
    if n["floor_N"] >= cap:
        why.append(f"no window: the pin must hold {n['floor_N']:.2f} N but may not pass {cap:.2f} N. Lower the friction or the return pull")
    g = [b * GRAM for _, b in pulls]
    if len(g) < BREAKS:
        why.append(f"breaks: {len(g)} of {BREAKS}")
    if len({w for w, _ in pulls}) > 1:
        why.append("breaks: more than one web width")
    if g:
        n |= dict(breaks_N=[min(g), max(g)])
        if (max(g) - min(g)) / mean(g) > SPREAD:
            why.append(f"breaks: spread over {SPREAD:.0%}")
        if min(g) < n["floor_N"]:
            why.append(f"breaks too early: {min(g):.2f} N, needs {n['floor_N']:.2f}. Wider web")
        if max(g) > cap:
            why.append(f"breaks too late: {max(g):.2f} N, at most {cap:.2f}. Narrower web")
    aim = flat + err
    if up is not None and g and min(g) >= m.OVER * (up + 2 * err):
        aim = up + err
        n["straight_up"] = "allowed"
    else:
        n["straight_up"] = "NOT allowed, spread only with the back of the hand up"
    n["stop_at_loop_mm"] = q["loop_400g_mm"] + (aim - 400 * GRAM) / rate if aim > 400 * GRAM else q["loop_mm"] + aim / whole
    return ("HOLD" if why else "READY"), why, {k: ([round(x, 2) for x in v] if isinstance(v, list) else round(v, 2) if isinstance(v, float) else v) for k, v in n.items()}


ASSUMED_READ = m.ASSUMED["read_mm"]
m_loop = (16.0, 40.0)  # link.LOOP_L, compared in the tests


def next_web(web, grams, lane, target=None):
    """Tongue whose break should land on the lane's target, from a few breaks with another one."""
    target = target or json.loads((HERE / "report.json").read_text())["break_target_N"][lane]
    mpa = mean(grams) * GRAM * (m.FORK - web) / m.lead_break(m.FORK - 1, 1.0)
    webs = json.loads((HERE / "parts.json").read_text())["webs"]
    want = m.web_for(target, mpa)
    return dict(lead_MPa=round(mpa), target_N=round(target, 2), ideal_web_mm=round(want, 2), use=min(webs, key=lambda w: abs(m.lead_break(w, mpa) - target)) if webs[0] - 0.2 <= want <= webs[-1] + 0.2 else None)


def blank():
    with (HERE / "lanes_blank.csv").open("w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["lane", *YES, *NUMBERS, *OPTIONAL])
        w.writerows([n] + [""] * (len(YES) + len(NUMBERS) + len(OPTIONAL)) for n in m.FINGERS)
    with (HERE / "breaks_blank.csv").open("w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["lane", "web_mm", "grams"])
        w.writerows([n, "", ""] for n in m.FINGERS for _ in range(BREAKS))


def check(lanes, breaks):
    rows = {}
    for r in csv.DictReader(Path(lanes).open()):
        if r["lane"] not in m.FINGERS or r["lane"] in rows:
            raise SystemExit(f"lane {r['lane']!r}: unknown or entered twice")
        rows[r["lane"]] = r
    pulls = {n: [] for n in m.FINGERS}
    for r in csv.DictReader(Path(breaks).open()):
        if r["lane"] not in pulls:
            raise SystemExit(f"breaks: unknown lane {r['lane']!r}")
        if (r["web_mm"] or "").strip() or (r["grams"] or "").strip():
            pulls[r["lane"]].append((r["web_mm"], r["grams"]))
    return {n: judge(n, rows.get(n, {}), pulls[n]) for n in m.FINGERS}


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    s = p.add_subparsers(dest="do", required=True)
    s.add_parser("blank")
    c = s.add_parser("check")
    c.add_argument("lanes")
    c.add_argument("breaks")
    w = s.add_parser("web")
    w.add_argument("--web", type=float, required=True)
    w.add_argument("--grams", type=float, nargs="+", required=True)
    w.add_argument("--lane", choices=m.FINGERS, required=True)
    a = p.parse_args()
    if a.do == "blank":
        return blank()
    if a.do == "web":
        if not 0 < a.web < m.FORK or min(a.grams) < GRAMS_LEAST:
            p.error("web in mm, breaks in grams")
        r = next_web(a.web, a.grams, a.lane)
        print(json.dumps(r) if r["use"] else f"{r}\nNo tongue fits this lead. Use another pack")
        return 0 if r["use"] else 1
    out = check(a.lanes, a.breaks)
    for n, (state, why, numbers) in out.items():
        print(f"{n:7}{state}  {json.dumps(numbers) if numbers else ''}")
        for x in why:
            print("         -", x)
    return 0 if all(v[0] == "READY" for v in out.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
