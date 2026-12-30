"""Blank record sheets for the unpowered checks, and the judge for filled copies.

    python sheets.py blank                                              writes drives_blank.csv and outputs_blank.csv
    python sheets.py check my_drives.csv my_outputs.csv --card my_card.csv [--magnet my_pulls.csv]

--card is a filled copy of ../equalizer/setup_template.csv. --magnet is a filled copy of ../../release/pulls_template.csv
with the lane number as module, for a thumb lane that uses the magnetic coupler.

Each drive ends as BLANK, HOLD, READY (hand pull allowed up to the printed grams) or DONE (pulled and stayed inside).
Exit code 0 only if all ten are READY or DONE. No result here is a rating or a permission to connect a motor.
Measured numbers can lower a limit from limits.py. They never raise it.
"""

import argparse
import csv
import math
import sys
from pathlib import Path
from statistics import mean, stdev

import limits as L

calibrate, card = L.calibrate, L.card          # the judges already used for the coupler and the equalizer

G = 9.81e-3                                    # N per gram
STEP = 10.0                                    # g, one step of a luggage scale, always taken the bad way
HUNG = (714.0, 479.0)                          # g on assist and main in the equalizer's balance test
YES, NA = "yes", "n/a"
DRIVES = [("thumb_side", 1), ("index_side", 2), ("middle_side", 3), ("thumb_flex", 4), ("index_flex", 5),
          ("middle_flex", 6), ("ring_flex", 7), ("little_flex", 8), ("ring_side", 9), ("little_side", 10)]
D_COLS = ["lane", "drive", "motor_unplugged", "finger_lock_in", "spread_line_slack", "pulleys_free", "planned_stop_g", "peak_g", "fingertip_g", "note"]
BREAKS = [f"break_{i}_N" for i in range(1, 11)]
O_COLS = ["lane", "drive", "output", "hang_g", "lift_g", "lower_g", "weakest_part_N", "link_type", *BREAKS]
LONG = tuple(f + "_flex" for f in L.FINGERS)


def blank_drives():
    for d, lane in DRIVES:
        r = dict.fromkeys(D_COLS, "") | {"lane": lane, "drive": d}
        if d not in LONG:
            r["pulleys_free"] = NA
        if d in L.SPREADS:
            r |= {"planned_stop_g": 0, "peak_g": NA, "fingertip_g": NA}
        elif d in L.THUMB:
            r |= {"finger_lock_in": NA, "spread_line_slack": NA}
        else:
            r["spread_line_slack"] = NA
            r["finger_lock_in"] = NA
        yield r


def blank_outputs():
    lane = dict(DRIVES)
    for o, t in L.tubes().items():
        d = t["command"]
        r = dict.fromkeys(O_COLS, "") | {"lane": lane[d], "drive": d, "output": o}
        if d in L.SPREADS:
            r |= dict.fromkeys(O_COLS[3:], "passive")
        elif d in LONG:
            r |= dict.fromkeys(["weakest_part_N", "link_type", *BREAKS], "card")
        yield r


def save(path, cols, rows):
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, cols, lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def load(path, cols, key, names):
    with open(path, newline="", encoding="utf-8-sig") as f:
        r = csv.DictReader(f)
        if r.fieldnames != cols:
            raise ValueError(f"{path}: columns differ from the blank sheet")
        rows = [{k: (v or "").strip() if isinstance(k, str) else v for k, v in q.items()} for q in r]
    if any(None in q for q in rows):
        raise ValueError(f"{path}: a row has too many cells")
    if [q[key] for q in rows] != names:
        raise ValueError(f"{path}: rows must be the {len(names)} of the blank sheet, once each and in order")
    return {q[key]: q for q in rows}


def num(text):
    """A finite number of zero or more, or None for blank or bad cells."""
    try:
        v = float(text)
    except (TypeError, ValueError):
        return None
    return v if math.isfinite(v) and v >= 0 else None


def tube(o, row, bad):
    """Desk pull over hand pull in the bad direction. Never better than the calculated worst case."""
    hang, lift, lower = (num(row[k]) for k in ("hang_g", "lift_g", "lower_g"))
    worst = L.carries(o)
    if None in (hang, lift, lower):
        bad.append(f"{o}: tube drag not measured")
        return worst
    if not 200 <= hang <= 500:
        bad.append(f"{o}: hang 200 to 500 g. Is this in newtons?")
        return worst
    if not 0 < lower <= hang + STEP or lift < hang - STEP or lift > 3 * hang:
        bad.append(f"{o}: lift must be above and lower below the hung weight. Swapped or mistyped?")
        return worst
    if hang / max(lift - STEP, hang) < worst:  # one scale step of benefit, a 500 g test cannot see less
        bad.append(f"{o}: tube drags more than the worst case assumed ({hang / lift:.2f}, assumed {worst:.2f}). Clear it")
    return min(worst, max(lower - STEP, 1) / hang)


def unit_limit(c, assist_share, main_share, *, branches=None):
    """Drum pull that keeps this very unit's tendons under their caps, from the balance test on its card."""
    lower, up_a, up_m = (num(c.get(k)) for k in ("lower_g", "tilt_assist_g", "tilt_main_g"))
    if None in (lower, up_a, up_m) or lower <= STEP:
        return None
    a, m = HUNG
    per_drum = (a + m) / (lower - STEP)
    out = []
    for cap, share, own, extra in ((L.CAP["assist"], assist_share, a, up_a + STEP), (L.CAP["main"], main_share, m, up_m + STEP)):
        fraction = (own + extra) / (a + m + extra)
        out.append((cap * share / fraction - L.EXTRA) / per_drum)
        if branches is not None:
            branches["assist" if own == a else "main"] = (fraction, per_drum)
    return L.down(min(out))


def long_drive(d, outs, c, stop, bad):
    f = d.removesuffix("_flex")
    share = {}
    for o in (f + "_assist", d):
        share[o] = tube(o, outs[o], bad)
        if any(outs[o][k] != "card" for k in ("weakest_part_N", "link_type", *BREAKS)):
            bad.append(f"{o}: link readings belong on the equalizer card")
    limit = L.provisional()[d]["stop"]
    if not c:
        bad.append("no equalizer card")
        return limit
    # A bench equalizer card is independent of the tube and of its digit.
    # Reject nonfinite numbers here before the card's statistics are computed.
    readings = [k for k, *_ in card.ROWS] + card.BREAKS
    if any(c.get(k) and num(c[k]) is None for k in readings):
        bad.append("card: non-numeric, negative or nonfinite readings")
        return 0.0
    bad += [f"card: {name} ({detail})" for name, ok, detail in card.judge(c) if not ok]
    branches = {}
    own = unit_limit(c, share[f + "_assist"], share[d], branches=branches)
    if own is None:
        bad.append("card: balance test incomplete")
        return limit
    limit = min(limit, own)
    weakest = num(c.get("weakest_part_N")) or 0
    for kind, lane in (("assist", f + "_assist"), ("main", d)):
        pulls = [num(c.get(f"break_{kind}_{i}_N")) for i in range(1, 11)]
        if not all(pulls) or not weakest:
            bad.append(f"{lane}: incomplete link tests or missing weakest part")
            return 0.0
        top = min(L.CEILING, weakest / 2, L.CAP[kind] * share[lane])
        high = max(max(pulls), mean(pulls) + card.K_UPPER * stdev(pulls))
        if high > top:
            bad.append(f"{lane}: highest break {high:.2f} N over the limit of {top:.2f} N after tube drag")
        work = num(c.get(f"{kind}_work_N")) or 0
        fraction, per_drum = branches[kind]
        if stop and work < max(L.branch(stop, kind), fraction * (stop * per_drum + L.EXTRA)):
            bad.append(f"{lane}: working pull is too low for this drum stop. Use the worst split")
        proof = (num(c.get(f"proof_{kind}_g")) or 0) * G
        if proof > top:
            bad.append(f"{lane}: proof exceeds the {top:.2f} N ceiling")
        # Both the test breaks and this link's proof must span the requested
        # pull, including an unfavorable split and a 25% reserve. Never print
        # a manual limit higher than the branch actually tested.
        tested = min(work, min(pulls) / L.OVER, proof / L.OVER, top / L.OVER)
        own_limit = (tested / fraction - L.EXTRA) / per_drum
        limit = min(limit, max(0.0, L.down(min(own_limit, L.drum_for(tested, kind)))))
    return limit


def thumb_drive(d, lane, r, stop, magnet, bad):
    share = tube(d, r, bad)
    cap = L.CAP["thumb"] * share
    limit = min(L.provisional()[d]["stop"], L.down(cap / L.OVER / L.SCATTER))
    weakest, pulls = num(r["weakest_part_N"]), [num(r[k]) for k in BREAKS]
    if not weakest:
        bad.append("weakest part not measured, so the link has no ceiling")
        return limit
    if not stop:
        return limit
    top = min(L.CEILING, weakest / 2, cap)
    if r["link_type"] == "magnet":
        if any(r[k] for k in BREAKS):
            bad.append("magnet pulls belong on the release sheet, not in the break columns")
        if not magnet:
            bad.append("no magnet pull sheet, use --magnet")
            return limit
        try:
            with open(magnet, newline="", encoding="utf-8-sig") as f:
                rows = calibrate.read(f, str(lane))
        except (OSError, KeyError, TypeError, AttributeError, ValueError) as e:
            bad.append(f"magnet sheet: {e}")
            return limit
        # calibrate halves the weakest part, so this makes its ceiling `top`
        bad += [f"magnet: {b}" for b in calibrate.judge(rows, stop, 2 * top)[1]]
    elif r["link_type"] == "loop":
        if any(not p for p in pulls):
            bad.append("ten break tests are needed for the loop")
            return limit
        high = max(max(pulls), mean(pulls) + card.K_UPPER * stdev(pulls))
        if min(pulls) < L.OVER * stop:
            bad.append(f"link lets go too early: {min(pulls):.2f} N, needs {L.OVER * stop:.2f} N")
        if high > top:
            bad.append(f"link could hold too long: {high:.2f} N, ceiling {top:.2f} N")
    else:
        bad.append("link_type must be loop or magnet")
    return limit


def spread_drive(r, out, bad):
    if any(v != "passive" for k, v in out.items() if k in O_COLS[3:]):
        bad.append("spread lines are passive in this check. Leave their output row alone")
    if num(r["planned_stop_g"]) != 0 or r["peak_g"] != NA:
        bad.append("never pull a spread line with its lock in. Stop must be 0 and peak n/a")
    if r["finger_lock_in"] != YES:
        bad.append("finger lock not confirmed in")
    if r["spread_line_slack"] != YES:
        bad.append("spread line not confirmed slack")
    return 0.0


def judge(drives, outs, cards, magnet=None):
    """{drive: (state, limit in grams, problems)}"""
    result, empty = {}, {r["drive"]: {k: str(v) for k, v in r.items()} for r in blank_drives()}
    for d, lane in DRIVES:
        r, bad = drives[d], []
        mine = [o for o, t in L.tubes().items() if t["command"] == d]
        f = d.removesuffix("_flex")
        c = cards.get(f, {}) if d in LONG else {}
        fresh = {q["output"]: {k: str(v) for k, v in q.items()} for q in blank_outputs()}
        if r == empty[d] and all(outs[o] == fresh[o] for o in mine) and not any(v for k, v in c.items() if k != "serial"):
            result[d] = ("BLANK", None, [])
            continue
        if r["lane"] != str(lane) or any(outs[o]["lane"] != str(lane) or outs[o]["drive"] != d for o in mine):
            bad.append("lane or drive label changed")
        if r["motor_unplugged"] != YES:
            bad.append("motor not confirmed unplugged")
        if d in L.SPREADS:
            limit, stop, peak = spread_drive(r, outs[d], bad), 0.0, None
        else:
            stop_g = num(r["planned_stop_g"])
            stop, peak = (stop_g or 0) * G, r["peak_g"]
            if not stop:
                bad.append("no planned stop")
            elif stop_g < 20:
                bad.append("planned stop is in grams. This looks like newtons")
            limit = long_drive(d, outs, c, stop, bad) if d in LONG else thumb_drive(d, lane, outs[d], stop, magnet, bad)
            if d in LONG and r["pulleys_free"] != YES:
                bad.append("both pulleys not confirmed free")
            if any(r[k] != NA for k in ("finger_lock_in", "spread_line_slack")):
                bad.append("lock and spread columns belong to the spread rows")
            if stop > limit + 1e-9:
                bad.append(f"planned stop {stop_g:.0f} g is over the limit of {math.floor(limit / G)} g")
            if peak:
                p, tip = num(peak), num(r["fingertip_g"])
                if p is None or p < 20:
                    bad.append("peak reading is not in grams")
                elif p * G > limit + 1e-9:
                    bad.append(f"peak {p:.0f} g went over the limit. Inspect the line and replace its link")
                elif p * G > stop + 1e-9:
                    bad.append("peak went over the planned stop")
                if d != "thumb_side" and tip is None:
                    bad.append("fingertip force not measured at the stop")
                if tip is not None and tip * G > L.TIP:
                    bad.append("fingertip over 5 N")
            elif r["fingertip_g"]:
                bad.append("fingertip reading without a peak reading")
        state = "HOLD" if bad else "DONE" if peak else "READY"
        result[d] = (state, math.floor(max(limit, 0) / G), bad)
    # The grip only works as a set: a finger must not be loaded while its own lock is unproven.
    for d in LONG:
        side = d.replace("_flex", "_side")
        if result[d][0] in ("READY", "DONE") and result[side][0] != "READY":
            result[d] = ("HOLD", result[d][1], [f"{side} is not ready: lock in and line slack first"])
    return result


def read_cards(path):
    if not path:
        return {}
    with open(path, newline="", encoding="utf-8-sig") as f:
        rows = list(csv.DictReader(f))
    with (L.GRIP / "equalizer/setup_template.csv").open(newline="") as f:
        want = list(csv.DictReader(f))
    if not rows or [r.get("field") for r in rows] != [r["field"] for r in want]:
        raise ValueError(f"{path}: rows differ from ../equalizer/setup_template.csv")
    cards = {f: {r["field"]: (r.get(f) or "").strip() for r in rows} for f in L.FINGERS}
    if any(cards[f]["serial"] != card.UNITS[f] for f in L.FINGERS):
        raise ValueError(f"{path}: serial numbers are not in their own columns")
    return cards


def check(drives, outputs, cards=None, magnet=None):
    d = load(drives, D_COLS, "drive", [n for n, _ in DRIVES])
    o = load(outputs, O_COLS, "output", list(L.tubes()))
    return judge(d, o, read_cards(cards), magnet)


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    s = a.add_subparsers(dest="job", required=True)
    s.add_parser("blank")
    c = s.add_parser("check")
    c.add_argument("drives")
    c.add_argument("outputs")
    c.add_argument("--card")
    c.add_argument("--magnet")
    q = a.parse_args()
    if q.job == "blank":
        here = Path(__file__).resolve().parent
        save(here / "drives_blank.csv", D_COLS, blank_drives())
        save(here / "outputs_blank.csv", O_COLS, blank_outputs())
        return 0
    try:
        res = check(q.drives, q.outputs, q.card, q.magnet)
    except (OSError, ValueError) as e:
        a.error(str(e))
    for d, (state, grams, bad) in res.items():
        note = "" if grams is None else "  spread line stays slack" if d in L.SPREADS else f"  stop at {grams} g or less"
        print(f"{d:12s} {state}{note}")
        for b in bad:
            print(f"             - {b}")
    ok = all(v[0] in ("READY", "DONE") for v in res.values())
    print("All ten ready for hand pulls, motors unplugged. This is not a rating." if ok else "Not ready.")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
