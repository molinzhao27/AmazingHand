"""Hand test of the thumb's swing cord: what to do next, from your readings. No motor, no bottle.

    python judge.py blank              writes readings_blank.csv
    python judge.py my_readings.csv    exit code 0 only if every bare-hand reading passes. The glove is judged separately

Grams are what the scale or the hung weight shows. See README.md for each step.
"""

import csv
import sys
from math import isfinite

import tune

SET_G = 2 * tune.CORD * 1000 / tune.G       # both tails together
ONE_G = SET_G / 2
FULL_G = ONE_G * tune.RISE
HOLD_G = ONE_G * (1 - tune.CASES["likely"]["fade"])
LONGER_MM = 100 * tune.LONGER
STOP_G = tune.LIMIT * 1000 / tune.G         # 4 N
PASS_G = 390.0                              # stays below 4 N with a 10 g scale
RANGE_G = (200.0, 300.0)                    # settings worth trying, both tails
COIN_G = 2.5                                # US cent
TRIES, HOME = 5, 10

FIELDS = ("reading", "value", "question")
CORD = [("cord_long_mm", f"Marks 100 mm apart under {ONE_G:.0f} g. How far apart under {FULL_G:.0f} g?"),
        ("cord_back_g", f"Take weight off until the marks are 100 mm apart again. Grams still hanging? Leave {ONE_G:.0f} g on for a day first")]
HAND = [("tails_g", "Grams hung on both tails while the clamp was tightened"),
        *[(f"out_{i}_g", "Bare, palm down: highest scale reading as the thumb reaches its seat") for i in range(1, TRIES + 1)],
        ("reached_seat", "Did it touch the seat every time? yes / no"),
        ("home_of_10", "Line let go at the seat: how many of 10 came fully home without a touch?"),
        ("home_with_coin", "The same with one US cent (2.5 g) taped on the thumb's end joint, of 10"),
        ("home_next_day_of_10", "Ten more after 24 hours at rest")]
GLOVE = [("glove_out_g", "Glove on: highest scale reading as the thumb reaches its seat. Stop at 400 g"),
         ("glove_reached_seat", "yes / no"), ("glove_home_of_10", "Glove on: how many of 10 came fully home?")]


def blank(path):
    with open(path, "x", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(FIELDS)
        w.writerows([k, "", q] for k, q in CORD + HAND + GLOVE)


def read(path):
    with open(path, newline="") as f:
        rows = [(r["reading"].strip(), (r["value"] or "").strip().lower()) for r in csv.DictReader(f)]
    names = [k for k, _ in rows]
    known = [k for k, _ in CORD + HAND + GLOVE]
    if sorted(names) != sorted(known):
        raise SystemExit("Keep every row of readings_blank.csv exactly once.")
    return dict(rows)


def number(r, key, low, high, bad):
    try:
        v = float(r[key])
    except ValueError:
        v = float("nan")
    if not isfinite(v) or not low <= v <= high:
        bad.append(f"{key}: missing or not between {low:g} and {high:g}")
        return None
    return v


def yes(r, key, bad):
    if r[key] not in ("yes", "no"):
        bad.append(f"{key}: write yes or no")
    return r[key] == "yes"


def judge(r):
    bad, say = [], []
    # 1. the cord alone
    long, back = number(r, "cord_long_mm", 90, 400, bad), number(r, "cord_back_g", 0, 400, bad)
    cord = None not in (long, back) and long >= LONGER_MM and back >= HOLD_G
    if long is not None and long < LONGER_MM:
        say.append("The cord is too stiff. Try a softer one, not a looser clamp.")
    if back is not None and back < HOLD_G:
        say.append("The cord gives up too much pull. Try another cord.")
    # 2. the bare hand
    tails = number(r, "tails_g", 50, 600, bad)
    pulls = [number(r, f"out_{i}_g", 20, 800, bad) for i in range(1, TRIES + 1)]
    home = [number(r, k, 0, HOME, bad) for k in ("home_of_10", "home_with_coin", "home_next_day_of_10")]
    seat = yes(r, "reached_seat", bad)
    top = None if None in pulls else max(pulls)
    light = top is not None and top <= PASS_G and seat
    returns = None not in home and min(home) == HOME
    if top is not None and top >= STOP_G:
        say.append("At or over 4 N. Do not pull that hard again.")
    if None not in (*pulls, tails, *home):
        if light and not returns:
            say.append(f"Tighten to about {min(tails * 1.1, RANGE_G[1]):.0f} g on both tails and repeat. The pull will rise too."
                       if tails < RANGE_G[1] else "Already at the top of the range. Reduce friction instead.")
        elif returns and not light:
            say.append(f"Loosen to about {max(tails * 0.9, RANGE_G[0]):.0f} g on both tails and repeat."
                       if tails > RANGE_G[0] else "Already at the bottom of the range. Reduce friction instead.")
        elif not returns and not light:
            say.append("No setting can fix both. Free the dowel, the tube and the cord path first. If that fails, set the thumb by hand.")
    bare = cord and light and returns and not bad
    # 3. the glove, only after the bare hand
    wrong = []
    if any(r[k] for k, _ in GLOVE):
        g, back_g = number(r, "glove_out_g", 20, 800, wrong), number(r, "glove_home_of_10", 0, HOME, wrong)
        ok = yes(r, "glove_reached_seat", wrong) and not wrong and g <= PASS_G and back_g == HOME
        glove = "pass" if ok and bare else "not judged, bare hand first" if ok else "fail, swing the thumb by hand before the glove goes on, or change the glove"
    else:
        glove = "not tested"
    return {"cord": "pass" if cord else "fail", "bare_hand": "pass" if bare else "fail", "glove": glove, "highest_pull_g": top, "missing": bad + wrong, "next": say}


def main(argv):
    if argv == ["blank"]:
        blank(tune.HERE / "readings_blank.csv")
        return 0
    if len(argv) != 1:
        raise SystemExit(__doc__)
    out = judge(read(argv[0]))
    for k, v in out.items():
        print(f"{k}: {v}")
    print("A pass is for this empty hand, by hand. It is not a load rating and gives no permission to connect power.")
    return 0 if out["bare_hand"] == "pass" and not out["glove"].startswith("fail") else 2


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
