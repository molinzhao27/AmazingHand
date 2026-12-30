"""Judge a set of pull tests against the parts they must protect.

    python calibrate.py pulls.csv --working 8 [--weakest 26] [--module 1]

pulls.csv has the columns of pulls_template.csv. --working is the highest pull MEASURED at the desk in normal motion.
--weakest is the lowest pull at which any part of that line failed or slipped in your own tests. Without it the ceiling is
CEILING. Exits 1 if the setting is not usable. A pass describes these pulls only. It is not a safety rating.
"""

import argparse
import csv
import sys
from statistics import mean

CEILING = 12.0      # N at the desk while nothing has been tested to failure
OVER_WORK = 1.25    # lowest release over highest working pull
UNDER_WEAK = 0.5    # highest release over weakest part
PULLS, PLACES, SPREAD = 10, 3, 0.20


def judge(rows, working, weakest=None):
    """rows: (tab position, newton). Returns the numbers and a list of problems."""
    pulls = [n for _, n in rows]
    top = CEILING if weakest is None else UNDER_WEAK * weakest
    out = {"pulls": len(pulls), "places": len({p for p, _ in rows}), "allowed": (round(OVER_WORK * working, 2), round(top, 2))}
    bad = []
    if len(pulls) < PULLS or out["places"] < PLACES:
        bad.append(f"need at least {PULLS} pulls over {PLACES} tab positions")
    if out["allowed"][0] > out["allowed"][1]:
        bad.append("no usable window: lower the friction or strengthen the weakest part, do not raise the setting")
    if pulls:
        out |= {"lowest": min(pulls), "mean": round(mean(pulls), 2), "highest": max(pulls)}
        if min(pulls) <= 0:
            bad.append("a pull is zero or negative")
        else:
            if min(pulls) < out["allowed"][0]:
                bad.append("releases too early: screw the bolt out by one flat")
            if max(pulls) > out["allowed"][1]:
                bad.append("releases too late: screw the bolt in by one flat")
            if (max(pulls) - min(pulls)) / mean(pulls) > SPREAD:
                bad.append(f"spread over {SPREAD:.0%}: look for rubbing, a tilted bolt or a crooked line")
    return out, bad


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("csv")
    a.add_argument("--working", type=float, required=True)
    a.add_argument("--weakest", type=float)
    a.add_argument("--module")
    q = a.parse_args()
    with open(q.csv, newline="") as f:
        rows = [(d["tab_position_mm"], float(d["release_n"])) for d in csv.DictReader(f)
                if d["release_n"].strip() and (q.module is None or d["module"] == q.module)]
    out, bad = judge(rows, q.working, q.weakest)
    print(out)
    print("\n".join("NOT USABLE: " + b for b in bad) or "Usable with these numbers. Repeat after any change to the bolt, magnet, line or lid.")
    sys.exit(bool(bad))


if __name__ == "__main__":
    main()
