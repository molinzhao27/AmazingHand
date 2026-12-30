"""Judge a set of pull tests against the parts they must protect.

    python calibrate.py pulls.csv --working 8 [--weakest 26] [--module 1]

pulls.csv has the columns of pulls_template.csv. --working is the highest pull MEASURED at the desk in normal motion.
--weakest is the lowest pull at which any part of that line failed or slipped in your own tests. Without it the ceiling is
CEILING. Exits 1 if the setting is not usable. A pass describes these pulls only. It is not a safety rating.
"""

import argparse
import csv
import sys
import math
import json
from pathlib import Path
from statistics import mean

LIMITS = json.loads((Path(__file__).parent / "release.json").read_text())
STROKE = LIMITS["travel"]["useful"]
CEILING = 12.0  # N. A weaker measured part can only lower it.
OVER_WORK = 1.25  # lowest release over highest working pull
UNDER_WEAK = 0.5  # highest release over weakest part
PULLS, PLACES, SPREAD = 10, 3, 0.20


def judge(rows, working, weakest=None):
    """rows: (tab position, newton). Returns the numbers and a list of problems."""
    try:
        rows = [(float(p), float(n)) for p, n in rows]
    except (ValueError, TypeError):
        return {}, ["invalid test values"]
    if (
        not math.isfinite(working)
        or working <= 0
        or (weakest is not None and (not math.isfinite(weakest) or weakest <= 0))
    ):
        return {}, ["working and failure loads must be finite and positive"]
    if any(not (0 <= p <= STROKE) or not math.isfinite(n) for p, n in rows):
        return {}, [
            f"positions must span 0 to {STROKE:g} mm and release readings must be finite"
        ]
    pulls = [n for _, n in rows]
    low = OVER_WORK * working
    top = CEILING if weakest is None else min(CEILING, UNDER_WEAK * weakest)
    out = {
        "pulls": len(pulls),
        "places": len({p for p, _ in rows}),
        "allowed": (low, top),
    }
    bad = []
    if len(pulls) < PULLS or out["places"] < PLACES:
        bad.append(f"need at least {PULLS} pulls over {PLACES} tab positions")
    if low >= top:
        bad.append(
            "no usable window: lower the friction or strengthen the weakest part, do not raise the setting"
        )
    if pulls:
        out |= {
            "lowest": min(pulls),
            "mean": round(mean(pulls), 2),
            "highest": max(pulls),
        }
        if min(pulls) <= 0:
            bad.append("a pull is zero or negative")
        else:
            if min(pulls) < out["allowed"][0]:
                bad.append("releases too early: screw the bolt out by one flat")
            if max(pulls) > out["allowed"][1]:
                bad.append("releases too late: screw the bolt in by one flat")
            if (max(pulls) - min(pulls)) / mean(pulls) > SPREAD:
                bad.append(
                    f"spread over {SPREAD:.0%}: look for rubbing, a tilted bolt or a crooked line"
                )
    return out, bad


def read(file, module=None):
    rows = []
    groups = set()
    for d in csv.DictReader(file):
        m = d["module"].strip()
        if module is not None and module != m or not d["release_n"].strip():
            continue
        setting = tuple(
            float(d[k]) if d[k].strip() else None for k in ("bolt_flats", "recess_mm")
        )
        if not m or setting == (None, None):
            raise ValueError("record a module and the flats or recess for each reading")
        if any(
            x is not None and not 0 <= x <= limit
            for x, limit in zip(setting, (19, 3.2))
        ):
            raise ValueError("setting falls outside the bolt adjustment range")
        groups.add((m, *setting))
        rows.append((d["tab_position_mm"], d["release_n"]))
    if len(groups) > 1:
        raise ValueError(
            "use one module and one setting per test, select a module with --module"
        )
    return rows


def main():
    a = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    a.add_argument("csv")
    a.add_argument("--working", type=float, required=True)
    a.add_argument("--weakest", type=float)
    a.add_argument("--module")
    q = a.parse_args()
    try:
        with open(q.csv, newline="", encoding="utf-8-sig") as f:
            rows = read(f, q.module)
    except (OSError, KeyError, TypeError, AttributeError, ValueError) as e:
        a.error(f"check the test sheet ({e})")
    out, bad = judge(rows, q.working, q.weakest)
    print(out)
    print(
        "\n".join("NOT USABLE: " + b for b in bad)
        or "Usable with these numbers. Repeat after any change to the bolt, magnet, line or lid."
    )
    sys.exit(bool(bad))


if __name__ == "__main__":
    main()
