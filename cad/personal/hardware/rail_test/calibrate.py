"""Turn the marks on the paper into a palm stiffness correction.

    python calibrate.py readings.csv [--paper 230] [--mark-error 0.25] [--index 1.608]

readings.csv has the columns of readings_template.csv. a_mm and b_mm are read DOWN the strip. --paper is the measured
distance from foot face to paper, --index the palm-only prediction in mm per N to correct. Exits 1 if a check fails.
"""

import argparse
import csv
import json
import sys
from collections import defaultdict

import numpy as np

import rail

FOOT_ERROR, LOAD_ERROR = 0.04, 0.02      # how the foot is held (fe.json), weights and distances


def predicted(kind, paper=rail.SCALE_AT):
    """Skewer spread in mm per N at the assumed 1.44 GPa, from the same solver as the palm."""
    row = json.loads((rail.HERE / "fe.json").read_text())[kind]
    mean = (row["whole_foot"]["B_minus_A"] + row["lower_half"]["B_minus_A"]) / 2
    return mean * rail.spread_per_newton(1.0, scale_at=paper) / rail.spread_per_newton(1.0)


def analyse(rows, paper=rail.SCALE_AT, mark=0.25, index=1.608):
    """rows: dicts with coupon, face, load_g, minutes, a_mm, b_mm. Returns numbers and a list of problems."""
    runs, bad = defaultdict(list), []
    for r in rows:
        runs[r["coupon"], r["face"]].append([float(r[k]) for k in ("load_g", "minutes", "a_mm", "b_mm")])
    factor, noise, creep, table = defaultdict(list), [], [], {}
    for (name, face), v in sorted(runs.items()):
        kind, v = name.split("_")[0], np.array(v)
        if kind not in rail.RAILS:
            raise SystemExit(f"unknown coupon {name}")
        load, spread, short = v[:, 0] * rail.G, v[:, 3] - v[:, 2], v[:, 1] < 5
        x, y = load[short], spread[short]
        if len(set(x)) < 3 or x.min() > 0:
            bad.append(f"{name} face {face}: needs the empty reading and at least two weights")
            continue
        slope, zero = np.polyfit(x, y, 1)
        if slope <= 0:
            bad.append(f"{name} face {face}: B does not drop relative to A. Read both down the strip")
            continue
        f = slope / predicted(kind, paper)
        factor[name].append(f)
        noise.append(2**0.5 * mark / np.sqrt(((x - x.mean()) ** 2).sum()) / slope)
        table[f"{name}/{face}"] = {"mm_per_N": round(float(slope), 3), "times_prediction": round(float(f), 3)}
        if abs(y - zero - slope * x).max() > max(3 * mark, 0.1 * np.ptp(y)):
            bad.append(f"{name} face {face}: not a straight line. Look for a slipping foot or loose skewer")
        empty = y[x == 0]
        if len(empty) < 2:
            bad.append(f"{name} face {face}: no empty reading after unloading")
        elif abs(empty[-1] - empty[0]) > max(2 * mark, 0.1 * np.ptp(y)):
            bad.append(f"{name} face {face}: did not come back to its empty mark")
        for w, s in zip(load[~short], spread[~short]):
            if (x == w).any():
                creep.append((s - zero) / (y[x == w].mean() - zero))
    means = {k: float(np.mean(v)) for k, v in factor.items()}
    deep = [v for k, v in means.items() if k.startswith("deep")]
    old = [v for k, v in means.items() if k.startswith("old")]
    out = {"runs": table}
    if len(deep) < 2:
        return out, [*bad, "needs both deep coupons"]
    f = float(np.mean(deep))
    for k, v in factor.items():
        if len(v) < 2:
            bad.append(f"{k}: turn it over and repeat")
        elif np.ptp(v) > 0.15 * np.mean(v):
            bad.append(f"{k}: the two faces differ by more than 15 %")
    if np.ptp(deep) > 0.15 * f:
        bad.append("the two deep rails differ by more than 15 %: a print or setup problem, not a modulus")
    if not 0.5 < f < 2.5:
        bad.append("result is implausible for PETG: check newtons, distances and which way the rail lies")
    if not creep:
        bad.append("no 10 minute reading, so nothing here covers a held load")
    share = float(np.hypot.reduce([np.ptp(deep) / 2 / f, max(noise) / 2, FOOT_ERROR, LOAD_ERROR]))
    slow = max([1.0, *map(float, creep)])
    out |= {"modulus_for_screen_py_GPa": round(rail.E_ACROSS / f / 1000, 2),
            "deflection_factor": round(f, 2), "uncertainty": f"+-{share:.0%}",
            "ten_minute_creep_factor": round(slow, 2) if creep else None,
            "index_tip_mm_per_N": {"assumed": index, "corrected": round(index * f, 2),
                                   "plan_with": round(index * max(f * (1 + 2 * share), 1) * slow, 2)}}
    if old:
        ratio = float(np.mean(old)) / f
        out["old_over_deep_vs_model"] = round(ratio, 2)
        if not 0.85 < ratio < 1.15:
            bad.append("old and deep rails need different corrections: the wall and infill model is off, not only the modulus")
    else:
        bad.append("no old rail, so the wall and infill model is unchecked")
    return out, bad


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("csv")
    a.add_argument("--paper", type=float, default=rail.SCALE_AT)
    a.add_argument("--mark-error", type=float, default=0.25)
    a.add_argument("--index", type=float, default=1.608)
    q = a.parse_args()
    with open(q.csv, newline="") as f:
        rows = [r for r in csv.DictReader(f) if r["a_mm"].strip() and r["b_mm"].strip()]
    out, bad = analyse(rows, q.paper, q.mark_error, q.index)
    print(json.dumps(out, indent=1))
    print("\n".join("CHECK: " + b for b in bad) or "All checks pass. This is a stiffness correction, not a load rating.")
    return bool(bad)


if __name__ == "__main__":
    sys.exit(main())
