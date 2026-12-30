"""Turn bench readings into spring, sheath, cord and finger settings. mm, N, deg.

    python calibrate.py spring  spring.csv                     # weights on the lane -> calibration.json
    python calibrate.py sheath  sheath.csv                     # friction coefficient and tension band
    python calibrate.py cord    cord.csv  --digit index        # does this cord hold a stable curve, at which bias
    python calibrate.py screen                                 # the cord test on published TPU data, no bench needed
    python calibrate.py finger  finger.csv --digit index --bias 2 [--k K0 K1 K2] [--up side|palm_down|palm_up]

Empty tables with the right headers are in templates/. shuttle_mm and anchor_mm are the two scale readings at the hook
marks. Without calibration.json the catalogue spring is used and the output says so.
"""

import argparse
import csv
import json
from math import radians
from pathlib import Path

import numpy as np

from mechanics import HERE, SPRING, fingers

CAL = HERE / "calibration.json"
UP = {"side": (0, 0), "palm_down": (0, 1), "palm_up": (0, -1)}
MARGIN = 1.5  # cord stiffness over the least stable stiffness that counts as usable
POSTS = 2.0  # both hook screws' radii: loop-to-loop length = distance between marks + this


def read(path):
    with open(path, newline="") as fh:
        rows = [{k: v.strip() for k, v in r.items() if k} for r in csv.DictReader(fh) if any((v or "").strip() for v in r.values() if v)]
    if not rows:
        raise SystemExit(f"{path}: no readings yet")
    return rows


def num(rows, key):  # one column
    return np.array([float(r[key]) for r in rows])


def catalogue():
    return dict(a=SPRING["initial"] + SPRING["rate"] * (POSTS - SPRING["free"]), b=SPRING["rate"], source="catalogue, not calibrated")


def spring_cal(path=CAL):
    return json.loads(Path(path).read_text()) if Path(path).exists() else catalogue()


def tension(rows, cal):
    if rows[0].get("force_n"):
        return num(rows, "force_n")
    t = cal["a"] + cal["b"] * (num(rows, "anchor_mm") - num(rows, "shuttle_mm"))
    return np.where(t > SPRING["initial"] * 0.5, t, 0.0)  # closed coils: the reading means nothing


def fit_spring(rows):
    """N = a + b * (anchor - shuttle), from hanging weights on the shuttle's line."""
    x, f = num(rows, "anchor_mm") - num(rows, "shuttle_mm"), num(rows, "mass_g") * 9.80665e-3
    b, a = np.polyfit(x, f, 1)
    err = float(abs(a + b * x - f).max())
    return dict(a=float(a), b=float(b), worst_error_n=round(err, 3), readings=len(rows), source="bench weights",
                ok=bool(err < 0.1 and abs(b / SPRING["rate"] - 1) < 0.2))


def fit_sheath(rows):
    """Capstan: ln(desk/finger) = mu * bend while the desk end pulls in, minus that while it pays out."""
    sign = np.array([1 if r["dir"] == "in" else -1 for r in rows])
    y, phi = sign * np.log(num(rows, "desk_n") / num(rows, "finger_n")), np.radians(num(rows, "bend_deg"))
    mu = float((y * phi).sum() / (phi * phi).sum())
    return dict(mu=round(mu, 3), band_at_180deg_and_2N=[round(2 * np.exp(s * mu * np.pi), 2) for s in (-1, 1)])


def cord_curve(rows, cal):
    """Mean loading/unloading tension against strain, on a common strain grid."""
    length, base = float(rows[0]["relaxed_mm"]), float(rows[0]["zero_shuttle_mm"])
    e, t = (num(rows, "shuttle_mm") - base) / length, tension(rows, cal)
    up = np.array([r["dir"] == "load" for r in rows])
    if up.all() or not up.any():
        raise SystemExit("need both load and unload readings")
    grid = np.linspace(0, min(e[up].max(), e[~up].max()), 41)
    curve = [np.interp(grid, np.r_[0, np.sort(e[s])], np.r_[0, t[s][np.argsort(e[s])]]) for s in (up, ~up)]
    mean = np.maximum.accumulate((curve[0] + curve[1]) / 2)
    return grid, mean, float(np.trapezoid(curve[0] - curve[1], grid) / np.trapezoid(curve[0], grid))


def cord_fit(f, bias, grid, mean):
    """Per joint: relaxed length that balances `bias` at rest, stability margin and tension over the joint range."""
    out = []
    for j, a in enumerate(f.rest):
        need = bias * f.ratio(j, a)
        if need >= mean[-1]:
            return None
        e = float(np.interp(need, mean + np.arange(len(mean)) * 1e-9, grid))
        at_rest = f.span[j] + f.at("stretch", j, a)
        l0 = at_rest / (1 + e)
        h = max(0.02, grid[1])
        lo, hi = max(e - h, 0), min(e + h, grid[-1])
        slope = (np.interp(hi, grid, mean) - np.interp(lo, grid, mean)) / (hi - lo) / l0
        full = (f.span[j] + f.at("stretch", j, f.max[j])) / l0 - 1
        out.append(dict(joint=j, cord_n_at_rest=round(need, 2), relaxed_mark_gap_mm=round(l0, 1), gap_when_straight_mm=round(f.span[j], 1),
                        stretch_when_straight_mm=round(f.span[j] - l0, 1), k_n_per_mm=round(float(slope), 3),
                        margin=round(float(slope / need / f.kappa(j, a)), 2), strain_at_full=round(full, 2),
                        full_range_measured=bool(full <= grid[-1])))
    return out


def judge_cord(f, rows, cal):
    grid, mean, loss = cord_curve(rows, cal)
    good = []
    for b in np.arange(0.25, 4.01, 0.25):
        r = cord_fit(f, b, grid, mean)
        if r and all(q["margin"] >= MARGIN and q["stretch_when_straight_mm"] > 0.3 for q in r):
            good.append(float(b))
    pick = max(good) if good else None
    return dict(cord=rows[0]["cord"], hysteresis_share=round(loss, 2), usable_bias_n=[min(good), pick] if good else None,
                settings=cord_fit(f, pick, grid, mean) if good else None)


def screen(area):
    """Published stress at 20 and 100 % (BASF Elastollan range chart, first pull) through the same cord test."""
    out = {}
    for grade, (s20, s100) in {"85A": (2.5, 6), "90A": (5, 9), "95A": (6, 10)}.items():
        rows = [dict(cord=grade, relaxed_mm="100", zero_shuttle_mm="0", dir=d, shuttle_mm=str(100 * e), force_n=str(np.interp(e, (0, .2, 1), (0, s20, s100)) * area))
                for d in ("load", "unload") for e in np.linspace(0.02, 1, 50)]
        out[grade] = {n: judge_cord(f, rows, catalogue())["usable_bias_n"] for n, f in fingers().items()}
    return out


def judge_finger(f, rows, cal, bias, up, k):
    t = tension(rows, cal)
    ang = np.array([[float(r[c]) for c in ("mcp_deg", "pip_deg", "dip_deg")[: f.n]] for r in rows])
    pull = np.array([f.pull(a) for a in ang])
    x = num(rows, "shuttle_mm")
    zero = float(np.median(x - pull))  # shuttle reading with the digit straight
    out = dict(line_error_mm=np.round(x - pull - zero, 2).tolist(), shuttle_when_straight_mm=round(zero, 1), tension_n=np.round(t, 2).tolist())
    near = np.argsort(abs(t - bias))[:4]
    grav, tips = f.gravity(f.rest, up), []
    for j in range(f.n):
        have = []
        for i in near:
            if not 1 < ang[i, j] < f.max[j] - 1:
                continue  # resting on a stop: the lines need not balance
            g = f.gravity(ang[i], up)[j]
            now = t[i] * f.ratio(j, ang[i, j]) + g / f.at("arm_e", j, ang[i, j])
            have.append(now + k[j] * (f.at("stretch", j, f.rest[j]) - f.at("stretch", j, ang[i, j])))
        want = bias * f.ratio(j, f.rest[j]) + grav[j] / f.at("arm_e", j, f.rest[j])
        if not have:
            tips.append(dict(joint=j, note="on a stop in every reading near this bias: change its cord by 1 mm and repeat"))
            continue
        tips.append(dict(joint=j, rest_deg=float(f.rest[j]), seen_deg=round(float(ang[near, j].mean()), 1), cord_n_at_rest_angle=round(float(np.mean(have)), 2),
                         cord_n_wanted=round(want, 2), shorten_cord_mm=round((want - float(np.mean(have))) / k[j], 2)))
    out["cords"] = tips
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("what", choices=("spring", "sheath", "cord", "finger", "screen"))
    p.add_argument("csv", nargs="?", help="readings; for screen, not needed")
    p.add_argument("--digit", default="index", choices=("index", "middle", "ring", "little", "thumb"))
    p.add_argument("--bias", type=float, default=2.0)
    p.add_argument("--up", default="side", choices=UP)
    p.add_argument("--k", type=float, nargs="+", help="cord N/mm per joint, from the cord test")
    a = p.parse_args()
    if a.what == "screen":
        for name, area in (("1.0 mm round", np.pi / 4), ("0.8 x 0.8 mm printed", 0.64)):
            print(name, "usable bias, N:", json.dumps(screen(area)))
        return
    if not a.csv:
        p.error("give the CSV with the readings")
    rows, cal, f = read(a.csv), spring_cal(), fingers()[a.digit]
    if a.what == "spring":
        out = fit_spring(rows)
        if out["ok"]:
            CAL.write_text(json.dumps(out, indent=1) + "\n")
        else:
            out["note"] = "more than 20 % from the catalogue rate or 0.1 N scatter: not saved, check for rubbing"
    elif a.what == "sheath":
        out = fit_sheath(rows)
    elif a.what == "cord":
        names = dict.fromkeys(r["cord"] for r in rows)
        out = [judge_cord(f, [r for r in rows if r["cord"] == n], cal) for n in names]
    else:
        k = a.k or f.cords(a.bias, 4.0)[0]
        out = judge_finger(f, rows, cal, a.bias, UP[a.up], k)
        out["cord_k_used"] = [round(float(v), 2) for v in k] + ([] if a.k else ["assumed, give --k"])
    print(json.dumps(out, indent=1))
    if a.what in ("cord", "finger"):
        print("spring:", cal["source"])


if __name__ == "__main__":
    main()
