"""How well the returns of law.json hold the wanted postures, and what throws them off. Writes report.json and motion.csv.

    python check.py            about 15 s on four cores

"at the same travel" means the desk drive stands where it would for the nominal pose, and only the named thing changes.
"""

import csv
import json
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy

import design as d  # first: it limits the maths threads
import coupled as c
import numpy as np

PIN = 0.2 * 1.0  # N mm per N on a hinge: PETG on a 2 mm steel pin, friction coefficient 0.2 assumed
CARRIAGE_DRAG = 0.2  # N left on the lines at full pay-out, as assumed by the desk mechanism
FAN = dict(index=72.33, middle=81.03, ring=70.73, little=62.92)  # old desk sheaths, layout/layout.json


def pose(f, r, target):
    return dict(angles_deg=np.round(r["angles_deg"], 1), error_deg=np.round(r["angles_deg"] - f.q[target], 1),
                tip_mm=round(f.off(r["angles_deg"], target), 1), carriage_N=round(r["carriage_N"], 2))


def nearest(f, target, pulls, **kw):
    """The free pose closest to a target while the pull rises through the given values."""
    best, q = (np.inf, None, None), None
    for F in pulls:
        q, _ = f.solve(F=F, start=q, report=False, **kw)
        best = min(best, (f.off(q, target), F, tuple(q)))
    return dict(angles_deg=np.round(best[2], 1), error_deg=np.round(np.array(best[2]) - f.q[target], 1), tip_mm=round(best[0], 1), carriage_N=round(float(best[1]), 2))


def nominal(f, F0, F1):
    out = {p: pose(f, f.solve(F=F, start=f.q[s]), p) for p, F, s in (("rest", F0, "straight"), ("fist", F1, "rest"))}
    out["rest_reached_from_fist_side"] = pose(f, f.solve(F=F0, start=f.q["fist"]), "rest")
    out["straight_worst_way_up"] = max((pose(f, f.solve(u, F=CARRIAGE_DRAG, mu=-f.mu, start=f.q["rest"]), "straight") for u in c.ORIENTATIONS), key=lambda r: r["tip_mm"])
    out["curl_best"] = nearest(f, "curl", np.arange(F0, F1, 0.1))
    out["bottle_approach_best"] = nearest(f, "bottle", np.arange(F0 - 1, F1, 0.1))
    return out


def turned(f, F, target, cord):
    x = f.travel(f.q[target], F)
    return {u: pose(f, f.solve(u, x=x, cord=cord), target) for u in c.ORIENTATIONS}


def worst(rows):
    return max(r["tip_mm"] for r in rows.values())


def pin_drag(f, q, F):
    """Dry friction of each hinge while closing."""
    r = np.radians(q)
    main = f.share[0] * F * np.exp(-f.mu * (f.sheath[0] + f.w0 + sum(t(a) for t, a in zip(f.turn, r))))
    load = main + f.force(q)
    load[0] += f.share[1] * F * np.exp(-f.mu * (f.sheath[1] + f.assist_turn(r[0])))
    return PIN * load


def variants(name, law, inputs, F0, F1, x):
    """One change at a time, same travel, hinges upright."""
    j = law["fingers"][name]["joints"]
    rate, free = (np.array([j[k][v] for k in c.JOINTS]) for v in ("rate_N_per_mm", "free_length_mm"))
    ea, out = rate * free, {}

    def scaled(key, by):
        i = deepcopy(inputs)
        v = i["fingers"][name][key]
        i["fingers"][name][key] = v * by if np.ndim(v) == 0 else [[a, b * by] for a, b in v]
        return c.Finger(name, i).set(rate, free)

    cases = {f"{label}_{by - 1:+.0%}": scaled(key, by) for label, key in (("assist_arm", "assist_arm_mm"), ("dip_arm", "dip_arm_ratio")) for by in (0.9, 1.1)}
    for s in (0.05, -0.05):
        i = deepcopy(inputs)
        i["equalizer"]["assist_share"] += s
        cases[f"assist_share_{s:+.2f}"] = c.Finger(name, i).set(rate, free)
    base = c.Finger(name, inputs)
    for by in (0.9, 1.1):
        g = c.Finger.__new__(c.Finger)
        g.__dict__.update(base.__dict__)
        cases[f"strip_stiffness_{by - 1:+.0%}"] = g.set(rate * by, free)
    for k, joint in enumerate(c.JOINTS):
        g = c.Finger.__new__(c.Finger)
        g.__dict__.update(base.__dict__)
        l = free.copy()
        l[k] += 0.2
        cases[f"{joint}_mark_0.2mm_loose"] = g.set(ea / l, l)
    for label, g in cases.items():
        out[label] = {p: pose(g, g.solve(x=x[p]), p) for p in ("rest", "fist")}
    return out


def retuned(name, law, inputs):
    """Trim on a made-up finger that differs from the design. Checks the method, not the hand."""
    i = deepcopy(inputs)
    i["friction"]["mu"] = 0.21
    v = i["fingers"][name]["assist_arm_mm"]
    i["fingers"][name]["assist_arm_mm"] = v * 1.1 if np.ndim(v) == 0 else [[a, 1.1 * b] for a, b in v]
    real, P = d.load(name, law, i), law["fingers"][name]["pulls"]
    read = {}
    for p in ("rest", "fist"):  # change the pull until every joint is clear of its stops, then read
        F = P[p]["carriage_N"]
        for g in sorted(np.arange(0.7, 2.0, 0.05), key=lambda g: abs(g - 1)):
            q = real.solve(F=F * g)["angles_deg"]
            if np.all(q > real.lo + 1.5) and np.all(q < real.hi - 1.5):
                read[p] = (q.round(0), F * g)  # a protractor reads whole degrees
                break
    before = {p: pose(real, real.solve(F=P[p]["carriage_N"]), p) for p in read}
    t = d.trim(name, read, law, inputs)
    real.set(t["rate_N_per_mm"], t["free_length_mm"])
    after = {p: pose(real, real.solve(F=P[p]["carriage_N"], start=real.q[p]), p) for p in read}
    return dict(case="friction 0.21 and assist arm +10%, angles read to 1 degree", readings_carriage_N={p: round(float(v[1]), 2) for p, v in read.items()}, before=before, after=after,
                mark_change_mm=np.round(t["mark_change_mm"], 2), strip_stiffness_change_pct=np.round(t["EA_change_pct"], 0))


def one_strip(f, inputs, F0, F1):
    """A single printed strip cannot be thin enough at the fingertip. Use the thinnest section there, marked to suit rest."""
    lo = inputs["design"]["area_mm2"][0] * inputs["design"]["assumed_MPa"]
    span, arm = (v[2] for v in f.returns(f.q["rest"]))
    need = f.resist(f.q["rest"])[2] / arm
    free, rate = f.free.copy(), f.rate.copy()
    free[2] = span / (1 + need / lo)
    rate[2] = lo / free[2]
    g = c.Finger.__new__(c.Finger)
    g.__dict__.update(f.__dict__)
    g.set(rate, free)
    left = (g.resist(g.q["straight"]) - d.own_weight(g, "straight"))[2]
    return dict(rest=pose(g, g.solve(F=F0), "rest"), fist=pose(g, g.solve(F=F1), "fist"), fist_best=nearest(g, "fist", np.arange(F1, 13.8, 0.2)),
                dip_opening_torque_beyond_weight_Nmm=round(float(left), 2))


def before(name, inputs):
    """The matched returns now in elastic/balanced, on the line they were made for and on the new drive."""
    s = json.loads((c.ROOT / "elastic/balanced/screen.json").read_text())["digits"][name]["spans"]
    force = np.array([[r[k] for r in s] for k in ("rest_N", "fist_N")])
    i = deepcopy(inputs)
    i["equalizer"].update(assist_share=1e-9, multiplier=1.0, efficiency=1.0)
    i["fingers"][name].update(dip_arm_ratio=1.0, main_sheath_turn_deg=FAN[name])
    out, pulls = {}, np.arange(1.0, 13.81, 0.2)
    for label, x in (("old_single_line", i), ("new_drive", inputs)):
        f = c.Finger(name, x)
        f.fit(*(n * f.returns(f.q[p])[1] for n, p in zip(force, ("rest", "fist"))))
        out[label] = {p: nearest(f, p, pulls) for p in ("rest", "fist")}
        F = out[label]["rest"]["carriage_N"]
        out[label]["rest_turned_worst_tip_mm"] = worst(turned(f, F, "rest", c.strap.NONE))
    return out


def motion(f, F0, F1):
    rows = []
    x0, x1 = f.travel(f.q["straight"], 0.0), f.travel(f.q["fist"], F1)
    for stroke, mu, xs in (("close", f.mu, np.linspace(x0, x1, 25)), ("open", -f.mu, np.linspace(x1, x0, 25))):
        q = f.q["straight"] if stroke == "close" else f.q["fist"]
        for x in xs:
            r = f.solve(x=x, mu=mu, start=q)
            q = r["angles_deg"]
            rows.append([f.n, stroke, round(f.inputs["equalizer"]["multiplier"] * (x - f.travel(f.q["rest"], F0)), 3), round(r["carriage_N"] / f.per_drum, 3), *np.round(q, 2)])
    close = np.array([r[4:] for r in rows if r[1] == "close"])
    back = np.array([r[4:] for r in rows if r[1] == "open"])[::-1]
    return rows, dict(largest_step_deg=round(float(np.abs(np.diff(close, axis=0)).max()), 1),
                      runs_backward_deg=round(float(-min(0, np.diff(close, axis=0).min())), 1),
                      open_minus_close_worst_deg=np.round(np.abs(back - close).max(axis=0), 1),
                      ends_open_deg=np.round(back[0], 1))


def study(name, law):
    inputs = law["inputs"]
    f = d.load(name, law, inputs)
    F0, F1 = (law["fingers"][name]["pulls"][p]["carriage_N"] for p in ("rest", "fist"))
    x = {p: f.travel(f.q[p], F) for p, F in (("rest", F0), ("fist", F1))}
    cord = c.strap.fitted_for(name)
    lo, hi = inputs["friction"]["mu_low_high"]
    tie = cord.force(f.f.tie(f.q["bottle"]) - f.f.l0)
    ways = {(p, k): turned(f, F, p, v) for p, F in (("rest", F0), ("fist", F1)) for k, v in (("free", c.strap.NONE), ("check_cord", cord))}
    rows, moved = motion(f, F0, F1)
    paid = [(f.off(f.solve(x=v, mu=-f.mu, start=f.q["curl"], report=False)[0], "rest"), v) for v in np.linspace(x["rest"] - 1.5, x["rest"] + 1.0, 26)]
    drag = {p: pin_drag(f, f.q[p], F) for p, F in (("rest", F0), ("fist", F1))}
    r = dict(
        nominal=nominal(f, F0, F1),
        turned_over={f"{p}_{k}": v for (p, k), v in ways.items()},
        worst_turned_tip_mm={f"{p}_{k}": worst(v) for (p, k), v in ways.items()},
        check_cord_at_bottle=dict(pull_N=tie, opening_torque_Nmm=np.round(tie * f.f.tie.arms(f.q["bottle"]), 1)),
        friction={**{f"mu_{m}": {p: pose(f, f.solve(x=x[p], mu=m), p) for p in x} for m in (lo, hi)},
                  "rest_on_the_way_open_same_travel": pose(f, f.solve(x=x["rest"], mu=-f.mu, start=f.q["curl"]), "rest"),
                  "rest_on_the_way_open_best_travel": pose(f, f.solve(x=min(paid)[1], mu=-f.mu, start=f.q["curl"]), "rest"),
                  "hinge_pins": {p: dict(drag_Nmm=np.round(v, 2)) | pose(f, f.solve(x=x[p], extra=-v), p) for p, v in drag.items()}},
        one_change=variants(name, law, inputs, F0, F1, x),
        trim_method=retuned(name, law, inputs),
        one_printed_strip=one_strip(f, inputs, F0, F1),
        present_returns=before(name, inputs),
        motion=moved)
    return name, r, rows


def main():
    law = json.loads((c.HERE / "law.json").read_text())
    with ProcessPoolExecutor(4) as pool:
        out = list(pool.map(study, c.FINGERS, [law] * 4))
    # The same springs on the angle-dependent leverage of the drafts
    draft = c.read(c.HERE / "inputs_draft_cad.json")
    other = {}
    for n in c.FINGERS:
        f = d.load(n, law, draft)
        other[n] = {p: nearest(f, p, np.arange(1.0, 9.0, 0.1)) for p in ("rest", "fist")}
    c.loaded.write(c.HERE / "report.json", dict(
        status=law["status"], inputs=law["inputs"]["label"], angles="MCP, PIP, DIP in degrees. tip_mm: fingertip distance from the wanted posture.",
        fingers={n: r for n, r, _ in out}, these_springs_on_draft_cad_leverage=other))
    with (c.HERE / "motion.csv").open("w", newline="") as fh:
        w = csv.writer(fh, lineterminator="\n")
        w.writerow(["finger", "stroke", "drum_travel_from_rest_mm", "drum_N", "mcp_deg", "pip_deg", "dip_deg"])
        w.writerows(r for _, _, rows in out for r in rows)
    show = lambda r: f"{np.asarray(r['angles_deg'])} {r['tip_mm']} mm @{r['carriage_N']}"
    for n, r, _ in out:
        print(n)
        for k, v in r["nominal"].items():
            print("  ", k, show(v))
        print("   turned", r["worst_turned_tip_mm"], "cord at bottle", r["check_cord_at_bottle"])
        for k, v in r["friction"].items():
            print("  ", k, show(v) if "tip_mm" in v else {p: show(q) for p, q in v.items()})
        for k, v in r["one_change"].items():
            print("  ", k, {p: show(q) for p, q in v.items()})
        t = r["trim_method"]
        print("   trim", {p: (show(t["before"][p]), show(t["after"][p])) for p in t["before"]}, t["mark_change_mm"], t["strip_stiffness_change_pct"])
        print("   strip", {k: show(v) if isinstance(v, dict) else v for k, v in r["one_printed_strip"].items()})
        print("   present", {a: {p: show(q) if isinstance(q, dict) else q for p, q in b.items()} for a, b in r["present_returns"].items()})
        print("  ", r["motion"], "draft leverage", {p: show(q) for p, q in other[n].items()})


if __name__ == "__main__":
    main()
