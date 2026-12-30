"""Travel, force and servo sweep for the six short lanes. Reads the project's own budget rows.   python travel.py

need = finger stroke + slack + play + line and sheath stretch + spring take-up + 0.5 for the link, at the pull that holds the finger.
have = (radius - 0.15) x (sweep - 8 degrees) - 0.5, as in shopping/budget/motion.py.
"""

import csv
import json
from math import degrees, exp, radians
from pathlib import Path

HERE = Path(__file__).resolve().parent
PERSONAL = HERE.parents[2]
RADIUS, OLD_RADIUS = 6.75, 5.0
RATE, PRELOAD, TAKE_UP, LIMIT = 0.473, 6.9, 1.5, 7.0  # ../short_lanes/spread.py, checked against it in check.py
SPARE, BARE_EXTRA = 1.0, 288.4 - 180.0                # the rack's straight run is longer than the budget's
AUTO = dict(raise_mm=0.9, payout_mm=1.5)              # optional ../autolock: lift the strut, then pay out below the pretension
SWEEPS = (150, 120)


def have(sweep, radius=RADIUS):
    return (radius - 0.15) * radians(sweep - 8) - 0.5


def sweep_for(need, radius=RADIUS, spare=SPARE):
    return degrees((need + spare + 0.5) / (radius - 0.15)) + 8


def rows():
    b = json.loads((PERSONAL / "hardware/layout/budget.json").read_text())
    out = []
    for q in csv.DictReader((PERSONAL / "shopping/budget/motion.csv").open()):
        c, case = q["channel"], q["case"]
        if q["candidate"] != "MG90S":
            continue
        h, a = b["channels"][case][c], b["assumptions"][case]
        F0, spread = float(q["force_N"]), not c.startswith("thumb")
        demand = h["hand_N"] * exp(a["mu"] * radians(h["hand_turn_deg"] + float(q["wrap_deg"])))
        F = max(demand, PRELOAD + TAKE_UP * RATE) if spread else F0
        take = (F - PRELOAD) / RATE if spread else 0.0
        fixed = h["geometric_mm"] + h["slack_mm"] + h["play_mm"] + 0.5
        stretch = (float(q["need_mm"]) - fixed - float(q["spring_mm"])) * F / F0 + F * BARE_EXTRA / a["EA_N"]
        need = fixed + stretch + take
        row = dict(case=case, lane=int(q["lane"]), line=c, finger_mm=h["geometric_mm"], pull_N=F, holds_stop_N=demand, take_up_mm=take, stretch_mm=stretch,
                   need_mm=need, min_loop_break_N=1.25 * F, old_spare_150_mm=have(150, OLD_RADIUS) - float(q["need_mm"]) - F0 * BARE_EXTRA / a["EA_N"])
        for s in SWEEPS:
            row[f"spare_{s}_mm"] = have(s) - need
        row["min_sweep_deg"] = sweep_for(need)
        if spread:
            auto = need + sum(AUTO.values())
            row |= {f"auto_spare_{s}_mm": have(s) - auto for s in SWEEPS} | dict(auto_min_sweep_deg=sweep_for(auto))
        out.append({k: round(v, 2) if isinstance(v, float) else v for k, v in row.items()})
    return out


def report():
    t = rows()
    spreads = [q for q in t if "auto_min_sweep_deg" in q]
    moving = 1.24e-3 * (4.6 + 2.6 + 0.9 + 1.0) * 9.81 + 0.004 * 9.81  # solid PETG sliders, cm3 x density, plus 4 g of steel, N
    return dict(
        status="Calculated on the project's assumed friction and stiffness. Nothing measured.",
        radius_mm=RADIUS, available_mm={s: round(have(s), 2) for s in SWEEPS}, rows=t,
        fine_control={q["line"]: dict(finger_mm=q["finger_mm"], drum_deg=round(degrees(q["finger_mm"] / RADIUS), 1),
                                      servo_steps_of_0p45_deg=round(degrees(q["finger_mm"] / RADIUS) / 0.45)) for q in t if q["case"] == "nominal"},
        autolock=dict(AUTO, status="optional, assessed only. Manual lock stays the build", ok_150_nominal=all(q["auto_spare_150_mm"] >= SPARE for q in spreads if q["case"] != "adverse"),
                      ok_120_nominal=all(q["auto_spare_120_mm"] >= SPARE for q in spreads if q["case"] != "adverse"),
                      short_150_adverse=[q["line"] for q in spreads if q["case"] == "adverse" and q["auto_spare_150_mm"] < SPARE],
                      slider_drag_at_friction_0p3_N=round(0.3 * moving, 2), must_be_below_N=0.3,
                      note="Drag is a weight estimate. Sheath and knot drag are unmeasured and add to it."))


def main():
    rep = report()
    (HERE / "travel.json").write_text(json.dumps(rep, indent=1) + "\n")
    print(rep["available_mm"], rep["autolock"])
    for q in rep["rows"]:
        print("%-9s %-11s pull %5.2f take %4.2f need %5.2f | old %5.2f | 150: %5.2f 120: %5.2f min %5.1f | auto %s %s %s" % (
            q["case"], q["line"], q["pull_N"], q["take_up_mm"], q["need_mm"], q["old_spare_150_mm"], q["spare_150_mm"], q["spare_120_mm"], q["min_sweep_deg"],
            q.get("auto_spare_150_mm", "-"), q.get("auto_spare_120_mm", "-"), q.get("auto_min_sweep_deg", "-")))


if __name__ == "__main__":
    main()
