"""Decides one run from the filled card.     python judge.py my_run.csv      (no argument writes a blank readings.csv)

Contact with the catch, the fence or the collar is never a hold. A control that fails gives no result.
"""

import csv
import sys
from math import atan2, isfinite, cos, degrees, hypot, radians
from pathlib import Path

HERE = Path(__file__).resolve().parent
SLIP, TILT, HOLD_S, BELOW = 2.0, 5.0, 30.0, 75.0   # limits of the test, grip centre above the base
GAP, GAP_TOL, CARD_ERR, STAIR = 3.0, 0.1, 0.1, 1.0  # stair gauge has 1 mm steps
GUARD_LOW = 13.0

YES = {  # reading: (question, what a "no" means)
    "plate_falls_empty": ("Empty plate drops onto all four pucks by itself?", "the plate sticks, so it can carry the bottle unseen"),
    "plate_lands": ("After lowering: press each plate corner with a pencil. Do all four stay put?", "the plate has not landed, so the gap is not real"),
    "sheet_held_before": ("Grip closed, plate still raised: is the paper under the bottle still held fast?", "the grip lifted the bottle, so zero is lost"),
    "sides_free": ("At the end: did a 1.5 mm card slide past the fence and collar all round?", "a guard touched the bottle and may have carried it"),
    "slack_falls": ("Last: fingers slack, thumb still held. Did the bottle come down onto the plate?", "the bottle is wedged, not gripped"),
}
CAUGHT = {"sheet_free_start": "Just after lowering: does the paper pull free?", "sheet_free_end": "After the hold: does the paper pull free?"}
NUMBERS = {
    "ladder_mm": "Thickness of the ten stacked cards, caliper", "bottle_height_mm": "Bottle height with cap",
    "bottle_mass_g": "Filled bottle on a kitchen scale", "hold_s": "Seconds from lowering to the end reading",
    "card_under_end_mm": "Thickest card that slides under the whole base after the hold",
    **{f"{a}_{b}_{t}_mm": f"{'Fence' if a == 'low' else 'Collar'}, {'your right' if b == 'side' else 'front'}: widest stair step that fits, {'plate raised' if t == 'zero' else 'after the hold'}"
       for t in ("zero", "end") for a in ("low", "top") for b in ("side", "front")},
}


def tilt_error(height):
    """Four readings, each up to one step short. Worst case on both axes."""
    return degrees(atan2(hypot(2 * STAIR, 2 * STAIR), height - 8 - GUARD_LOW))


def judge(r):
    """r: reading name to text. Returns the verdict and what led to it."""
    lost, n = [], {}
    for k in NUMBERS:
        try:
            n[k] = float(r[k])
            if not isfinite(n[k]):
                lost.append(f"{k} must be a finite reading")
        except (KeyError, TypeError, ValueError):
            lost.append(f"{k} is missing")
    said = {k: str(r.get(k) or "").strip().lower() for k in (*YES, *CAUGHT)}
    lost += [f"{k} needs yes or no" for k, v in said.items() if v not in ("yes", "no")]
    if lost:
        return {"result": "no result", "why": lost}
    why = [YES[k][1] for k in YES if said[k] == "no"]
    if abs(n["ladder_mm"] - GAP) > GAP_TOL:
        why.append("the card stack is not 3.0 mm")
    if not 184 <= n["bottle_height_mm"] <= 225:
        why.append("bottle height is outside 184 to 225 mm")
    if n["hold_s"] < HOLD_S:
        why.append("shorter than 30 s")
    if not 0 < n["bottle_mass_g"] <= 530:
        why.append("bottle mass is outside this fixture's 530 g limit")
    if not 0 <= n["card_under_end_mm"] <= n["ladder_mm"] + GAP_TOL:
        why.append("the space under the bottle is larger than the catch gap: read it again")
    if any(n[k] < 0 or n[k] > 24 for k in n if k.startswith(("low_", "top_"))):
        why.append("a stair reading is outside 0 to 24 mm")
    if why:
        return {"result": "no result", "why": why}
    span = n["bottle_height_mm"] - 8 - GUARD_LOW
    move = {(a, b): n[f"{a}_{b}_end_mm"] - n[f"{a}_{b}_zero_mm"] for a in ("low", "top") for b in ("side", "front")}
    lean = degrees(atan2(hypot(*(move["top", b] - move["low", b] for b in ("side", "front"))), span))
    err = tilt_error(n["bottle_height_mm"])
    foot = n["ladder_mm"] - n["card_under_end_mm"] + CARD_ERR       # the lowest foot has come down no more than this
    slip = foot + BELOW * (1 - cos(radians(min(lean + err, 90))))   # tipping lifts the middle of the base a little
    out = {"lowest_foot_down_at_most_mm": round(foot, 2), "slip_at_most_mm": round(slip, 2), "tilt_deg": round(lean, 1), "tilt_at_most_deg": round(lean + err, 1)}
    if "no" in (said["sheet_free_start"], said["sheet_free_end"]) or n["card_under_end_mm"] <= 0:
        return {"result": "caught, not held", "why": ["the bottle stood on the catch"], **out}
    if slip > SLIP or lean + err > TILT:
        return {"result": "not shown to hold", "why": [w for w, bad in (("slip may be over 2 mm", slip > SLIP), ("tilt may be over 5 degrees", lean + err > TILT)) if bad], **out}
    return {"result": f"held at the two recorded checks ({n['bottle_mass_g']:.0f} g, {n['hold_s']:.0f} s apart)", "why": ["not a load rating"], **out}


def blank():
    return [(k, "yes / no", "", q) for k, (q, _) in list(YES.items())[:3]] + [(k, "number", "", q) for k, q in NUMBERS.items()] + \
        [(k, "yes / no", "", q) for k, q in CAUGHT.items()] + [(k, "yes / no", "", q) for k, (q, _) in list(YES.items())[3:]]


def main(argv):
    if argv:
        print("Measurement log only. The current station procedure permits an empty bottle only. No load or power approval.")
        with open(argv[0], newline="") as h:
            out = judge({row["reading"]: row["value"] for row in csv.DictReader(h)})
        print("\n".join(f"{k}: {v}" for k, v in out.items()))
        return 0 if out["result"].startswith("held") else 2
    order = ["ladder_mm", "plate_falls_empty", "bottle_height_mm", "bottle_mass_g", *[k for k in NUMBERS if k.endswith("zero_mm")], "sheet_held_before", "plate_lands",
             "sheet_free_start", "hold_s", "sheet_free_end", "card_under_end_mm", *[k for k in NUMBERS if "_end_" in k and k[:3] in ("low", "top")], "sides_free", "slack_falls"]
    rows = {r[0]: r for r in blank()}
    assert set(order) == set(rows)
    with (HERE / "readings.csv").open("w", newline="") as h:
        w = csv.writer(h, lineterminator="\n")
        w.writerow(["reading", "kind", "value", "question"])
        w.writerows(rows[k] for k in order)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
