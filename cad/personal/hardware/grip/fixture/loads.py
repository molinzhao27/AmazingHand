"""What to hang, what the bottle really feels, and a judge for the readings. Plain arithmetic.

    python loads.py                    writes loads.json and a blank readings.csv
    python loads.py my_readings.csv    judges a filled copy, exit code 0 only for three good holds

Every friction number here is a guess until the calibrate rows are filled in.
"""

import csv
import json
import sys
from math import radians, isfinite
from pathlib import Path

HERE = Path(__file__).resolve().parent
G = 9.81
BOTTLE_G, SLED_G = 530.0, 170.0        # sled: plank, two saddles, two posts, screws. Weigh yours
LOAD = BOTTLE_G / 1000 * G             # 5.20 N
CAP = {"main": 8.0, "assist": 5.0, "thumb": 8.0}  # N on the line. Assist stays at 5 until its printed lip has passed more on its own coupon
MU_PIN, PIN_R, WHEEL_R = 0.3, 1.5, 12.0
MU_ROLL = (0.005, 0.03)                # glass marbles on smooth or rough ply
MU_SLIDE = 0.35                        # ply on printed glides
LEVEL = 0.3                            # deg, a phone level
SLIP_MM, HOLD_S = 2.0, 30
STROKE = {"thumb_side": 5.3, "thumb_flex": 6.6, "index_flex": 7.0, "index_assist": 2.2, "middle_flex": 7.0, "middle_assist": 2.2,
          "ring_flex": 7.0, "ring_assist": 2.2, "little_flex": 7.0, "little_assist": 2.2}  # mm, index from ../first_print, thumb from ../short_lanes


def kind(line):
    return "assist" if line.endswith("assist") else "thumb" if line.startswith("thumb") else "main"


def wheel_loss():
    """Share of the pull lost over one wheel that turns the line by 90 degrees."""
    return 2**0.5 * MU_PIN * PIN_R / WHEEL_R


STAGES = [{"stage": i, "name": n, "main": m, "assist": a, "thumb": t} for i, n, m, a, t in
          ((1, "feel", 200, 200, 200), (2, "half", 350, 350, 350), (3, "planned split", 480, 460, 600), (4, "at the caps", 740, 460, 740))]


def weights(stage):
    return {n: stage[kind(n)] for n in STROKE}


def most(grams):
    """Highest line pull, while a finger is pushed open and lifts the weight."""
    return grams / 1000 * G / (1 - wheel_loss())


def needed(friction, load=LOAD):
    """Grams on the pull line so that `load` reaches the bottle."""
    return 1000 * (load + friction) / (G * (1 - wheel_loss()))


def checks():
    w = (BOTTLE_G + SLED_G) / 1000 * G
    roll, tilt = [m * w for m in MU_ROLL], w * radians(LEVEL)
    peak = {k: round(max(most(s[k]) for s in STAGES), 2) for k in CAP}
    yield "line_caps", all(peak[k] <= CAP[k] for k in CAP), {"highest_pull_N": peak, "caps_N": CAP}
    share = (roll[1] + tilt) / LOAD
    yield "sled_correction_is_small", share < 0.06, {
        "rolling_N": [round(v, 3) for v in roll], "out_of_level_N": round(tilt, 3), "share_of_load": round(share, 3),
        "wheel_loss_share": round(wheel_loss(), 3), "first_guess_g": [round(needed(r)) for r in roll]}
    yield "plain_sliding_would_not_do", 0.3 * w / LOAD > 0.3, {"hidden_by_a_sled_without_marbles_N": round(0.3 * w, 2)}


FIELDS = ["test", "pull_g", "scale_N", "slide_mm", "seconds", "stage", "track_shim_mm", "wrap", "clear_of_stops", "seated", "notes"]
BLANK = [dict(test="calibrate", pull_g=g) for g in (100, 200, 300, 400, 500, 600)]
BLANK += [dict(test="empty_forward"), dict(test="empty_back"), dict(test="slack_hand", stage=0)]
BLANK += [dict(test="slip", stage=s, track_shim_mm=0, wrap="plain") for s in (1, 2, 3)]
BLANK += [dict(test="slip", stage=3, track_shim_mm=0.6, wrap="plain"), dict(test="slip", stage=3, track_shim_mm=0, wrap="slick")]
BLANK += [dict(test="hold", stage=3, track_shim_mm=0, wrap="plain")] * 3


def number(row, key):
    try:
        return float(row[key])
    except (TypeError, ValueError, KeyError):
        return None


def calibration(rows):
    p = [(number(r, "pull_g"), number(r, "scale_N")) for r in rows if r["test"] == "calibrate"]
    p = [q for q in p if None not in q]
    if len({q[0] for q in p}) < 4:
        raise SystemExit("Fill in at least four different calibrate rows first.")
    mx, my = (sum(v) / len(p) for v in zip(*p))
    slope = sum((a - mx) * (c - my) for a, c in p) / sum((a - mx) ** 2 for a, _ in p)
    lost = slope * mx - my
    return slope, lost, max(abs(slope * a - lost - c) for a, c in p)


def judge(rows):
    slope, lost, worst = calibration(rows)

    def pull(row):
        return slope * number(row, "pull_g") - lost

    def pick(test, **want):
        return [r for r in rows if r["test"] == test and number(r, "pull_g") is not None
                and all(r["wrap"] == v if k == "wrap" else number(r, k) == v for k, v in want.items())]

    bad = []
    for row in rows:
        for key in ("pull_g", "scale_N", "seconds", "slide_mm", "track_shim_mm", "stage"):
            if str(row.get(key) or "").strip():
                value=number(row,key)
                if value is None or not isfinite(value) or value<0:
                    bad.append(f"{row['test']} has an invalid {key}")
        if row.get("test") in ("slip","hold") and number(row,"pull_g") is not None and number(row,"stage") not in range(1,5):
            bad.append("Use only the four listed weight stages")
    if not all(isfinite(a) for a in (slope, lost, worst)) or slope<=0:
        return {"result":"no result, fix the controls","controls":["calibration must rise with added weight"]}
    out = {"newton_per_gram": round(slope, 5), "lost_N": round(lost, 3), "fit_error_N": round(worst, 3), "grams_for_5.20_N": round((LOAD + lost) / slope)}
    if not (0.75 * G / 1000 < slope < 1.02 * G / 1000 and -0.1 < lost < 0.5 and worst < 0.25):
        bad.append("calibration is off: look at the wheel, the marbles and the scale")
    ahead, back = ([number(r, "pull_g") for r in pick(t)] for t in ("empty_forward", "empty_back"))
    if not ahead or not back or max(ahead + back) > 40 or abs(max(ahead) - max(back)) > 25:
        bad.append("the empty sled must start below 40 g both ways, within 25 g of each other")
    slack = [number(r, "pull_g") for r in pick("slack_hand",stage=0)]
    if not slack or max(slack) > 60:
        bad.append("a slack hand must let go below 60 g, otherwise the bottle is wedged")
    top = max([number(r, "stage") or 0 for r in pick("slip", wrap="plain", track_shim_mm=0)], default=0)
    trio = [pick("slip", stage=top, wrap=w, track_shim_mm=s) for w, s in (("plain", 0), ("plain", 0.6), ("slick", 0))]
    if all(trio):
        plain, shim, slick = (min(pull(r) for r in q) for q in trio)
        out |= {"slip_N": round(plain, 2), "slip_shimmed_N": round(shim, 2), "slip_slick_N": round(slick, 2)}
        if abs(shim - plain) > 0.2 * plain:
            bad.append("0.6 mm of height changed the slip pull by over 20 %: the saddles are part of the grip")
        if slick > 0.75 * plain:
            bad.append("the slick bottle held almost as well: it is wedged, not gripped")
    else:
        bad.append("plain, shimmed and slick slip rows are needed at the same stage")
    for r in rows:
        if r["test"] in ("slip","hold") and number(r,"pull_g") is not None:
            if any((r.get(k) or "").strip().lower()!="yes" for k in ("clear_of_stops","seated")):
                bad.append("Verify both stops are clear and the bottle and all three marbles stay seated throughout every reading.")
                break
    holds = pick("hold",wrap="plain",stage=top,track_shim_mm=0)
    if len(holds)!=sum(1 for r in rows if r.get("test")=="hold") or top not in (3,4):
        bad.append("Every hold must be complete, unshimmed and plain at the same stage (3 or 4) as both controls.")
    if any(not pick("slip",wrap="plain",track_shim_mm=0,stage=i) for i in (1,2,3)):
        bad.append("Record all three preliminary pulls.")
    if any(number(r,"seconds") is None or number(r,"slide_mm") is None for r in holds):
        bad.append("Record the time and absolute slide for each hold.")
    calibrated=[number(r,"pull_g") for r in pick("calibrate") if number(r,"scale_N") is not None]
    if any(not min(calibrated)<=number(r,"pull_g")<=max(calibrated) for r in holds):
        bad.append("Calibrate across the weights actually used for each hold.")
    if all(trio) and plain<LOAD:
        bad.append("The unshimmed sample slipped below the target load. Reconcile the readings before claiming a hold.")
    good = [r for r in holds if pull(r) >= LOAD and (number(r, "seconds") or 0) >= HOLD_S and (99 if number(r, "slide_mm") is None else number(r, "slide_mm")) <= SLIP_MM]
    out |= {"holds_passed": len(good), "holds_tried": len(holds), "controls": bad or "pass"}
    out["result"] = ("no result, fix the controls" if bad else "held 5.20 N sideways, three times" if len(good) == len(holds) >= 3 else "did not hold 5.20 N sideways")
    return out


def main(argv):
    if argv:
        with open(argv[0], newline="") as h:
            out = judge(list(csv.DictReader(h)))
        print(json.dumps(out, indent=1))
        return 0 if out["result"].startswith("held") else 2
    data = {"status": "Calculated with guessed friction. Nothing measured.", "stages_g": STAGES} | {n: v for n, _, v in checks()}
    (HERE / "loads.json").write_text(json.dumps(data, indent=1) + "\n")
    card=HERE/"readings.csv"
    if card.exists():
        print("Keeping the existing test card.",file=sys.stderr)
        return 0
    with card.open("x", newline="") as h:
        w = csv.DictWriter(h, FIELDS, lineterminator="\n")
        w.writeheader()
        w.writerows(BLANK)
    print(json.dumps(data, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
