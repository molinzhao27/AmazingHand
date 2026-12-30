"""Setup and test card without any bottle load.

    python noload.py              writes a blank noload.csv
    python noload.py my.csv       judges a filled one. The best answer it can give is that the mechanism works empty
"""

import csv
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
STEPS = [  # id, part, do, unit, low, high. yes = must be answered yes
    ("ply_mm", "wood", "Thinnest of bed, both slides and guides, by caliper", "mm", 11.4, 12.4),
    ("tilt_main", "wood", "Lift one end of the bare bed by 200 mm. Does the waxed main slide run down by itself, three times out of three?", "yes", None, None),
    ("tilt_thumb", "wood", "The same with the thumb slide", "yes", None, None),
    ("one_shelf", "wood", "Is the lower shelf (legs 115.6) the only shelf, and is no 376 mm slide in use?", "yes", None, None),
    ("clamped", "wood", "Two clamps tight, station does not move when you push the beam with a hand?", "yes", None, None),
    ("side_play", "handles", "Do both slides run the whole 43 mm with one finger, without lines?", "yes", None, None),
    ("green_slack_mm", "handles", "Pins in, lever down: lift the green knob until the cord is tight", "mm", 3, 7),
    ("thumb_slack_mm", "handles", "The same with the washer on the thumb cord", "mm", 30, 40),
    ("fingers_go_mm", "handles", "Lift the red lever slowly, no weights. Height at its end when the main slide comes free", "mm", 10, 45),
    ("thumb_goes_mm", "handles", "The same for the thumb slide", "mm", 35, 80),
    ("lean", "handles", "Press down on the end of the red lever. Do both pins stay in?", "yes", None, None),
    ("bar_green", "bar, 200 g", "Hand off, lines tied to the test bar. Green knob, times out of ten: nine lines slack, thumb weight still hanging, slide at its stop", "of 10", 10, 10),
    ("bar_red", "bar, 200 g", "Red lever from holding, times out of ten: all ten slack, both slides at their stops", "of 10", 10, 10),
    ("bar_red_after_green", "bar, 200 g", "Red lever after green, times out of ten: the thumb line goes slack too", "of 10", 10, 10),
    ("green_pull_g", "bar, 200 g", "Pull that frees the main pin, hanging scale on the green knob", "g", 0, 1600),
    ("ladder_mm", "catch", "The ten stacked cards, by caliper", "mm", 2.9, 3.1),
    ("plate_falls", "catch", "Does the empty plate drop by itself and stand on all four pucks?", "yes", None, None),
    ("thumb_card", "thumb tune", "Did the thumb return and release checks pass unpowered with the actual cord and glove condition?", "yes", None, None),
    ("thumb_peak_g","thumb tune","Highest reading to reach the stop on the actual upright route, five slow trials, including the hanger", "g", 10, 380),
    ("thumb_total_g","test bar", "Total suspended thumb mass including hook. Use the smallest that seats and releases, at least 10 g over the highest reach reading", "g", 200, 390),
    ("bar_repeat","test bar","Repeat all three release drills with the chosen thumb mass, main lines still 200 g. Do all pass ten times?", "yes", None, None),
    ("thumb_seat", "hand, thumb only", "Main slide released, chosen mass on thumb swing. Does the thumb reach its seat and stay for 60 s?", "yes", None, None),
    ("thumb_back", "hand, thumb only", "Red lever. Does the thumb swing back by itself and is its line slack?", "yes", None, None),
    ("tips_N", "hand, main 200 g and tested thumb mass", "No bottle. Highest force of any fingertip on a kitchen scale (100 g is 1 N)", "N", 0, 5),
    ("bottle_mass_g", "empty bottle", "Mass of the bottle you use from here on. It must be empty", "g", 5, 60),
    ("bottle_in_out", "empty bottle", "Thumb held, main slide released, collar off: in and out from above, times out of five without pushing", "of 5", 5, 5),
    ("normal_end", "empty bottle", "Hold, pull the ladder, green knob. Is the bottle on the plate and the thumb still at its seat?", "yes", None, None),
    ("drill_plate_down", "empty bottle", "Collar on, ladder out, red lever: times out of five the bottle stays inside fence and collar", "of 5", 5, 5),
    ("drill_plate_up", "empty bottle", "The same with the ladder still in", "of 5", 5, 5),
]
DONE = "works without load. No bottle load is authorised"


def judge(values):
    missing, failed = [], []
    for key, _, do, unit, lo, hi in STEPS:
        v = str(values.get(key, "")).strip().lower()
        if unit == "yes":
            (missing if v not in ("yes", "no") else failed if v == "no" else []).append(key)
            continue
        try:
            x = float(v)
        except (TypeError, ValueError):
            missing.append(key)
            continue
        if not lo <= x <= hi or ("of " in unit and not x.is_integer()):
            failed.append(key)
    if not {"thumb_total_g","thumb_peak_g"} & {*missing,*failed} and float(values["thumb_total_g"]) < float(values["thumb_peak_g"]) + 10:
        failed.append("insufficient thumb pull allowance")
    if not {"fingers_go_mm", "thumb_goes_mm"} & {*missing, *failed} and float(values["fingers_go_mm"]) >= float(values["thumb_goes_mm"]):
        failed.append("thumb came free before the fingers")
    return {"result": "stop" if failed else "not finished" if missing else DONE, "failed": failed, "missing": missing}


def limit(unit, lo, hi):
    return "yes" if unit == "yes" else f"{lo:g} {unit}" if lo == hi else f"{lo:g} to {hi:g} {unit}"


def main(argv):
    if argv:
        with open(argv[0], newline="") as h:
            out = judge({r["reading"]: r["value"] for r in csv.DictReader(h)})
        print("\n".join(f"{a}: {b}" for a, b in out.items()))
        return 0 if out["result"] == DONE else 2
    with (HERE / "noload.csv").open("w", newline="") as h:
        w = csv.writer(h, lineterminator="\n")
        w.writerow(["reading", "part", "do", "pass_if", "value"])
        w.writerows([a, b, d, limit(*q), ""] for a, b, d, *q in STEPS)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
