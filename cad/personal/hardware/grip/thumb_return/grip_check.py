"""Does the upright bottle grip change with the softer thumb cord and a lighter thumb weight? Runs ../study read-only. Ten seconds.

    python grip_check.py      writes grip_check.json

The study keeps its own assumed side spring, so the difference between that spring and the cord goes in through its line torque.
"""

import json
import sys
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace

import tune

sys.path.insert(0, str(tune.GRIP.parents[1]))
from hardware.grip.study import vertical  # noqa: E402

LIGHT_G = 400.0
OLD_36 = tune.OLD["rest"] + tune.OLD["rate"] * 36
NAME = {"likely": "nominal", "bad": "adverse"}
SHOW = ("screen", "max_travel_mm", "max_tilt_deg", "max_tip_n", "peak_seat_nmm", "final_side_deg")


def run(job):
    grams, friction, mu, new = job
    weights = vertical.masses(dict(assist=450, main=360, thumb=300, lines={"thumb_side": grams}))  # the study's own candidate
    case, rig, pulls, fit, _ = vertical.setup(weights, NAME[friction], mu=mu, palm_backing_mm=1.0)
    if new:
        cord = 2 * tune.strand(tune.CORD, tune.RISE, tune.CASES[friction])[-1] * tune.CORD_ARM
        case = replace(case, opposition_nmm=case.opposition_nmm + OLD_36 - cord)
    r = vertical.trial(case, rig, pulls, fit=fit, duration=30.0)
    return {"thumb_side_g": grams, "cord": "chosen" if new else "study's assumed spring", "friction": friction, "skin_friction": mu, "seconds": 30.0,
            **{k: bool(r[k]) if k == "screen" else vertical.np.round(r[k], 3).tolist() for k in SHOW}}


def main():
    jobs = [(g, f, mu, new) for f, mu in (("likely", 1.2), ("bad", 1.4)) for g, new in ((tune.STUDY_G, False), (LIGHT_G, True))]
    with ProcessPoolExecutor(4) as pool:
        out = list(pool.map(run, jobs))
    (tune.HERE / "grip_check.json").write_text(json.dumps({"scope": "Calculation on the study's assumed skin friction. Not a hold.", "runs": out}, indent=1) + "\n")
    for r in out:
        print(r)


if __name__ == "__main__":
    main()
