"""Horizontal drive study and upright weight fixture have DIFFERENT cable paths.

Convert dead weights to forces at the wrist. Use the actual splits, turns and
mount frame. Each free weight is approximated as a constant pull, without
inertia or line creep. No servo, desk differential or support during the hold.
"""

import csv
import json
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
from dataclasses import replace

import numpy as np

from .contact import Case, G, HERE, FITS, NOMINAL, DIGITS, trial
from .statics import encode

ROOT = HERE.parent
FIX = ROOT / "upright"
FRAME = json.loads((FIX / "interface.json").read_text())
ROUTES = {
    r["line"]: r for r in csv.DictReader((FIX / "routes.csv").read_text().splitlines())
}
TRAY = {
    r["tube"]: np.deg2rad(float(r["wrap_deg"]))
    for r in csv.DictReader((ROOT / "bench_fit/lines.csv").read_text().splitlines())
}
WEIGHTS = json.loads((FIX / "inputs.json").read_text())["stages_g"]
# At the 36 degree seat from hardware.wear.travel.evaluate with the same
# rounded guide rims as the assembly. Recompute in the regression test.
OPPOSITION_ARM = 8.57430352
OPPOSITION_TURN = np.deg2rad(52.85081197)


def kind(line):
    return (
        "assist"
        if line.endswith("assist")
        else "thumb"
        if line.startswith("thumb")
        else "main"
    )


def masses(stage):
    overrides = stage.get("lines", {})
    if set(overrides) - set(ROUTES):
        raise ValueError("unknown weight")
    return {k: float(overrides.get(k, stage[kind(k)])) for k in ROUTES}


def setup(weights, friction="nominal", **settings):
    if set(weights) != set(ROUTES) or friction not in FRAME["friction_guess"]:
        raise ValueError("incomplete fixture or unknown friction")
    cap = FRAME["caps_N"]
    wrist = {}
    for n, r in ROUTES.items():
        g = weights[n]
        if (
            not 0 < g <= float(r["most_grams"])
            or g * 0.001 * G / float(r["share_adverse"]) > cap[kind(n)]
        ):
            raise ValueError(("over fixture cap", n, g))
        wrist[n] = g * 0.001 * G * float(r["share_" + friction])
    mu = FRAME["friction_guess"][friction]["tube"]
    fit = deepcopy(FITS[0])
    down = -np.asarray(FRAME["world_from_hand"])[2, :3]
    fit["axis_down"] = down / np.linalg.norm(down)
    # A unit input collects the two constant torques per digit. The ratio
    # is fixed by the weights in each run. Normalize at the wrist, after
    # subtracting the horizontal desk tube turn from the installed model.
    actual = []
    for name in DIGITS:
        line = fit["revised"][name]
        main = name + "_flex"
        line["wrap_rad"] = np.asarray(line["wrap_rad"]) - TRAY[main]
        if np.min(line["wrap_rad"]) < -1e-8:
            raise ValueError("lost tray turn")
        total = wrist[main]
        if name != "thumb":
            branch = name + "_assist"
            line["assist_wrap_rad"] -= TRAY[branch]
            if line["assist_wrap_rad"] < -1e-8:
                raise ValueError("lost assist turn")
            total += wrist[branch]
            line["arm_mm"] = np.asarray(line["arm_mm"]) * (2 * wrist[main] / total)
            line["assist_arm_mm"] = np.asarray(line["assist_arm_mm"]) * (
                2 * wrist[branch] / total
            )
        actual.append(total)
    rig = replace(
        NOMINAL,
        pulley_gain=1.0,
        pulley_eff=1.0,
        assist_share=0.5,
        cable_mu=mu,
        max_input=max(actual[:4]),
        max_thumb=actual[4],
    )
    side = wrist["thumb_side"] * OPPOSITION_ARM * np.exp(-mu * OPPOSITION_TURN)
    case = Case(
        staged=False,
        seat_s=1.6,
        transfer_mm=FRAME["shelf"]["gap_mm"],
        transfer_s=settings.pop("transfer_s", 1.0),
        transfer_steps=settings.pop("transfer_steps", 10),
        line_n_mm=0.0,
        viscous_ns_m=0.0,
        opposition_nmm=side,
        **settings,
    )
    return case, rig, actual, fit, wrist


FIELDS = (
    "complete",
    "simulated_s",
    "on_table_mm",
    "table_reaction_n",
    "on_table_deg",
    "transfer_end_support_n",
    "max_travel_mm",
    "max_axial_mm",
    "max_tilt_deg",
    "max_tip_n",
    "within_seat_estimates",
    "peak_seat_nmm",
    "normal_n",
    "over_compressed",
    "max_angle_change_deg",
    "minimum_catch_clearance_bound_mm",
    "screen",
    "final_side_deg",
    "final_contacts",
)


def run(job):
    label, weights, friction, settings, duration = job
    case, rig, pulls, fit, wrist = setup(weights, friction, **settings)
    r = trial(case, rig, pulls, fit=fit, duration=duration)
    return dict(
        name=label,
        grams=weights,
        friction=friction,
        settings=settings,
        wrist_N=wrist,
        opposition_Nmm=case.opposition_nmm,
        requested_s=duration,
        clear_and_held=bool(r["screen"] and r["minimum_catch_clearance_bound_mm"] > 0),
        **{k: r[k] for k in FIELDS},
    )


def jobs():
    high = {k: float(r["most_grams"]) for k, r in ROUTES.items()}
    for stage in WEIGHTS:
        yield stage["name"], masses(stage), "nominal", {}, 30.0
    for f in ["nominal", "adverse"]:
        for tag, options in [
            ("plain", {}),
            ("1 mm backing", dict(palm_backing_mm=1.0)),
            ("high friction", dict(mu=1.0)),
            ("instant release", dict(transfer_s=0.0)),
            ("half load", dict(mass=0.265)),
        ]:
            yield "upper screening weights / " + tag, high, f, options, 30.0

    # Follow-up on the least finger drift among the higher traction
    # candidates in the coarse search. These are calculations, not setup
    # instructions. 1.2 has not been measured for either candidate film.
    tentative = masses(dict(assist=450, main=360, thumb=300, lines={"thumb_side": 650}))
    for f in ("nominal", "adverse"):
        for mu in (0.8, 1.0, 1.1, 1.2, 1.3, 1.4):
            for shim in (0.0, 1.0):
                yield (
                    "traction study",
                    tentative,
                    f,
                    dict(palm_backing_mm=shim, mu=mu),
                    30.0,
                )
    for tag, edits in [
        ("quick card", dict(transfer_s=0.35)),
        ("deliberate card", dict(transfer_s=2.0)),
        ("soft pad", dict(foam="middle")),
        ("smaller", dict(diameter_error_mm=-1.0)),
        ("larger", dict(diameter_error_mm=1.0)),
        ("COG lower", dict(offset_mm=15.0)),
        ("COG higher", dict(offset_mm=-15.0)),
        ("fine timestep", dict(dt=0.000125)),
        ("half penalty", dict(impratio=1000.0)),
        ("firm seats", dict(rigid_limits=True)),
        ("thinner film", dict(film_mm=0.07)),
        ("double load", dict(mass=1.06)),
    ]:
        yield (
            "sensitivity / " + tag,
            tentative,
            "nominal",
            dict(mu=1.2, palm_backing_mm=1.0, **edits),
            30.0,
        )


def main():
    with ProcessPoolExecutor(max_workers=4) as pool:
        results = list(pool.map(run, jobs()))
    (HERE / "vertical.json").write_text(
        json.dumps(results, indent=2, default=encode) + "\n"
    )
    for r in results:
        print(
            r["name"],
            r["friction"],
            *[
                round(r[k], 2)
                for k in (
                    "transfer_end_support_n",
                    "max_axial_mm",
                    "max_travel_mm",
                    "max_tilt_deg",
                    "max_tip_n",
                    "minimum_catch_clearance_bound_mm",
                )
            ],
            r["clear_and_held"],
        )


if __name__ == "__main__":
    main()
