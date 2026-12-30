"""Separate the upright study from the power rack and include the actual thumb return.

Use the mass on the individual side line, with resistance through the actual
upright tube, then the cord and guide torque about the 36-degree seat. This is
still a free-body calculation. No weight in here is a loading instruction.
"""

from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from .vertical import setup, FIELDS, HERE, trial
from .drives import side_law
from .saddle import LIFT, TUNED
from ...frames import write


def cases():
    for condition in ("nominal", "adverse"):
        for web in (0.0, 5.0, 22.0):
            for mu in (0.8, 1.0, 1.2):
                yield condition, web, 390, dict(mu=mu)
    for name, extra in (
        ("smaller", dict(diameter_error_mm=-1.0)),
        ("larger", dict(diameter_error_mm=1.0)),
        ("double mass", dict(mass=1.06)),
        ("half step", dict(dt=0.000125)),
        ("pad", dict(foam="middle")),
        ("stop", dict(stop_inset_deg=0.1)),
        ("solver ratio", dict(impratio=1000.0)),
        ("short transfer", dict(transfer_s=0.35)),
        ("stock", dict(palm_backing_mm=0.0)),
    ):
        yield "nominal", 5.0, 390, dict(mu=1.2, label=name, **extra)
    for mass in (200, 300, 350):
        yield "nominal", 5.0, mass, dict(mu=1.2)


def prepare(condition, web, thumb, **kwargs):
    if not 0 < thumb <= 390:
        raise ValueError("over the empty station thumb screen")
    weights = TUNED | dict(thumb_side=thumb)
    label = kwargs.pop("label", "thumb sweep")
    params = dict(palm_backing_mm=LIFT, axial_backing=True) | kwargs
    c, rig, pulls, fit, wrist = setup(weights, condition, **params)
    # The wrist tension already includes the tube and wheel. Only count
    # the in-hand path and hinge losses in the new torque calculation.
    kind = {"nominal": "likely", "adverse": "bad"}[condition]
    law, err = side_law(kind, wrist["thumb_side"], web, tube_rad=0.0)
    c = replace(c, opposition_nmm=None, net_thumb_nmm=law)
    args = dict(
        label=label,
        settings=params,
        friction=condition,
        grams=weights,
        wrist_N=wrist,
        web_nmm=web,
        net_thumb_nmm=law,
        fit_error_nmm=err,
    )
    return args, c, rig, pulls, fit


def run(job):
    condition, web, thumb, params = job
    args, c, rig, pulls, fit = prepare(condition, web, thumb, **params)
    r = trial(c, rig, pulls, fit=fit)
    return dict(
        **args,
        **{k: r[k] for k in FIELDS},
        clear_and_held=bool(r["screen"] and r["minimum_catch_clearance_bound_mm"] > 0),
    )


def main():
    with ProcessPoolExecutor(4) as pool:
        rows = list(pool.map(run, cases()))
    write(HERE / "retuned.json", rows)
    for r in rows:
        print(
            r["label"],
            r["friction"],
            r["web_nmm"],
            r["grams"]["thumb_side"],
            r["settings"]["mu"],
            round(r["max_travel_mm"], 3),
            round(r["minimum_catch_clearance_bound_mm"], 3),
            r["clear_and_held"],
        )


if __name__ == "__main__":
    main()
