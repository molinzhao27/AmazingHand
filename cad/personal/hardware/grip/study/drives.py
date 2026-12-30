"""Retest the five bend drives at desk-side limits, with the tuned thumb.

This is a best-case design screen. A perfect force ceiling is imposed on each
drive, including during take-up. The real hobby servos have no such limiter.
Gravity points along the bottle. The desk cable turns are assumed unchanged
when turning the hand upright. Do not use these inputs as servo commands.
"""

from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
import json

import numpy as np
from ...frames import write
from ..thumb_return import tune
from .vertical import FIELDS
from .contact import Case, HERE, NOMINAL, DIGITS, trial
from .saddle import LIFT

STOPS = json.loads((HERE.parent / "release_check/report.json").read_text())[
    "provisional_drum_N"
]


def caps(mode):
    return tuple(STOPS[n + "_flex"][mode] for n in DIGITS)


def side_law(drag, side_n, web_nmm, *, tube_rad=tune.TUBE):
    # Project the measured-route estimate into a linear near-seat spring.
    # No gravitational torque here. MuJoCo applies gravity to every body.
    k = tune.CASES[drag]
    f = k["pin"] * tune.PIN_R
    line = side_n * np.exp(-k["mu"] * (tune.TURN + tube_rad)) * (tune.ARM - f)
    cord = 2 * tune.strand(tune.CORD, tune.RISE, k) * (tune.CORD_ARM + f)
    torque = line - cord - web_nmm * tune.SWING / 36
    two = tuple(float(t) for t in torque[[0, -1]])
    return two, float(np.max(abs(torque - np.interp(tune.SWING, [0.0, 36.0], two))))


def jobs():
    for mode in ("linked", "stop"):
        for lift in (0.0, LIFT):
            for mu in (0.6, 0.8, 1.0, 1.2, 1.4):
                for drag in ("likely", "bad"):
                    yield mode, lift, mu, drag, 0.0
        for web in (5.0, 22.0):
            yield mode, LIFT, 1.2, "likely", web


def run(job):
    mode, lift, mu, drag, web = job
    limit = caps(mode)
    thumb, error = side_law(drag, STOPS["thumb_side"][mode], web)
    case = Case(
        ceilings_n=limit,
        mu=mu,
        axial_backing=True,
        palm_backing_mm=lift,
        net_thumb_nmm=thumb,
    )
    rig = replace(NOMINAL, cable_mu=tune.CASES[drag]["mu"])
    r = trial(case, rig)
    if np.any(r["peak_drive_n"] > np.array(limit) + 1e-6):
        raise ValueError("cap exceeded")
    return dict(
        mode=mode,
        core_mm=lift,
        mu=mu,
        drag=drag,
        web_nmm=web,
        net_thumb_nmm=thumb,
        fit_error_nmm=error,
        caps_n=limit,
        peaks_n=r["peak_drive_n"],
        **{k: r[k] for k in FIELDS},
    )


def main():
    with ProcessPoolExecutor(max_workers=4) as pool:
        rows = list(pool.map(run, jobs()))
    write(HERE / "drives.json", rows)
    for r in rows:
        print(
            *[r[k] for k in ("mode", "core_mm", "mu", "drag", "web_nmm")],
            round(r["max_travel_mm"], 2),
            round(r["transfer_end_support_n"], 2),
            r["screen"],
        )


if __name__ == "__main__":
    main()
