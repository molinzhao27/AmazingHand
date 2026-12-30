"""Can a different equalizer split hold the bottle below both line limits?

The output radii here are design studies. Changing either requires new pulleys,
routes, clearances and return calibration. Even the optimistic cases are not
commands or a rating. No motors or physical links are modeled.
"""

from concurrent.futures import ProcessPoolExecutor
import csv
from copy import deepcopy
from itertools import product
from math import floor
from functools import cache

import numpy as np

from ...frames import write
from .contact import HERE, FITS, DIGITS, Case, NOMINAL, trial
from .drives import caps, side_law
from .saddle import LIFT

# mm, N, consistent with release_check.limits.corners. Sum of the two
# effective radii stays constant to preserve the output line spacing.
SPAN = 19.0
DR = 0.15
FEED, GROUND = 5.7, 11.4
AXLE = 1.5
EXTRA = 0.8
STOCK = 0.60
RISK = {"manual": 1.0, "linked": 1.25 * 1.1 / 0.9}
CABLE = {
    r["tube"]: float(r["hand_share_adverse"])
    for r in csv.DictReader(
        (HERE.parent / "bench_fit/lines.csv").read_text().splitlines()
    )
}


@cache
def corners(assist):
    for_radii = (SPAN * assist, SPAN * (1 - assist), FEED, GROUND)
    if not 0.3 <= assist <= 0.7:
        raise ValueError("unexamined ratio")
    result = []
    for mu in (0.1, 0.2, 0.35):
        for e in product((-DR, DR), repeat=4):
            main, aux, feed, ground = np.add(for_radii, e)
            gain = (ground + feed) / (ground - mu * AXLE)
            result.append(
                [
                    gain,
                    (main + mu * AXLE) / (main + aux),
                    (aux + mu * AXLE) / (main + aux),
                ]
            )
    return np.asarray(result).T


def drum_limit(n, assist, mode):
    gain, a, m = corners(assist)
    stop = np.minimum(5 * CABLE[n + "_assist"] / a, 8 * CABLE[n + "_flex"] / m)
    if mode == "ideal":
        # No pulley scatter, parasitic drag or link reserve. Use this only
        # to see whether a different mechanism is worth designing.
        return min(
            5 * CABLE[n + "_assist"] / assist, 8 * CABLE[n + "_flex"] / (1 - assist)
        ) / (NOMINAL.pulley_gain * NOMINAL.pulley_eff)
    return floor(10 * np.min((stop / RISK[mode] - EXTRA) / gain)) / 10


def setup(shares, mode, mu, **extra):
    if len(shares) != 4:
        raise ValueError("one output pulley per long finger")
    fit = deepcopy(FITS[0])
    tensions = []
    for finger, s in zip(DIGITS[:4], shares, strict=True):
        lines = fit["revised"][finger]
        lines["arm_mm"] = np.asarray(lines["arm_mm"]) * (1 - s) / (1 - STOCK)
        lines["assist_arm_mm"] = np.asarray(lines["assist_arm_mm"]) * s / STOCK
        tensions.append(drum_limit(finger, s, mode))
    tensions.append(caps("stop")[-1])
    thumb, _ = side_law("likely", 4.0, 0.0)
    c = Case(
        ceilings_n=tuple(tensions),
        mu=mu,
        axial_backing=True,
        palm_backing_mm=LIFT,
        net_thumb_nmm=thumb,
        **extra,
    )
    return c, fit


def run(job):
    shares, mode, mu = job
    c, fit = setup(shares, mode, mu)
    r = trial(c, NOMINAL, fit=fit)
    return dict(
        shares=shares,
        mode=mode,
        mu=mu,
        ceilings_N=c.ceilings_n,
        **{
            k: r[k]
            for k in (
                "max_travel_mm",
                "max_axial_mm",
                "max_tilt_deg",
                "transfer_end_support_n",
                "max_angle_change_deg",
                "max_tip_n",
                "over_compressed",
                "screen",
                "simulated_s",
                "final_side_deg",
            )
        },
    )


def jobs():
    for shares in [(s,) * 4 for s in (0.35, 0.4, 0.45, 0.5, 0.55, 0.6)] + [
        (0.55, 0.55, 0.4, 0.4),
        (0.6, 0.6, 0.4, 0.4),
        (0.55, 0.6, 0.4, 0.4),
    ]:
        yield from (
            (shares, mode, mu)
            for mode in ("manual", "linked", "ideal")
            for mu in (0.8, 1.0, 1.2)
        )


def main():
    with ProcessPoolExecutor(max_workers=4) as pool:
        rows = list(pool.map(run, jobs()))
    write(HERE / "split.json", rows)
    for mode in ("manual", "linked", "ideal"):
        for mu in (0.8, 1.0, 1.2):
            subset = [x for x in rows if x["mode"] == mode and x["mu"] == mu]
            best = min(subset, key=lambda x: x["max_travel_mm"])
            print(
                mode,
                mu,
                best["shares"],
                np.round(best["ceilings_N"], 2).tolist(),
                round(best["max_travel_mm"], 3),
                sum(q["screen"] for q in subset),
            )


if __name__ == "__main__":
    main()
