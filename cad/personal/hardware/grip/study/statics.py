"""Coulomb-cone force balance at a fixed hand pose.

Unknowns are nonnegative contact ray magnitudes, the five desk bend tensions,
and the largest requirement relative to the provisional drive limits. Each
hinge must balance independently. Units N, mm, rad and N mm. A feasible
solution is a *necessary* condition, not a prediction of reliable grasping.
"""

import json
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np
from scipy.optimize import linprog

from ..sim.model import DIGITS, GRIP, TARGET

HERE = Path(__file__).resolve().parent
FITS = json.loads((HERE / "installed.json").read_text())
PADS = {
    v["bone"]: v
    for v in json.loads((GRIP / "contact_pads/contacts.json").read_text())[
        "contacts"
    ].values()
}
SIDES = np.arange(0, 19, 4)
BENDS = np.setdiff1d(np.arange(19), SIDES)
WEIGHT = TARGET["filled_mass_g"] * 0.001 * 9.81
SUPPORTS = [j for j in range(16) if j != 13]  # no thumb metacarpal contact


@dataclass(frozen=True)
class Rig:
    revision: bool = True
    web: str = "floating"
    film: str = "nominal"
    cable_mu: float = 0.12
    pulley_gain: float = 1.5
    pulley_eff: float = 0.9583
    assist_share: float = 0.6
    max_input: float = 8.75
    max_thumb: float = 8.0
    max_side_nmm: float = 100.0
    max_seat_nmm: float = 850.0


ORIGINAL = Rig(assist_share=0.0, pulley_gain=1.0, pulley_eff=1.0, revision=False)
NOMINAL = Rig()


def transmission(fit, rig):
    """Full 19 x 5 moment map. Both flexor branches share ONE input."""
    gain = rig.pulley_gain * rig.pulley_eff
    common = np.r_[np.repeat(gain * (1 - rig.assist_share), 4), 1.0]
    aux = gain * rig.assist_share
    net = np.zeros((19, 5))
    elastic = np.zeros(19)
    stiffness = np.zeros(19)
    for i, name in enumerate(DIGITS):
        q = slice(4 * i + 1, 4 * i + 4)
        if rig.revision:
            line = fit["revised"][name]
            net[4 * i : 4 * i + 4, i] = (
                common[i]
                * np.array(line["arm_mm"])
                * np.exp(-rig.cable_mu * np.array(line["wrap_rad"]))
            )
            if i < 4:
                net[4 * i : 4 * i + 2, i] += (
                    aux
                    * np.array(line["assist_arm_mm"])
                    * np.exp(-rig.cable_mu * line["assist_wrap_rad"])
                )
        else:
            line = fit["lines"][name]
            net[q, i] = np.array(line["lever_mm"]) * np.exp(
                -rig.cable_mu * np.array(line["wrap_rad"])
            )
            updated = fit["revised"][name]
            net[4 * i, i] = updated["arm_mm"][0] * np.exp(
                -rig.cable_mu * updated["wrap_rad"][0]
            )
        elastic[q] = line["spring_nmm"]
        if rig.film != "none":
            elastic[q] += fit["revised"][name]["film_nmm"][rig.web][rig.film]
        stiffness[q] = line["return_rate_nmm_rad"]
    return net, elastic, stiffness


def limits(foam="firm", strain="0.5", palm=10.0):
    """Assumption per patch, from the cut foam force curve. Palm provisional."""
    return {
        0: palm,
        **{k: v["foam"][foam]["force_n_at_strain"][strain] for k, v in PADS.items()},
    }


def equilibrium(
    fit=FITS[0],
    rig=NOMINAL,
    mu=0.8,
    factor=2.0,
    active=SUPPORTS,
    k=32,
    mass_offset=0.0,
    pad_limit=None,
    foam="firm",
):
    """Minimize the peak motor utilization, including the thumb.

    Positive side load is toward positive joint angle by the actuator.
    A negative required thumb load is supported by the 36 degree seat.
    Cap each side reaction and disallow reverse loading of that hard stop.
    """
    if k < 4 or mu < 0 or factor <= 0 or 13 in active:
        raise ValueError("invalid contact set")
    if pad_limit is None:
        pad_limit = limits(foam)
    down = np.array(fit["axis_down"])
    center = np.array(fit["center_mm"]) + mass_offset * down
    angles = np.arange(k) * 2 * np.pi / k
    rays = np.array([np.ones(k), mu * np.cos(angles), mu * np.sin(angles)])
    n = len(active) * k + 6
    constraints = np.zeros((25, n))
    net, springs, _ = transmission(fit, rig)
    constraints[6:, -6:-1] = -net
    bias = fit["bias_nmm"] + springs
    targets = np.r_[-down * WEIGHT * factor, np.zeros(3), -bias]
    bounds = []

    def ceiling(vector, cap):
        bounds.append((vector, float(cap)))

    for j, idx in enumerate(active):
        support = fit["supports"][idx]
        sl = slice(j * k, j * k + k)
        forces = support["directions"] @ rays
        constraints[:3, sl] = forces
        constraints[3:6, sl] = np.cross(support["contact_mm"] - center, forces.T).T
        constraints[6:, sl] = support["levers_mm"] @ rays
        if pad_limit is not None:
            cap = np.zeros(n)
            cap[sl] = 1.0
            ceiling(cap, pad_limit[idx])
    # Finger spread carriers are backed in both directions. Thumb seat is unilateral.
    for side in SIDES:
        r = constraints[6 + side]
        limit = rig.max_seat_nmm if side == 16 else rig.max_side_nmm
        ceiling(r, (0.0 if side == 16 else limit) - bias[side])
        ceiling(-r, limit + bias[side])
    keep = np.r_[np.arange(6), 6 + BENDS]
    for i, limit in enumerate([rig.max_input] * 4 + [rig.max_thumb]):
        row = np.zeros(n)
        row[-6 + i] = 1.0
        row[-1] = -limit
        ceiling(row, 0.0)
    # Every ray has a unit normal. Slightly favor less total squeeze to
    # resolve degenerate solutions without adding free internal force.
    cost = np.r_[np.full(n - 6, 1.0e-7), np.full(5, 1.0e-8), 1.0]
    a, b = zip(*bounds, strict=True)
    lp = linprog(
        cost,
        A_ub=a,
        b_ub=b,
        A_eq=constraints[keep],
        b_eq=targets[keep],
        bounds=(0, None),
        method="highs",
    )
    if not lp.success:
        if lp.status != 2:
            raise RuntimeError(lp.message)
        return None
    residual = constraints @ lp.x - targets
    if np.max(np.abs(residual[keep])) > 1e-5:
        raise RuntimeError("unbalanced solution")
    side = residual[6 + SIDES]
    reactions = np.zeros((16, 3))
    reactions[list(active)] = lp.x[:-6].reshape(-1, k) @ rays.T
    force = lp.x[-6:-1]
    split = (
        force[:4, None]
        * rig.pulley_gain
        * rig.pulley_eff
        * np.array([1 - rig.assist_share, rig.assist_share])
    )
    return {
        "utilization": float(lp.x[-1]),
        "input_n": force,
        "main_assist_n": split,
        "support_nmm": side,
        "contact_n": reactions,
        "total_normal_n": reactions[:, 0].sum(),
        "excess": float(np.max(np.abs(residual[keep]))),
        "static_feasible": bool(lp.x[-1] <= 1.0 + 1e-6),
    }


def minimum_mu(fit, rig, factor, **kwargs):
    lo, hi = 0.0, 2.0

    def passes(mu):
        result = equilibrium(fit, rig, mu, factor, **kwargs)
        return result is not None and result["static_feasible"]

    if not passes(hi):
        return None
    for _ in range(13):
        mid = 0.5 * (lo + hi)
        if passes(mid):
            hi = mid
        else:
            lo = mid
    return round(hi, 4)


def encode(item):
    if isinstance(item, np.ndarray):
        return item.round(7).tolist()
    if isinstance(item, np.generic):
        return item.item()
    raise TypeError(type(item))


def main():
    rows = []
    for label, cfg, indices, extras in [
        ("original", ORIGINAL, [0], {}),
        ("assisted", NOMINAL, range(len(FITS)), {}),
        ("lower_tension", replace(NOMINAL, max_input=8.0), [0], {}),
        (
            "first_coupon_cap",
            replace(NOMINAL, max_input=5 / (0.6 * 1.5)),
            [0],
            {},
        ),
        (
            "5N_fingertips",
            NOMINAL,
            [0],
            {
                "pad_limit": {
                    n: min(v, 5.0) if n in (3, 6, 9, 12, 15) else v
                    for n, v in limits().items()
                }
            },
        ),
        ("seated", replace(NOMINAL, web="seated"), [0], {}),
        ("high_drag_film", replace(NOMINAL, film="high"), [0], {}),
        ("without_film_drag", replace(NOMINAL, film="none"), [0], {}),
        ("softer_foam", NOMINAL, [0], {"foam": "middle"}),
        ("no_palm", NOMINAL, [0], {"active": SUPPORTS[1:]}),
        ("more_line_drag", replace(NOMINAL, cable_mu=0.21), [0], {}),
        ("no_thumb_base", NOMINAL, [0], {"active": SUPPORTS[:-2] + [15]}),
    ]:
        for index in indices:
            fit = FITS[index]
            results = {}
            for factor in (1, 2):
                mu = minimum_mu(fit, cfg, factor, **extras)
                cases = {}
                for grip in (0.4, 0.6, 0.8, 1.0):
                    result = equilibrium(fit, cfg, grip, factor, **extras)
                    cases[str(grip)] = (
                        result
                        if index == 0 and label == "assisted"
                        else (
                            None if result is None else round(result["utilization"], 4)
                        )
                    )
                results[str(factor)] = {"minimum_friction": mu, "friction_sweep": cases}
            print(label, index, [r["minimum_friction"] for r in results.values()])
            rows.append({"design": label, "fit": index, "load_factors": results})
    (HERE / "balance.json").write_text(
        json.dumps(rows, indent=2, allow_nan=False, default=encode) + "\n"
    )


if __name__ == "__main__":
    main()
