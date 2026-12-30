"""One hanging weight per digit through the paired 40:60 desk path, with a hard force ceiling.

A negative control for the ten-weight study, not a load rating or a drive command.
Reuses the seating, shelf removal, hold and pass screen in ..study.contact. Each
flexor's ideal drive is replaced by a passive line spring to a falling weight:

    stretch = drop - closing        T = clip(W + k * stretch, 0, cap)

T pulls the weight up and closes the finger through ONE shared tendon, so both
sides see the same force. The control input has zero gain and does nothing.
Units: N, mm and g here. N, m and kg inside MuJoCo.

    python -m hardware.grip.paired_check.paired
"""

from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass, replace
from pathlib import Path
from unittest import mock
from xml.etree import ElementTree as ET

import numpy as np

from ...frames import write
from ..study import contact
from ..study.drives import STOPS, caps, side_law
from ..study.saddle import LIFT
from ..thumb_return import tune

HERE = Path(__file__).resolve().parent
SCOPE = "one weight per digit through the 40:60 split. Calculation only, no load or powered approval"
FIELDS = (
    "simulated_s",
    "complete",
    "max_travel_mm",
    "max_axial_mm",
    "max_tilt_deg",
    "transfer_end_support_n",
    "peak_drive_n",
    "final_drive_n",
    "max_tip_n",
    "peak_seat_nmm",
    "within_seat_estimates",
    "over_compressed",
    "max_angle_change_deg",
    "final_side_deg",
    "screen",
)


@dataclass(frozen=True)
class Paired:
    mode: str = "stop"  # "stop", "linked", or "study" (over the limits, shows the model can pass)
    mu: float = 1.2
    drag: str = "likely"
    web_nmm: float = 5.0
    fraction: float = 1.0  # weight / ceiling
    dt: float = 0.00025
    impratio: float = 2000.0  # contact solver setting, HANGER_AUDIT.md defect 2


def ceilings(mode):
    """Pull at the drum in N: index, middle, ring, little, thumb bend."""
    return tuple(contact.PRELOAD) if mode == "study" else caps(mode)


def hang(xml, weights):
    """Swap each ideal drive in a study scene for a weight on its existing line."""
    root = ET.fromstring(xml)
    world = root.find("worldbody")
    down = np.array([float(x) for x in root.find("option").get("gravity").split()])
    down /= np.linalg.norm(down)
    bottle = world.find("body[@name='bottle']")
    world.remove(bottle)
    for name, w in zip(contact.DIGITS, weights, strict=True):
        body = ET.SubElement(world, "body", name="weight_" + name)
        ET.SubElement(
            body,
            "inertial",
            pos="0 0 0",
            mass=str(w / contact.G),
            diaginertia=".001 .001 .001",
        )
        # No stop below the weight: a stop could carry it unnoticed.
        ET.SubElement(
            body,
            "joint",
            name="drop_" + name,
            type="slide",
            axis=contact.vec(down),
            limited="false",
            damping="1",
        )
        line = root.find(f"tendon/fixed[@name='{name}_drive']")
        ET.SubElement(line, "joint", joint="drop_" + name, coef="-1")
        pull = root.find(f"actuator/general[@name='{name}_load']")
        bias = [float(x) for x in pull.get("biasprm").split()]
        bias[0] += w  # stretch that carries the weight in the fitted pose
        pull.set("gainprm", "0")
        pull.set("biasprm", contact.vec(bias))
    world.append(bottle)  # the study reads the free body last
    key = root.find("keyframe/key")
    q = key.get("qpos").split()
    key.set("qpos", " ".join(q[:-7] + ["0"] * len(weights) + q[-7:]))
    return ET.tostring(root, encoding="unicode")


def setup(p):
    """The case in ..study.drives, with weights for motors and no staged pull while seating."""
    if not 0 < p.fraction <= 1:
        raise ValueError("a weight above its ceiling would fall without end")
    limit = ceilings(p.mode)
    side = STOPS["thumb_side"]["stop" if p.mode == "study" else p.mode]
    law, _ = side_law(p.drag, side, p.web_nmm)  # includes the desk tube turn
    case = contact.Case(
        ceilings_n=limit,
        mu=p.mu,
        axial_backing=True,
        palm_backing_mm=LIFT,
        net_thumb_nmm=law,
        staged=False,
        dt=p.dt,
        impratio=p.impratio,
    )
    rig = replace(contact.NOMINAL, cable_mu=tune.CASES[p.drag]["mu"])
    return case, rig, p.fraction * np.array(limit), side


def hung(weights):
    """Within this context the study builds its scenes with hanging weights."""
    plain = contact.scene

    def scene(*args, **kwargs):
        xml, pack = plain(*args, **kwargs)
        return hang(xml, weights), pack

    return mock.patch.object(contact, "scene", scene)


def model(p):
    case, rig, weights, _ = setup(p)
    with hung(weights):
        return contact.build(case, rig)


def run(p, duration=contact.TARGET["hold_seconds"]):
    case, rig, weights, side = setup(p)
    with hung(weights):
        r = contact.trial(case, rig, duration=duration)
    limit = np.array(case.ceilings_n)
    if np.any(r["peak_drive_n"] > limit + 1e-9):
        raise RuntimeError("ceiling exceeded")
    carriage = limit[:4] * rig.pulley_gain * rig.pulley_eff
    return dict(
        settings=asdict(p),
        cap_n=limit,
        weight_n=weights,
        weight_g=weights / contact.G * 1000,
        stretch_mm=weights / case.line_n_mm,
        main_at_cap_n=carriage * (1 - rig.assist_share),
        assist_at_cap_n=carriage * rig.assist_share,
        thumb_side_n=side,
        net_thumb_nmm=case.net_thumb_nmm,
        inside_drum_limits=p.mode != "study",
        **{k: r[k] for k in FIELDS},
        clear_and_held=bool(r["screen"] and r["minimum_catch_clearance_bound_mm"] > 0),
    )


def jobs():
    base = Paired()
    yield base
    for change in (
        dict(mu=1.0),
        dict(drag="bad"),
        dict(web_nmm=22.0),
        dict(fraction=0.9),
        dict(dt=0.000125),
        dict(impratio=8000.0),
        dict(mu=1.4),  # just passes, so repeat the changes around it
        dict(mu=1.4, drag="bad"),
        dict(mu=1.4, web_nmm=22.0),
        dict(mu=1.4, fraction=0.9),
        dict(mu=1.4, dt=0.000125),
        dict(mu=1.4, impratio=8000.0),
        dict(mode="linked"),
        dict(mode="linked", mu=1.4),
        dict(mode="study"),
    ):
        yield replace(base, **change)


def main():
    with ProcessPoolExecutor(6) as pool:
        rows = list(pool.map(run, jobs()))
    write(HERE / "result.json", dict(scope=SCOPE, digits=contact.DIGITS, results=rows))
    for r in rows:
        print(
            {k: v for k, v in r["settings"].items() if v != getattr(Paired(), k)},
            f"{r['max_travel_mm']:.2f} mm in {r['simulated_s']:.2f} s,",
            f"shelf {r['transfer_end_support_n']:.2f} N,",
            "pull", np.round(r["final_drive_n"], 2),
            "tip", round(r["max_tip_n"], 2),
            "held", r["clear_and_held"],
            flush=True,
        )


if __name__ == "__main__":
    main()
