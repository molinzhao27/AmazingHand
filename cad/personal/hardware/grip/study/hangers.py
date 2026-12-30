"""Free-weight validation of the pre-seated grip. No servo and no external hold force.

Each line has a physical hanging mass, a tension-only spring and a lower stop
at the collection board. A support slowly withdraws from under each weight.
The 3 mm shelf is a separate body, removed entirely for the unsupported run.
Only the 19 hinge arms and the film moments are linearized at the grasp.
"""

from dataclasses import dataclass, replace, asdict
from concurrent.futures import ProcessPoolExecutor
import json
import math
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from ...frames import write
from ..thumb_return import tune
from .contact import (
    vec,
    scene,
    addresses,
    measure,
    crown,
    G,
    HINGES,
    DIGITS,
    HERE,
    FITS,
    TARGET,
)
from .drives import side_law
from .retuned import prepare
from .saddle import LIFT
from .vertical import FRAME, ROUTES, TRAY, kind

NAMES = tuple(ROUTES)
LIMIT = np.array([4 if n == "thumb_side" else FRAME["caps_N"][kind(n)] for n in NAMES])
INSIDE = json.loads((HERE.parent / "kit/free_lines.json").read_text())["lengths"][
    "bottle"
]
FALL = FRAME["weights_above_catch_mm"] * 0.001


@dataclass(frozen=True)
class Hangers:
    mu: float = 1.2
    thumb_g: float = 390
    web_nmm: float = 5.0
    friction: str = "nominal"
    k_scale: float = 1.0
    damping: float = 1.0
    slack_mm: float = 0.0
    error_line: str = "middle_assist"
    slack_all_mm: float = 0.0
    ramp_s: float = 1.25
    backing_mm: float = LIFT
    dt: float = 0.00025
    mass: float = 0.530
    scale: float = 1.0
    inset_deg: float = 0.0
    diameter_error_mm: float = 0.0
    imp: float = 2000.0
    palm_gap_mm: float = 0.0
    lateral_mm: float = 0.0
    # Also screen a reduced hanging load. This bounds steady tension on
    # take-up without trusting the solver to sustain static friction.
    lower_pull: bool = False


def stiffness(n, friction):
    """Linear elastic compliance of the unloaded braid and PTFE housing in series."""
    r = ROUTES[n]
    ea, e = (8000.0, 600.0) if friction == "nominal" else (3000.0, 400.0)
    area = math.pi * (2.0**2 - 1.0) / 4
    # 90 or 345 mm below the bed, plus wheel axle height, its contact arc and the knot.
    drop = 90.0 if r["weight_row"] == "upper" else 345.0
    free = (
        drop
        + FRAME["axle_y_z_run"][1]
        + math.radians(float(r["wheel_turn_deg"])) * 12
        + float(r["bare_mm"])
    )
    tube = float(r["tube_mm"])
    return 1 / ((tube + free + INSIDE[n]) / ea + tube / (area * e))


def branch(n, mu, drag="likely", revised=None):
    """Effective in-hand line arms. External tube/axle drag is on the slider."""
    finger, key = n.split("_")
    row = (FITS[0]["revised"] if revised is None else revised)[finger]
    if key == "side":
        arm = np.array([tune.ARM[-1] - tune.CASES[drag]["pin"] * tune.PIN_R])
        turns = tune.TURN[-1]
    else:
        prefix = "assist_" if key == "assist" else ""
        arm = np.array(row[prefix + "arm_mm"])
        turns = np.array(row[prefix + "wrap_rad"]) - TRAY[n]
    if np.min(turns) < -1e-7:
        raise ValueError(n)
    return 4 * DIGITS.index(finger), arm * np.exp(-mu * turns) * 0.001


def setup(h, revised=None):
    if not (
        0 < h.scale <= 1
        and h.k_scale > 0
        and h.ramp_s >= 0
        and h.damping >= 0
        and h.error_line in NAMES
        and np.isfinite([h.palm_gap_mm, h.lateral_mm, h.imp]).all()
        and h.imp > 0
    ):
        raise ValueError("outside the hanger study")
    info, c, rig, _, fit = prepare(
        h.friction,
        h.web_nmm,
        h.thumb_g,
        mu=h.mu,
        palm_backing_mm=h.backing_mm,
        dt=h.dt,
        impratio=h.imp,
        mass=h.mass,
        stop_inset_deg=h.inset_deg,
        diameter_error_mm=h.diameter_error_mm,
    )
    # Only the return and web remain on the thumb. Its pull comes from its weight.
    drag = "likely" if h.friction == "nominal" else "bad"
    law, _ = side_law(drag, 0, h.web_nmm, tube_rad=0)
    c = replace(c, net_thumb_nmm=law)
    xml, _ = scene(c, rig, fit=fit)
    root = ET.fromstring(xml)
    root.remove(root.find("actuator"))
    ten = root.find("tendon")
    ten.clear()
    wb = root.find("worldbody")
    bottle = wb.find("body[@name='bottle']")
    wb.remove(bottle)
    key = root.find("keyframe/key")
    pose = np.fromstring(key.get("qpos"), sep=" ")
    key.attrib.pop("ctrl")
    names = [t.get("name") for t in wb.iter("joint")]
    angles = pose[[names.index(n) for n in HINGES]]
    down = fit["axis_down"]
    # Offsets are perpendicular to gravity so the starting shelf height is constant.
    away = np.array([0.0, 0.0, -1.0])
    away -= down * (down @ away)
    away /= np.linalg.norm(away)
    pose[-7:-4] += 1e-3 * (h.palm_gap_mm * away + h.lateral_mm * np.cross(down, away))
    spring, weight, offset = [], [], []
    for n in NAMES:
        mass = info["grams"][n] * 0.001 * (1 if n == "thumb_side" else h.scale)
        w = mass * G
        r = ROUTES[n]
        share = float(r["share_" + h.friction])
        if h.lower_pull:
            mass *= share
            w = mass * G
            share = 1.0
        # Dry friction may oppose either direction. The starting resistance
        # is a fixed estimate from the tabulated weight, not a cap on tension.
        slide = "drop_" + n
        body = ET.SubElement(wb, "body", name="weight_" + n)
        ET.SubElement(
            body, "inertial", pos="0 0 0", mass=str(mass), diaginertia=".001 .001 .001"
        )
        ET.SubElement(
            body,
            "joint",
            name=slide,
            type="slide",
            axis=vec(down),
            range=vec([-0.2, FALL]),
            limited="true",
            frictionloss=str(w * (1 - share)),
            solreflimit=".001 1",
            solimplimit=".998 .9999 .0002",
            damping=str(h.damping),
            solreffriction=".001 1",
            solimpfriction=".9999 .9999 .001",
        )
        idx, a = branch(n, rig.cable_mu, drag, revised)
        k = stiffness(n, h.friction) * 1000 * h.k_scale
        # Positive slide coordinate goes down. Finger closure shortens the line.
        # The general spring is inactive through the open half-space below rest.
        delta = h.slack_all_mm + (h.slack_mm if n == h.error_line else 0)
        x0 = -float(a @ angles[idx : idx + len(a)])
        rest = x0 - w * share / k + 0.001 * delta
        element = ET.SubElement(
            ten, "fixed", name=n, stiffness=str(k), springlength=vec([-0.5, rest])
        )
        ET.SubElement(element, "joint", joint=slide, coef="1")
        for j, arm in enumerate(a):
            ET.SubElement(element, "joint", joint=HINGES[idx + j], coef=str(-arm))
        weight.append(w)
        spring.append(k)
        offset.append(-0.4 * w * share / k if h.ramp_s else 0.0)
    wb.append(bottle)
    key.set("qpos", vec(np.r_[pose[:-7], offset, pose[-7:]]))
    free = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    table = ET.SubElement(
        wb, "body", mocap="true", name="table", pos=vec(pose[-7:-4] + 0.075 * down)
    )
    ET.SubElement(
        table,
        "geom",
        name="stand",
        type="plane",
        zaxis=vec(-down),
        size=".1 .1 .002",
        contype="1",
        conaffinity="2",
        priority="1",
        friction=".4 0 0",
        condim="3",
        solref=".002 1",
        solimp=".90 .95 .001",
    )
    stage = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    assert (
        free.nu == free.neq == free.nmocap == 0
        and free.ntendon == 10
        and stage.nq == free.nq
    )
    return stage, free, c, down, np.array(spring), np.array(weight), np.array(offset)


def run(h, seconds=30.0, detail=False, revised=None):
    stage, m, c, down, K, W, offset = setup(h) if revised is None else setup(h, revised)
    d = mj.MjData(stage)
    mj.mj_resetDataKeyframe(stage, d, 0)
    hinges, foam, ob = addresses(m)
    ids = np.array([m.joint("drop_" + n).id for n in NAMES])
    assert np.array_equal(ids, m.jnt_qposadr[ids])
    start = d.qpos[hinges]
    start_bottle = d.qpos[ob : ob + 3].copy()
    duration = max(h.ramp_s + 0.35, 1.6)
    first, second, last = np.rint(
        np.array([duration, c.transfer_s, seconds]) / h.dt
    ).astype(int)
    if not all(v > 0 for v in (first, second, last)):
        raise ValueError("empty phase")
    ground = d.mocap_pos[0].copy()
    rest = stage.tendon_lengthspring[:, 1].copy()
    peak = np.zeros(10)
    maximum = np.zeros(10)
    lowest = np.full(10, np.inf)
    normal_max = np.zeros(16)
    squash = np.zeros(16)
    seat = np.zeros(5)
    trace = []
    axial = move = angle = drift = 0.0
    support = 0.0
    rate = round(0.001 / h.dt)

    def observe(model, state):
        nonlocal peak, normal_max, seat, drift
        normal, sides = measure(model, state, hinges)
        normal_max = np.maximum(normal_max, normal)
        seat = np.maximum(seat, sides)
        drift = max(drift, np.rad2deg(abs(state.qpos[hinges] - start)).max())
        squash[list(foam)] = np.maximum(
            squash[list(foam)], state.qpos[list(foam.values())] * 1e3
        )
        return normal

    def watch(state):
        nonlocal axial, move, angle
        dz = 1e3 * (state.qpos[ob : ob + 3] - before)
        axial = max(axial, abs(dz @ down))
        move = max(move, np.linalg.norm(dz))
        angle = max(
            angle,
            np.rad2deg(
                np.arccos(
                    np.clip(
                        -state.body("bottle").xmat.reshape(3, 3)[:, 2] @ down, -1, 1
                    )
                )
            ),
        )

    for k in range(first + second):
        if k < first:
            u = 1 if not h.ramp_s else min(1.0, k * h.dt / h.ramp_s)
            # Support under the hangers, which gently withdraws only in this
            # pre-seated trial. No simulated servo draws or supports the hand.
            stage.jnt_range[ids, 1] = offset + (FALL - offset) * u * u * (3 - 2 * u)
        else:
            if k == first:
                before = d.qpos[ob : ob + 3].copy()
            t = (k - first + 1) * c.transfer_steps / second
            j = min(int(t), c.transfer_steps - 1)
            v = min(1.0, (t - j) * 4)
            d.mocap_pos[0] = (
                ground
                + down
                * 0.001
                * c.transfer_mm
                * (j + v * v * (3 - 2 * v))
                / c.transfer_steps
            )
        mj.mj_step(stage, d)
        # Inspect every step through the ramp and transfer.
        peak = np.maximum(peak, K * (d.ten_length - rest))
        if k % rate == 0 or k == first + second - 1:
            observe(stage, d)
            if k >= first:
                watch(d)
    if np.any(d.warning.number):
        raise RuntimeError("unstable set-down")
    force = np.zeros(6)
    for i, b in enumerate(d.contact):
        if stage.geom("stand").id in b.geom:
            mj.mj_contactForce(stage, d, i, force)
            support += force[0]
    transfer_travel = move
    seating_change = 1e3 * np.linalg.norm(before - start_bottle)
    at_release = d.qpos[ob : ob + 3].copy()
    before_peak = peak.copy()
    after = mj.MjData(m)
    after.qpos[:] = d.qpos
    after.qvel[:] = d.qvel
    mj.mj_forward(m, after)
    floor_margin = FALL
    step = 0
    dt = round(0.05 / h.dt)
    while step < last and move <= 30 and angle <= 30:
        # High sampling rate through the transient. Afterwards the slowly
        # creeping hold is sampled at 2 ms, including the final sample.
        stepn = min(
            last - step,
            1 if step < round(0.35 / h.dt) else round(0.002 / h.dt),
            dt - step % dt,
        )
        mj.mj_step(m, after, nstep=stepn)
        step += stepn
        tension = np.maximum(0, K * (after.ten_length - rest))
        maximum = np.maximum(maximum, tension)
        lowest = np.minimum(lowest, tension)
        floor_margin = min(floor_margin, FALL - after.qpos[ids].max())
        if step % rate == 0 or step == last or stepn > 1 or step == 1:
            normal = observe(m, after)
            watch(after)
            if detail and (step == 1 or step % dt == 0 or step == last):
                trace.append(
                    (
                        after.time,
                        0.0,
                        angle,
                        normal.sum(),
                        after.ncon,
                        after.qpos[np.r_[hinges, ob : ob + 7]],
                    )
                )
    if np.any(after.warning.number) or abs(after.time - h.dt * step) > 1e-6:
        raise RuntimeError("unstable free motion")
    if step == 0:
        lowest[:] = 0
    peak = np.maximum(peak, maximum)
    limits = [crown(j, c.foam)[1] for j in foam]
    crushed = np.array(list(foam))[squash[list(foam)] > limits].tolist()
    clearance = (
        c.transfer_mm
        - axial
        - (32.5 + h.diameter_error_mm / 2) * np.sin(np.deg2rad(min(90, angle)))
    )
    tip = normal_max[[3, 6, 9, 12, 15]].max()
    failures = [n for n, t, limit in zip(NAMES, peak, LIMIT, strict=True) if t > limit]
    ok = (
        step == last
        and after.time >= TARGET["hold_seconds"] - 1.0e-6
        and move <= 2
        and angle <= 5
        and support < 1e-5
        and clearance > 0
        and seat[:4].max() <= 100
        and seat[-1] <= 850
        and not crushed
        and tip <= 5
        and floor_margin > 0
        and lowest.min() > 0
    )
    out = dict(
        settings=asdict(h),
        simulated_s=after.time,
        screen=bool(ok),
        within_limits=bool(ok and not failures),
        max_travel_mm=move,
        seating_mm=seating_change,
        transfer_peak_mm=transfer_travel,
        free_drift_mm=1e3 * np.linalg.norm(after.qpos[ob : ob + 3] - at_release),
        final_hinges_deg=np.rad2deg(after.qpos[hinges]),
        max_tilt_deg=angle,
        max_axial_mm=axial,
        minimum_catch_clearance_bound_mm=clearance,
        transfer_end_support_n=support,
        hanger_clearance_mm=floor_margin * 1000,
        peak_seat_nmm=seat,
        max_tip_n=tip,
        over_compressed=crushed,
        max_angle_change_deg=drift,
        over_limit=failures,
        final_side_deg=np.rad2deg(after.qpos[hinges[::4]]),
        spring_n_mm=K * 0.001,
        weight_n=W,
        peak_seating_n=before_peak,
        peak_free_n=maximum,
        min_free_n=lowest,
    )
    if detail:
        out["trace"] = trace
    return out


def jobs():
    base = Hangers()
    for param in (
        {},
        {"mu": 0.8},
        {"mu": 1.0},
        {"mu": 1.4},
        {"friction": "adverse"},
        {"web_nmm": 22.0},
        {"thumb_g": 350},
        {"mass": 1.06},
        {"backing_mm": 0.0},
        {"inset_deg": 0.1},
        {"dt": 0.000125},
        {"ramp_s": 0.0},
        {"k_scale": 0.5},
        {"k_scale": 2.0},
        {"damping": 0.1},
        {"slack_mm": 1.0},
        {"slack_mm": -1.0},
        {"diameter_error_mm": -1.0},
        {"diameter_error_mm": 1.0},
        {"scale": 0.9},
        {"scale": 0.8},
        {"imp": 8000.0},
        {"imp": 32000.0},
        {"mu": 0.95},
        {"mu": 0.9},
        {"mu": 1.0, "friction": "adverse"},
        {"mu": 1.0, "web_nmm": 22.0},
        *({"palm_gap_mm": s} for s in [-2.0, -1.0, 1.0, 2.0]),
        *({"lateral_mm": s} for s in [-2.0, -1.0, 1.0, 2.0]),
    ):
        yield replace(base, **param)
        yield replace(base, lower_pull=True, **param)


def replay():
    """Check the free-weight pose against the installed solids, including hard stops."""
    from .saddle import assembled, passage
    from ..kit.loaded import check

    parts = assembled(True)
    records = {}
    for name, h in [
        ("nominal", Hangers()),
        ("lighter", Hangers(scale=0.8)),
        ("adverse", Hangers(friction="adverse")),
        ("lower", Hangers(lower_pull=True, mu=1.0)),
    ]:
        r = run(h, detail=True)
        out = check(r, parts, setup(h)[2])
        out["line_gaps"] = passage(
            parts,
            (
                (k, {n: np.asarray(q) for n, q in angles.items()})
                for k, angles in out["angles_deg"].items()
            ),
        )
        out.update(
            settings=asdict(h),
            peak_line_n=np.maximum(r["peak_seating_n"], r["peak_free_n"]),
            travel_mm=r["max_travel_mm"],
        )
        print(
            name,
            out["rigid_stop_replay"],
            min(out["foam_room_mm"].values()),
            out["line_gaps"],
            flush=True,
        )
        records[name] = out
        write(HERE / "hanger_replay.json", records)


def main():
    with ProcessPoolExecutor(6) as pool:
        rows = list(pool.map(run, jobs()))
    write(
        HERE / "hangers.json",
        dict(
            scope="ten independent weights, no motor drive, pre-seated object",
            order=NAMES,
            limits=LIMIT,
            results=rows,
            paired_pass=[
                a["within_limits"] and b["within_limits"]
                for a, b in zip(rows[::2], rows[1::2], strict=True)
            ],
        ),
    )
    for r in rows:
        print(
            {k: v for k, v in r["settings"].items() if v != getattr(Hangers(), k)},
            round(r["max_travel_mm"], 3),
            round(r["minimum_catch_clearance_bound_mm"], 2),
            round(max(r["peak_seating_n"] - LIMIT), 3),
            r["over_limit"],
            r["within_limits"],
        )


if __name__ == "__main__":
    import argparse

    p = argparse.ArgumentParser()
    p.add_argument("--replay", action="store_true")
    if p.parse_args().replay:
        replay()
    else:
        main()
