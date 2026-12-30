"""Direct, independent hanging weights on the flat fixture, no servo or differential.

Use the bottle pose to linearize the tendon arms. The sled is constrained in
height and tilt. It can move in both horizontal directions and yaw, with
no rolling resistance and NO end stops to prop it up. An external force at
the centre models a calibrated pull at the post. This is a check on the
proposed experiment only. The free-body study uses none of these supports.
"""

import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from ..fixture import loads
from .contact import (
    FITS,
    HERE,
    HINGES,
    NOMINAL,
    TARGET,
    Case,
    G,
    M,
    crown,
    measure,
    scene,
    vec,
)
from .statics import encode


def setup(stage, *, mu=0.8, shim=0.0, pull_scale=1.0, yaw=True):
    # No nominal sleeve losses are applied twice. "transmission" applies
    # the Bowden and guide turns to *each* branch after the external wheel.
    weights = loads.STAGES[stage - 1]
    factor = 0.001 * G * (1 - loads.wheel_loss()) * pull_scale
    total = weights["assist"] + weights["main"]
    # This scene has no equalizer. Summing two CONSTANT loads in the same
    # column is exact when their *measured* ratio is imposed at every instant.
    rig = replace(
        NOMINAL,
        pulley_gain=1.0,
        pulley_eff=1.0,
        assist_share=weights["assist"] / total,
        max_input=total * factor,
        max_thumb=weights["thumb"] * factor,
    )
    case = Case(mu=mu, line_n_mm=0.0, seat_s=0.0)
    fit = FITS[0]
    axis = np.r_[fit["axis_down"][:2], 0.0]
    axis /= np.linalg.norm(axis)
    up = np.array([0.0, 0.0, 1.0])
    across = np.cross(up, axis)
    xml, _ = scene(case, rig)
    root = ET.fromstring(xml)
    root.find("option").set("gravity", vec(-G * up))
    for a in root.find("actuator"):
        a.set("biasprm", "0 0 0")
    bottle = root.find(".//body[@name='bottle']")
    bottle.remove(bottle.find("freejoint"))
    bottle.set("pos", vec((np.array(fit["center_mm"]) + shim * up) * 0.001))
    rotation = Rotation.from_matrix(np.column_stack([across, -up, -axis]))
    bottle.set("quat", vec(rotation.as_quat(scalar_first=True)))
    axes = [("along", axis)]
    axes.append(("across", across))
    axes.append(("yaw", up))
    if isinstance(yaw, tuple) and len(yaw) == 3:
        axes.append(("roll", axis))
    for name, v in axes:
        ET.SubElement(
            bottle,
            "joint",
            type="hinge" if name in ("yaw", "roll") else "slide",
            name=name,
            axis=vec(rotation.inv().apply(v)),
            limited="false",
            damping="0",
            stiffness="0",
            armature="0",
        )
    # Uniform plank estimate plus bottle and PETG. Only mass and yaw inertia
    # affect the constrained motion.
    inertia = bottle.find("inertial")
    plank = loads.SLED_G * 0.001
    moment = M * (0.15**2 + 3 * 0.0325**2) / 12.0 + plank * (0.3**2 + 0.07**2) / 12.0
    inertia.set("mass", str(M + plank))
    inertia.set("diaginertia", vec([moment] * 3))
    key = root.find("keyframe/key")
    prev = np.fromstring(key.get("qpos"), sep=" ")
    key.set("qpos", vec(np.r_[prev[:-7], np.zeros(len(axes))]))
    key.set("ctrl", vec([rig.max_input] * 4 + [rig.max_thumb]))
    model = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    data = mj.MjData(model)
    mj.mj_resetDataKeyframe(model, data, 0)
    mj.mj_forward(model, data)
    assert model.nv == model.nq and not model.neq
    # The manual fixture's thumb side weight pre-seats the carrier. Model
    # only its net reaction into the stop, as in the unsupported study.
    return model, data


def run(job):
    stage, mu, shim, yaw, force, duration = job
    model, d = setup(stage, mu=mu, shim=shim, yaw=yaw)
    joints = np.array([model.joint(k).id for k in HINGES])
    start = d.qpos[joints].copy()
    foam = [(j, model.joint(f"foam_{j}").id) for j in range(16) if j != 13]
    aname = model.joint("along").id
    idx = [aname, model.joint("across").id]
    peak = np.zeros(16)
    moments = np.zeros(5)
    crush = np.zeros(16)
    worst, tip, drift, travel = 0.0, 0.0, 0.0, 0.0
    peg = angle = 0.0
    before = None
    peak_reaction = np.zeros(2)
    v_min = np.full(2, 99.0)
    z_max = spin = 0.0
    deviation = np.zeros(2)
    if yaw is not True and not isinstance(yaw, tuple):
        raise ValueError("must allow yaw")
    # First-order lateral displacement of the tracks at the thumb/little
    # supports. Smooth force cut-off permits a marble to skate if overloaded.
    arms = np.array([-0.135, 0.130])
    foot_min = np.full(3, 1.0e6)
    tip_limit = 0.0
    world = model.body("bottle").id
    along = np.r_[FITS[0]["axis_down"][:2], 0.0]
    along /= np.linalg.norm(along)
    basis = np.array([along, np.cross([0.0, 0.0, 1.0], along), [0.0, 0.0, 1.0]])
    force_seen = np.zeros(3)
    f = np.zeros(2)
    grid = np.linalg.inv(
        [[1.0, 1.0, 1.0], [-0.135, 0.130, 0.130], [0.0, -0.024, 0.024]]
    )
    ready = 0.6
    ramp = 0.8
    dt = model.opt.timestep
    last = round((duration + ready + ramp) / dt)
    stride = round((0.001 if isinstance(yaw, tuple) else 0.005) / dt)
    while d.time < (last - 0.1) * dt:
        if before is None and d.time >= ready - 0.1 * dt:
            before = d.qpos[idx].copy()
        u = np.clip((d.time - ready) / ramp, 0.0, 1.0)
        d.qfrc_applied[aname] = force * u * u * (3 - 2 * u)
        if isinstance(yaw, tuple):
            slack, cap = yaw[:2]
            offset = d.qpos[aname + 1] + arms * d.qpos[aname + 2]
            speed = d.qvel[aname + 1] + arms * d.qvel[aname + 2]
            depth = np.maximum(0.0, abs(offset) - slack * 0.001)
            restoring = np.where(
                depth > 0,
                np.minimum(
                    cap,
                    np.maximum(0.0, depth * 11000.0 + speed * np.sign(offset) * 18.0),
                ),
                0.0,
            )
            f = -np.sign(offset) * restoring
            d.qfrc_applied[aname + 1] = f.sum()
            d.qfrc_applied[aname + 2] = f @ arms
            peak_reaction = np.maximum(peak_reaction, restoring)
            deviation = np.maximum(deviation, abs(offset) * 1000.0)
        mj.mj_step(model, d, nstep=stride)
        if np.any(d.warning.number) or not np.isfinite(d.qpos).all():
            raise RuntimeError("Unstable sled model")
        pos = d.qpos[idx]
        travel = max(travel, np.linalg.norm(pos) * 1000.0)
        theta = d.qpos[aname + 2]
        co, si = np.cos(theta), np.sin(theta)
        # The pins sit off centre. A small yaw can use up their clearance
        # before the bottle centre has moved six millimetres.
        angle = max(angle, abs(np.rad2deg(theta)))
        pegs = np.array([[-122.0, 24.0], [140.0, 0.0]])
        peg = max(
            peg,
            np.max(
                np.linalg.norm(
                    pos * 1000.0 + pegs @ np.array([[co - 1.0, si], [-si, co - 1.0]]),
                    axis=1,
                )
            ),
        )
        if before is not None:
            worst = max(worst, abs(pos[0] - before[0]) * 1000.0)
        normals, reactions = measure(model, d, joints)
        mj.mj_rnePostConstraint(model, d)
        torque, force_seen = d.cfrc_ext[world].reshape(2, 3) @ basis.T
        # A turn at the thumb/little tracks applies a couple about the
        # bottle axis. Count the normal reactions a perfectly rigid sled
        # would need at its three balls to balance that couple.
        load = G * (M + 0.001 * loads.SLED_G)
        if isinstance(yaw, tuple) and len(yaw) == 3:
            spin = max(spin, abs(d.qpos[aname + 3]) * 180 / np.pi)
        z_max = max(z_max, force_seen[2])
        # Load balance of the bottle alone, supported by two V blocks.
        # No hold-down. Each V can supply lateral force up to the vertical.
        arm = np.array([[0.062, -1.0], [0.045, 1.0]]) / 0.107
        v_load = arm @ np.array([M * G - force_seen[2], torque[1]])
        side_load = arm @ np.array([-force_seen[1], -torque[2]])
        v_min = np.minimum(v_min, v_load - np.abs(side_load))
        lever = 0.0655 + 0.001 * shim
        bearing = grid @ np.array(
            [
                load - force_seen[2],
                torque[1] - 0.010 * load,
                -torque[0] - lever * f.sum(),
            ]
        )
        foot_min = np.minimum(foot_min, bearing)
        tip_limit = max(
            tip_limit, max(abs(f) / np.maximum(0.001, [bearing[0], bearing[1:].sum()]))
        )
        peak = np.maximum(peak, normals)
        moments = np.maximum(moments, reactions)
        tip = max(tip, max(normals[[3, 6, 9, 12, 15]]))
        for j, q in foam:
            crush[j] = max(crush[j], d.qpos[q] * 1000.0)
        drift = max(drift, np.rad2deg(abs(d.qpos[joints] - start)).max())
        # End at first peg contact. Negative estimated seat reactions are
        # preserved as independent invalidators even if motion remains small.
        if peg >= 6.0:
            break
    loads_at_sled = d.ctrl.copy()
    result = {
        "stage": stage,
        "guide_specs": yaw if isinstance(yaw, tuple) else None,
        "peak_guide_n": peak_reaction,
        "margin_v_n": v_min,
        "max_roll": spin,
        "max_lift": z_max,
        "minimum_rolling_support_n": foot_min,
        "peak_side_to_normal": tip_limit if isinstance(yaw, tuple) else None,
        "last_body_reaction_n": force_seen,
        "peak_guide_motion_mm": deviation,
        "friction": mu,
        "shim_mm": shim,
        "yaw_free": yaw is True,
        "parallel_guides": isinstance(yaw, tuple),
        "constant_bend_pair_and_thumb_input_n": loads_at_sled,
        "pull_n": force,
        "reached_6mm_stop": bool(peg >= 6.0),
        "time_s": d.time,
        "hold_seconds": max(0.0, d.time - ready - ramp),
        "axial_mm": worst if before is not None else None,
        "peak_tip_n": tip,
        "peak_contact_n": peak,
        "peak_support_nmm": moments,
        "peak_drift_deg": drift,
        "max_displacement_mm": travel,
        "peg_travel_mm": peg,
        "max_yaw_deg": angle,
        "over_compressed": [j for j, q in foam if crush[j] > crown(j, "firm")[1]],
    }
    result["inside_limits"] = bool(
        before is not None
        and d.time >= duration + ready + ramp - 1e-6
        and (
            not isinstance(yaw, tuple)
            or (max(peak_reaction) < yaw[1] and max(deviation) < yaw[0] + 0.3)
        )
        and min(foot_min) > 0.0
        and min(v_min) >= 0.0
        and peg < 6
        and worst <= 2
        and tip <= 5
        and not result["over_compressed"]
        and moments[-1] <= NOMINAL.max_seat_nmm
        and max(moments[:4]) <= NOMINAL.max_side_nmm
    )
    return result


def main():
    jobs = [
        (stage, 0.8, 0.0, True, loads.LOAD, TARGET["hold_seconds"])
        for stage in [1, 2, 3, 4]
    ]
    for stage in (3, 4):
        for mu, shim, yaw in [
            (0.8, 0.6, True),
            (0.8, 0.0, (1.25, 1.55)),
            (0.8, 0.0, (1.25, 1.55, True)),
            (0.4, 0.0, True),
            (0.6, 0.0, True),
            (1.0, 0.0, True),
        ]:
            jobs.append((stage, mu, shim, yaw, loads.LOAD, TARGET["hold_seconds"]))
    with ProcessPoolExecutor(max_workers=3) as pool:
        rows = list(pool.map(run, jobs))
    for r in rows:
        print(
            r["stage"],
            r["friction"],
            r["shim_mm"],
            r["yaw_free"],
            r["inside_limits"],
            np.array(
                [
                    r[k]
                    for k in (
                        "time_s",
                        "axial_mm",
                        "peak_tip_n",
                        "peak_drift_deg",
                        "max_displacement_mm",
                    )
                ],
                float,
            ).round(2),
        )
    (HERE / "sled.json").write_text(
        json.dumps(rows, indent=2, default=encode, allow_nan=False) + "\n"
    )


if __name__ == "__main__":
    main()
