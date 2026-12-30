"""Can staged pull-only tendons form an outside-thumb fist?

Solve the elastic forces at the two target poses first. Then simulate forward
from rest with only ten inputs. The inverse step supplies test targets for
springs, not a claim that an off-the-shelf cord has these properties.
"""

import argparse
import csv
from pathlib import Path

import mujoco
import numpy as np

import model as M
import check
from hardware.frames import Kinematics, write
from hardware.poses import presets
from rig import NAMES

MM = M.MM
# Nominal line tensions in newtons at the finger, not the desk. The thumb
# has a short dorsal span and needs lower preload. Bench tune every span.
REST = np.array([2.0, 2.0, 2.0, 2.0, 1.2])
CLOSED = np.array([4.8, 4.8, 4.6, 4.0, 2.65])


def place(b, target):
    for n in NAMES:
        for j, q in zip([n + "_side", *M.hinges(n)], target[n], strict=True):
            b.d.joint(j).qpos[0] = np.radians(q)
    b.d.qvel[:] = 0
    mujoco.mj_forward(b.m, b.d)


def measure(b, pose, tension):
    """Length and tension of each local return at a static, unsupported target."""
    place(b, pose)
    result = {}
    for i, n in enumerate(NAMES):
        g = b.geo[n]
        angles = pose[n][1:]
        load = np.array([b.d.joint(j).qfrc_bias[0] / MM for j in M.hinges(n)])
        length = np.array(
            [b.d.tendon(j + "_elastic").length[0] / MM for j in M.hinges(n)]
        )
        af = np.array(
            [M.digit.flexor_at(g.dims, k, a)[1] for k, a in enumerate(angles)]
        )
        ae = np.array(
            [M.digit.elastic_at(g.dims, k, a)[1] for k, a in enumerate(angles)]
        )
        force = (tension[i] * af - load) / ae
        if np.min(force) <= 0:
            raise ValueError((n, "elastic cannot push", force))
        result[n] = (length, force)
    return result


def equilibrium(b, poses):
    for t, g in zip(REST, b.geo.values(), strict=True):
        g.hold_n = t
    cal = M.calibrate(b.geo, b.a)
    start = measure(b, poses["rest"], REST)
    end = measure(b, poses["fist"], CLOSED)
    rows = []
    for n in NAMES:
        a, t0 = start[n]
        z, t1 = end[n]
        k = (t1 - t0) / (z - a)
        free = a - t0 / k
        if np.any(k <= 0) or np.any(free < 1):
            raise ValueError((n, "linearly unstable or negative free length", k, free))
        if not np.allclose(t0, cal[n]["elastic_n"], atol=1e-5):
            raise ValueError("Inconsistent preload")
        cal[n].update(elastic_n_mm=k, elastic_free_mm=free)
        for i, name in enumerate(M.hinges(n)):
            data = [
                free[i],
                k[i],
                a[i],
                t0[i],
                z[i],
                t1[i],
                z[i] / free[i] - 1,
                free[i] * k[i],
            ]
            rows.append([name, *np.round(data, 4)])
    return cal, rows


def control(b, pose, tension):
    """Static inverse of the same MuJoCo line spring and equivalent side guides."""
    place(b, pose)
    out = np.zeros(10)
    for i, n in enumerate(NAMES):
        g = b.geo[n]
        q = pose[n][0]
        joint = b.d.joint(n + "_side")
        load = (joint.qfrc_bias[0] - joint.qfrc_passive[0]) / MM
        sidearm = float(M.side.arms(g.side_spans, q))
        coupling = float(M.side.arms(g.flex_spans, q)) if g.flex_spans else 0.0
        sideforce = (load - coupling * tension[i]) / sidearm
        if q <= g.hinge["limits"][0] + 1.0e-8 and sideforce >= 0:
            sideforce = 0.0
        if sideforce < -0.001 or sideforce > b.a.line_cap_n:
            raise ValueError((n, q, "side force outside budget", sideforce))
        for kind, idx, t in (("flex", i, tension[i]), ("side", i + 5, sideforce)):
            tendon = b.d.tendon(n + "_" + kind)
            out[idx] = (
                b.cal[n][kind][0] - tendon.length[0]
            ) / MM + t / b.a.line_n_per_mm
    if np.any(out < b.m.actuator_ctrlrange[:, 0] - 1e-5) or np.any(
        out > b.m.actuator_ctrlrange[:, 1] + 1e-5
    ):
        raise ValueError(("out of range", out))
    return out


def record(b, target, cmd):
    check.go(b, cmd, ramp=0.45)
    angles = {n: np.r_[check.q(b, n)] for n in NAMES}
    return {
        "input_mm_rel_rest": dict(zip(M.ACTUATORS, cmd.round(4), strict=True)),
        "reached_deg": {n: row.round(3) for n, row in angles.items()},
        "tip_error_mm": {
            n: round(
                float(
                    np.linalg.norm(
                        check.tip(b, n)
                        - check.analytic(b.geo[n], target[n][0], target[n][1:])[1]
                    )
                ),
                4,
            )
            for n in NAMES
        },
        "max_joint_error_deg": round(
            max(float(np.abs(angles[n] - target[n]).max()) for n in NAMES), 4
        ),
        "tensions_n": dict(
            zip(M.ACTUATORS, (-b.d.actuator_force).round(3), strict=True)
        ),
    }


def run(path, out):
    b = M.build(path)
    h = Kinematics(__import__("json").loads(Path(path).read_text()))
    poses = presets(h)
    cal, rows = equilibrium(b, poses)
    out.mkdir(exist_ok=True, parents=True)
    with (out / "spring_targets.csv").open("w", newline="") as f:
        c = csv.writer(f, lineterminator="\n")
        c.writerow(
            [
                "joint",
                "relaxed_active_span_mm",
                "rate_N_per_mm",
                "rest_span_mm",
                "rest_N",
                "fist_span_mm",
                "fist_N",
                "peak_strain_ratio",
                "effective_EA_N",
            ]
        )
        c.writerows(rows)
    b.cal = cal
    text = M.xml(b.geo, b.a, cal, source=b.source)
    (out / "trimmed.xml").write_text(
        text.replace("Generated by model.py", "Generated by balance.py")
    )
    b.m = mujoco.MjModel.from_xml_path(str(out / "trimmed.xml"))
    b.d = mujoco.MjData(b.m)
    check.rest(b)
    # Release the thumb while keeping its swing on the outer stop. The
    # desired zero bend may miss if an elastic goes slack near extension.
    presets_by_tension = {
        "rest": REST,
        "clear": np.r_[REST[:4], 0.0],
        "folded": np.r_[CLOSED[:4], 0.0],
        "fist": CLOSED,
    }
    ctrl = {k: control(b, poses[k], v) for k, v in presets_by_tension.items()}
    for name in ["clear", "folded"]:
        ctrl[name][4] = b.m.actuator_ctrlrange[4, 0]
    if np.linalg.norm(ctrl["rest"]) > 1.0e-4:
        raise ValueError(("wrong rest", ctrl["rest"]))
    info = {"input": b.source, "rest_N": REST, "fist_N": CLOSED, "trials": {}}
    for case, gravity, loss in [
        ("nominal", "palm_down", 0.0),
        ("with_joint_friction", "palm_down", 0.001),
        ("flipped", "palm_up", 0.0),
    ]:
        b.m = mujoco.MjModel.from_xml_string(
            M.xml(b.geo, b.a, cal, gravity=gravity, friction=loss)
        )
        b.d = mujoco.MjData(b.m)
        check.rest(b)
        trial = info["trials"][case] = {}
        for label, pose in [
            ("rest", "rest"),
            ("clear", "clear"),
            ("folded", "folded"),
            ("fist", "fist"),
            ("unfold_thumb", "folded"),
            ("open_fingers", "clear"),
            ("return", "rest"),
        ]:
            trial[label] = record(b, poses[pose], ctrl[pose])
        print(case, {k: v["max_joint_error_deg"] for k, v in trial.items()})
    write(out / "trimmed.json", info)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--interfaces", type=Path, default=M.side.REAL)
    ap.add_argument("--out", type=Path, default=M.HERE)
    args = ap.parse_args()
    run(args.interfaces, args.out)
