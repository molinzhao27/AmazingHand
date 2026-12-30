"""Static repeatability and axis separation experiments using ten pull-only inputs.

Run with python hardware/dynamics/acceptance.py from cad/personal. Loads the
as-sliced mass groups. Command units are virtual spring displacements in the
model, NOT servo commands. No object, fabric, collision response or capstan
friction. The measured calibration required for a real hand is still unknown.
"""
import csv
import json

import mujoco
import numpy as np

import model as M
import balance as B
import check as C
from hardware.frames import ASM, write

HERE = M.HERE
NAMES = M.NAMES
POST = json.loads((ASM / "postures.json").read_text())
POSES = {label: {n: np.array(p["angles_deg"][n]) for n in NAMES}
         for label, p in POST.items()}
OPEN_RELIEF_MM = np.array([.15, .12, .12, .10, 0.])
SPREAD_N = 5.6   # model only, line force on hand side of the four drawbars
REFERENCE_K = M.ASSUMED["line_n_per_mm"]


def vector(label):
    return np.array([POST[label]["pull_from_rest_mm"][n] for n in M.ACTUATORS])


def trimmed(k):
    """Set the same rest tension in each line, even when testing softer line."""
    b = M.build(line_n_per_mm=k)
    b.cal, _ = B.equilibrium(b, POSES)
    b.text = M.xml(b.geo, b.a, b.cal, source=b.source)
    b.m = mujoco.MjModel.from_xml_string(b.text)
    b.d = mujoco.MjData(b.m)
    C.rest(b)
    return b


def returns(b, trial=False, rates=1., longer_mm=0.):
    # A secant approximation between two predicted forces at the actual
    # fitted spans. Not measured elastic behaviour or clamp hysteresis.
    with (HERE / "spring_targets.csv").open() as f:
        targets = {r["joint"]: r for r in csv.DictReader(f)}
    for n in NAMES:
        data = json.loads((HERE.parent / "elastic/out" / f"trial_{n}.json").read_text())
        for s in data["spans"]:
            name = n + "_" + s["span"]
            i = b.m.tendon(name + "_elastic").id
            if trial:
                ref = targets[name]
                a, z = [float(ref[key+"_span_mm"]) for key in ("rest", "fist")]
                f0, f1 = s["rest_n"][1], s["fist_n"][1]
                k = (f1-f0)/(z-a)
                assert k > 0 and f0 > 0 and a > f0/k
                b.m.tendon_stiffness[i] = k/M.MM
                b.m.tendon_lengthspring[i, 1] = (a-f0/k)*M.MM
            b.m.tendon_stiffness[i] *= rates
            b.m.tendon_lengthspring[i, 1] += longer_mm*M.MM
    C.rest(b)


def targets(b):
    """Recompute end pulls under different assumed total line stiffnesses."""
    cmd = {
        n: B.control(b, POSES[n], f) for n, f in {
            "rest": B.REST, "clear": np.r_[B.REST[:4], 1.26],
            "folded": np.r_[B.CLOSED[:4], 1.26], "fist": B.CLOSED,
        }.items()
    }
    # First obtain the actual open-pose tensions in the reference model.
    # Scale the trim by the difference in tension from the rest preload.
    k = b.a.line_n_per_mm
    for label in ["straight", "spread"]:
        cmd[label] = vector(label)
        cmd[label][:5] -= OPEN_RELIEF_MM
        if label == "spread":
            cmd[label][5:9] += SPREAD_N/REFERENCE_K
        if k != REFERENCE_K:
            base = trimmed(REFERENCE_K)
            C.go(base, cmd[label], ramp=.45)
            cmd[label] += (-base.d.actuator_force - np.r_[B.REST, np.zeros(5)])*(1/k - 1/REFERENCE_K)
    cmd["point"] = cmd["folded"].copy()
    cmd["point"][0] = cmd["straight"][0]
    return cmd


def record(b, target, cmd):
    assert np.isfinite(cmd).all()
    assert np.all((cmd >= b.m.actuator_ctrlrange[:, 0]) & (cmd <= b.m.actuator_ctrlrange[:, 1]))
    out = B.record(b, target, cmd)
    assert np.isfinite(b.d.qpos).all() and np.isfinite(b.d.actuator_force).all()
    angles = np.degrees(b.d.qpos)
    lo, hi = np.degrees(b.m.jnt_range.T)
    out.update(
        soft_limit_overrun_deg=round(max(0., max(lo - angles), max(angles - hi)), 5),
        peak_tip_error_mm=max(out["tip_error_mm"].values()),
        residual_speed_deg_s=round(float(np.degrees(abs(b.d.qvel).max())), 4),
    )
    return out


def axis_test(b, commands):
    """Change exactly one of the ten inputs at a time. Record cross-talk."""
    rows = {}
    for i, channel in enumerate(M.ACTUATORS):
        C.rest(b)
        n = NAMES[i % 5]
        pose = "fist" if i < 5 else ("clear" if i == 9 else "spread")
        target = {k: a.copy() for k, a in POSES["rest"].items()}
        move = np.zeros(10)
        move[i] = commands[pose][i]
        if i < 5:
            target[n][1:] = POSES[pose][n][1:]
        else:
            target[n][0] = POSES[pose][n][0]
        row = record(b, target, move)
        row["other_tip_error_mm"] = max(v for k, v in row["tip_error_mm"].items() if k != n)
        row["requested_and_reached_deg"] = [target[n], row["reached_deg"][n]]
        rows[channel] = row
        print(channel, row["requested_and_reached_deg"], row["other_tip_error_mm"])
    return rows


def run():
    b = trimmed(REFERENCE_K)
    commands = targets(b)
    assert b.m.nu == 10 and b.m.nq == 19
    out = dict(scope=__doc__.strip(),
               line_stiffness_N_mm=REFERENCE_K,
               open_extra_payout_mm=OPEN_RELIEF_MM, spread_force_N=SPREAD_N,
               isolated=axis_test(b, commands), scenarios={})
    # Hold the commands fixed apart from the last, compensated example.
    scenarios = {name:dict(orientation=name) for name in M.GRAVITY}
    scenarios.update({
        "friction_1_Nmm": dict(friction=.001),
        "trial_geometry": dict(trial=True),
        "springs_10pct_stiffer": dict(rates=1.10),
        "springs_10pct_softer": dict(rates=.90),
        "free_lengths_plus_0p1mm": dict(longer_mm=.10),
        "free_lengths_minus_0p1mm": dict(longer_mm=-.10),
        "softer_line": dict(k=2.5),
        "softer_line_retrimmed": dict(k=2.5, retrim=True),
    })
    for test, opts in scenarios.items():
        arm = trimmed(opts.get("k", REFERENCE_K))
        u = targets(arm) if opts.get("retrim") else commands
        arm.m.opt.gravity[:] = np.array(M.GRAVITY[opts.get("orientation", "palm_down")])*9.81
        arm.m.dof_frictionloss[:] = opts.get("friction", 0.)
        returns(arm, opts.get("trial", False), opts.get("rates", 1.), opts.get("longer_mm", 0.))
        result = out["scenarios"][test] = {}
        for step in ("rest", "straight", "spread", "recenter", "clear", "folded", "fist",
                     "unfold_thumb", "point", "relax", "return"):
            label = dict(recenter="straight", unfold_thumb="folded", relax="clear",
                         **{"return":"rest"}).get(step, step)
            result[step] = record(arm, POSES[label], u[label])
        print(test, {n: round(row["peak_tip_error_mm"], 2) for n, row in result.items()})
    samples = list(out["isolated"].values()) + [v for d in out["scenarios"].values() for v in d.values()]
    if max(p["residual_speed_deg_s"] for p in samples) > .05:
        raise ValueError("A sampled state was still moving. Check timestep, solver and stop stability")
    if max(p["soft_limit_overrun_deg"] for p in samples) > .05:
        raise ValueError("Excessive compliant stop deflection")
    nominal = out["scenarios"]["palm_down"]
    print("Open errors in mm:", nominal["straight"]["tip_error_mm"])
    print("Open joint angles:", nominal["straight"]["reached_deg"])
    if any(v["other_tip_error_mm"] > .01 for v in out["isolated"].values()):
        raise ValueError("Unrelated digits moved in isolated pull model")
    if nominal["fist"]["peak_tip_error_mm"] > .25:
        raise ValueError("Recheck pull solution")
    write(HERE/"acceptance.json", out)


if __name__ == "__main__":
    run()
