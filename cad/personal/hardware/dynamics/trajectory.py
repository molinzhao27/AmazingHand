"""Replay the *resulting* MuJoCo joint motion against the 67 CAD bodies.

Run from cad/personal after balance.py. The sampled input is a virtual spring
displacement, never a servo setpoint. The simulated joints have compliant
limits. Test the actual positions, including any simulated stop overtravel.
"""

import argparse
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace

import mujoco
import numpy as np

import model as M
import check as sim
from hardware.frames import Kinematics, write, ASM
from hardware.check import Interference
from rig import NAMES

SRC = Path(__file__).parent
STAGES = ("rest", "clear", "folded", "fist", "unfold_thumb", "open_fingers", "return")


def replay(stages, step=0.45, gravity="palm_down", friction=0.0):
    m = mujoco.MjModel.from_xml_path(str(SRC / "trimmed.xml"))
    b = SimpleNamespace(m=m, d=mujoco.MjData(m))
    m.opt.gravity[:] = np.array(M.GRAVITY[gravity]) * 9.81
    m.dof_frictionloss[:] = friction
    sim.rest(b)
    for stage in STAGES:
        cmd = [stages[stage]["input_mm_rel_rest"][n] for n in M.ACTUATORS]
        frames = []

        def capture():
            frames.append(
                (b.d.time, np.degrees(b.d.qpos.copy()), -b.d.actuator_force.copy())
            )

        sim.go(b, cmd, ramp=step, sample=capture)
        yield stage, frames, m


def verify(steps, gravity):
    h = Kinematics()
    ref = json.loads((SRC / "trimmed.json").read_text())["trials"]["nominal"]
    test = Interference()
    peak = np.zeros(10)
    table, samples, limits = {}, [], []
    for name, frames, m in replay(ref, gravity=gravity):
        print("Check", name, len(frames), "time steps", flush=True)
        ids = {
            n: np.array([m.joint(k).qposadr[0] for k in (n + "_side", *M.hinges(n))])
            for n in NAMES
        }
        peak = np.maximum(peak, np.amax([f[2] for f in frames], axis=0))
        q = np.vstack([f[1] for f in frames])
        low, high = np.degrees(m.jnt_range.T)
        limits.append(max(0.0, np.max(low - q), np.max(q - high)))
        # Sample by cumulative angular displacement so long settling intervals
        # do not crowd out the fast initial swing. Preserve every endpoint.
        arc = np.r_[0.0, np.cumsum(np.max(np.abs(np.diff(q, axis=0)), axis=1))]
        idx = np.unique(
            np.r_[np.searchsorted(arc, np.linspace(0, arc[-1], steps + 1)), len(q) - 1]
        )
        if arc[-1] < 0.1:
            idx = [len(q) - 1]
        for i in idx:
            p = {n: q[i, j] for n, j in ids.items()}
            label = f"{name}@{frames[i][0]:.4f}"
            test.place(h.world(p) @ h.neutral_inv)
            test.rigid(label, name if i == len(q) - 1 else None)
            samples.append([name, round(frames[i][0], 5), q[i].round(4)])
        table[name] = {
            "elapsed_s": round(frames[-1][0], 4),
            "samples": len(idx),
            "end_error_vs_rounded_replay_deg": round(
                max(
                    float(np.max(abs(q[-1, j] - ref[name]["reached_deg"][n])))
                    for n, j in ids.items()
                ),
                5,
            ),
        }
    info = {
        "scope": "Static replay of sampled dynamic motion on rigid solids. No contact response, cables, preload tolerances or fabric.",
        "gravity": gravity,
        "step_sha256": hashlib.sha256((ASM / "hand_10.step").read_bytes()).hexdigest(),
        "model_sha256": hashlib.sha256((SRC / "trimmed.xml").read_bytes()).hexdigest(),
        "counts": dict(test.count),
        "stages": table,
        "peak_line_N": dict(zip(M.ACTUATORS, peak.round(4))),
        "max_stop_overtravel_deg": round(float(max(limits)), 6),
        "overlaps": test.errors,
        "closest_digits": test.closest,
        "endpoint_gaps_mm": test.endpoints,
    }
    print(
        info["counts"],
        "overtravel",
        info["max_stop_overtravel_deg"],
        "deg",
        "interferences",
        len(test.errors),
    )
    write(
        ASM.parents[1] / "out/hardware" / f"replay_{gravity}.json",
        {"hinges": [m.joint(i).name for i in range(m.njnt)], "samples": samples},
    )
    if steps >= 8 and gravity == "palm_down":
        write(SRC / "trajectory.json", info)
    if test.errors:
        raise SystemExit("Review overlaps before using the motion.")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--steps", type=int, default=16)
    p.add_argument("--gravity", choices=M.GRAVITY, default="palm_down")
    args = p.parse_args()
    verify(args.steps, args.gravity)
