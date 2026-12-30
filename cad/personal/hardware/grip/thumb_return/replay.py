"""Swing the thumb out, close the fist, open it and let go, in the project's MuJoCo hand with the REAL cord law. Under a minute.

    python replay.py      writes replay.json

../../dynamics/trimmed.xml is read, never written. Its assumed 30 N mm + 0.3 N mm per degree side spring and its frictionless side line are
replaced by tune.py: cord, dowel and cord friction, tube loss and drag. The side line can only give what a capped desk pull leaves at the hinge.
"""

import json
import sys
from concurrent.futures import ProcessPoolExecutor

import mujoco
import numpy as np

import tune

DYN = tune.HW / "dynamics"
STAGES = ("clear", "folded", "fist", "unfold_thumb", "open_fingers", "return")
SEQ = json.loads((DYN / "trimmed.json").read_text())["trials"]["nominal"]
NAMES = [f"{n}_{k}" for k in ("flex", "side") for n in ("index", "middle", "ring", "little", "thumb")]
CAP = 3.95              # N at the desk, just below the stop
LINE = 2.5              # N/mm, line and tube in series, as ../../dynamics/loaded.py
WIND = 10.0             # mm/s, fastest the drum is wound by hand
STEP = 8                # solver steps between force updates, 1 ms
UP = {"bench, palm down": (0, 0, -1), "palm up": (0, 0, 1), "upright station": (0.952424, -0.304776, 0)}


LINE_IN = np.array(tune.GEO["line_in_mm"])
TABLE = np.array(json.loads((tune.HW / "interfaces.json").read_text())["thumb"]["pull_mm"])
CENTRE_ARM = np.interp(tune.SWING, TABLE[:, 0], np.gradient(TABLE[:, 2], np.radians(TABLE[:, 0])))  # bend line leverage the MuJoCo model already has


def at(table, q):
    return float(np.interp(q, tune.SWING, table))


def run(job):
    label, law, case, down, over = job
    k, two = tune.CASES[case], None
    if law == "assumed":
        out = home = 2 * tune.old_strand()
    else:
        out, home = 2 * tune.strand(over.get("cord", tune.CORD), tune.RISE, k), 2 * tune.strand(over.get("cord", tune.CORD), tune.RISE, k, back=True)
    mid, half = (out + home) / 2 * tune.CORD_ARM, (out - home) / 2 * tune.CORD_ARM
    pin = k["pin"] * tune.PIN_R
    m = mujoco.MjModel.from_xml_path(str(DYN / "trimmed.xml"))
    d = mujoco.MjData(m)
    m.opt.gravity[:] = np.array(UP[down]) * 9.81
    mujoco.mj_resetDataKeyframe(m, d, 0)
    j, a = m.joint("thumb_side"), m.actuator("thumb_side").id
    dof, adr = j.dofadr[0], j.qposadr[0]
    m.jnt_stiffness[j.id] = 0.0
    m.dof_damping[dof] *= over.get("damping", 1.0)
    m.actuator_gainprm[a], m.actuator_biasprm[a] = 0.0, 0.0  # the side line is applied below instead
    glove, cap = over.get("glove", 0.0), over.get("cap", CAP)
    pull = [0.0]

    bend = m.actuator("thumb_flex").id

    def forces(line):
        """line: mm taken in, or None for a released line."""
        q = float(np.degrees(d.qpos[adr]))
        strand, arm = at(mid, q) / tune.CORD_ARM, at(tune.ARM, q)
        t, rub = 0.0, at(half, q)
        if line is None:
            rub += k["drag"] * arm
        else:
            keep = float(np.exp(-k["mu"] * (at(tune.TURN, q) + tune.TUBE)))
            t = float(np.clip(LINE * (line - at(LINE_IN, q)), 0, cap * keep))
            pull[0] = max(pull[0], t / keep)
        torque = t * arm - at(mid, q) - glove * max(q, 0) / 36
        torque -= d.actuator_force[bend] * (at(tune.BEND_ARM, q) - at(CENTRE_ARM, q))
        d.qfrc_applied[dof] = torque * 1e-3
        m.dof_frictionloss[dof] = (rub + pin * (strand + t)) * 1e-3

    def go(ctrl, target, seconds, ramp=0.4):
        """Fingers follow the stored commands. The drum is wound by eye until the thumb is where it should be. target None: let go."""
        start, dt, trace = d.ctrl.copy(), m.opt.timestep * STEP, []
        for i in range(round(seconds / dt)):
            d.ctrl[:] = start + (ctrl - start) * min(1.0, (i + 1) * dt / ramp)
            q = float(np.degrees(d.qpos[adr]))
            if target is not None:
                full = at(LINE_IN, q) + cap / LINE  # winding further would only add pull above the cap
                line[0] = float(np.clip(line[0] + WIND * dt * np.clip((target - q) / 2, -1, 1), at(LINE_IN, q) - 0.5, full))
            forces(None if target is None else line[0])
            mujoco.mj_step(m, d, STEP)
            trace.append(float(np.degrees(d.qpos[adr])))
        return np.array(trace)

    line = [0.0]
    result = {}
    for name in STAGES:
        ctrl = np.array([SEQ[name]["input_mm_rel_rest"][n] for n in NAMES])
        target = SEQ[name]["reached_deg"]["thumb"]
        trace = go(ctrl, None if name == "return" else target[0], 2.0)
        got = np.degrees([d.joint(x).qpos[0] for x in ("thumb_side", "thumb_mcp", "thumb_ip")])
        off = max(abs(np.degrees(d.joint(f"{n}_{x}").qpos[0]) - w) for n, v in SEQ[name]["reached_deg"].items() if n != "thumb"
                  for x, w in zip(("side", "mcp", "pip", "dip"), v))
        result[name] = {"thumb_deg": got.round(2).tolist(), "thumb_wanted_deg": target, "worst_finger_off_deg": round(float(off), 2)}
        if name == "return":
            late = np.flatnonzero(trace > 1.0)
            result["home_after_s"] = None if len(late) and late[-1] == len(trace) - 1 else round(float((late[-1] + 1) * m.opt.timestep * STEP), 3) if len(late) else 0.0
    ok = all(abs(result[s]["thumb_deg"][0] - result[s]["thumb_wanted_deg"][0]) < 1.5 for s in STAGES)
    return {"case": label, "law": law, "friction": case, "way_up": down, **over, "full_swing_deg": result["clear"]["thumb_deg"][0],
            "fist_swing_deg": result["fist"]["thumb_deg"][0], "end_deg": result["return"]["thumb_deg"][0], "home_after_s": result["home_after_s"],
            "highest_desk_N": round(pull[0], 2), "all_poses_within_1p5_deg": ok, "stages": {s: result[s] for s in STAGES}}


def jobs():
    bench = "bench, palm down"
    for c in tune.CASES:
        yield "assumed spring", "assumed", c, bench, {}
        for way in UP:
            yield "chosen cord", "cord", c, way, {}
    for c in tune.CASES:
        yield "build guide, 2 N", "cord", c, bench, {"cord": 2.0}
    for x in (0.1, 10.0):
        yield f"damping x {x:g}", "cord", "likely", bench, {"damping": x}
    for g in (8.0, 22.0):
        yield f"glove adds {g:g} N mm", "cord", "likely", bench, {"glove": g}


def main():
    with ProcessPoolExecutor(4) as pool:
        out = list(pool.map(run, jobs()))
    (tune.HERE / "replay.json").write_text(json.dumps({"scope": "Simulation with guessed friction. No contact, no glove cloth, nothing measured.",
                                                       "desk_cap_N": CAP, "runs": out}, indent=1) + "\n")
    for r in out:
        print({k: v for k, v in r.items() if k != "stages"})
    return 0


if __name__ == "__main__":
    sys.exit(main())
