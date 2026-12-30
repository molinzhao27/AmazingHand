"""Choose the return springs for the coupled drive and write the law other checks read.

    python design.py                                   inputs.json -> law.json, targets.csv
    python design.py --inputs my.json --out my_law.json
    python design.py --distal ../distal/travel.json --sheaths ../wrist/lines.csv --assist     first copy new CAD numbers into the inputs
    python design.py trim --finger index --rest 25 34 14 --fist 86 95 60      new marks from measured angles

Run from anywhere with the project Python. About 15 s. Nothing here talks to a motor.
"""

import argparse
import csv
import json
import os
import re
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

for _k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "VECLIB_MAXIMUM_THREADS"):
    os.environ.setdefault(_k, "1")

import numpy as np

import coupled as c

POSES = ("straight", "rest", "bottle", "curl", "fist")


def own_weight(f, pose):
    """Largest torque with which the finger's weight closes each joint, over all six orientations."""
    return np.max([-f.weight(f.q[pose], u) for u in c.ORIENTATIONS], axis=0)


def surplus(f, F, pose):
    """Least torque that still closes each joint on its way from the open stop to 3 degrees short of the pose.

    The other joints stand at the pose. Zero or less means a second balance near the stop: the joint would stay open there.
    """
    out = []
    for j in range(3):
        q = np.tile(f.q[pose], (9, 1))
        q[:, j] = np.linspace(f.lo[j], f.q[pose][j] - 3, 9)
        out.append(min(F * f.lever(v)[j] - f.resist(v)[j] for v in q))
    return np.array(out)


def limits(f):
    d = f.inputs["design"]
    lo, hi = (a * d["assumed_MPa"] for a in d["area_mm2"])
    reserve = f.resist(f.q["straight"]) - own_weight(f, "straight")
    strain = f.returns(f.hi)[0] / f.free - 1
    ea = f.rate * f.free
    return reserve, strain, ea, dict(
        rate=bool((f.rate > 0).all()),
        opens_against_weight=bool((reserve >= d["opening_reserve_Nmm"]).all()),
        strain=bool((strain <= d["max_strain_at_stop"]).all()),
        mcp_pip_strip_fits=bool((ea[:2] >= lo - 1e-9).all() and (ea[:2] <= hi + 1e-9).all()))


def choose(f):
    """The stiffest rest pose that still opens by itself and fits the dorsal tunnel.

    Two carriage pulls, at rest and at fist, set all six spring numbers of a finger, because both poses
    must balance with the hinges upright (no weight torque) while the line is drawn in. If the fingertip
    joint would then stick at its open stop, its return is made a little steeper, at some cost to the fist.
    If no set fits the printed strip, the one that misses its section limits least is taken and marked.
    """
    d = f.inputs["design"]
    rest, fist = f.lever(f.q["rest"]), f.lever(f.q["fist"])
    near = None
    for extra in d["dip_extra_at_fist"]:  # take the smallest that works
        best = None
        for F0 in np.arange(1.6, 4.01, 0.1):
            for F1 in np.arange(1.7 * F0, 2.5 * F0, 0.1):
                f.fit(F0 * rest, F1 * fist * [1, 1, 1 + extra])
                if (f.rate <= 0).any():
                    continue
                area = (f.rate * f.free)[:2] / d["assumed_MPa"]
                miss = float(max(np.max(d["area_mm2"][0] / area), np.max(area / d["area_mm2"][1]), 1.0))
                if (miss > 1 and best) or not all(v for k, v in limits(f)[3].items() if k != "mcp_pip_strip_fits"):
                    continue
                if (surplus(f, F0, "rest") < d["closing_surplus_Nmm"]).any():
                    continue
                pick = round(float(F0), 1), round(float(F1), 1), extra
                if miss > 1:
                    near = min(near or (np.inf,), (miss, *pick))
                    continue
                s = f.stiffness(f.q["rest"], F0, held=True)
                if best is None or s > best[0]:
                    best = s, *pick
        if best:
            break
    if not (best or near):
        raise ValueError(f"{f.n}: no spring set meets the motion limits with these inputs")
    F0, F1, extra = (best or near)[1:]
    f.fit(F0 * rest, F1 * fist * [1, 1, 1 + extra])
    return F0, F1, extra


def leftover(f):
    """Largest carriage pull that may remain at full pay-out with the finger still straight, any way up."""
    q = f.q["straight"]
    return float(np.min((f.resist(q) - own_weight(f, "straight")) / f.lever(q, -f.mu)))


def joint_table(rate, free, ret, lo, hi, j, base):
    rows = []
    for a in np.unique(np.r_[lo, np.arange(np.ceil(max(lo, 0) / 5) * 5, hi, 5), hi]):
        q = base.copy()
        q[j] = a
        span, arm = (v[j] for v in ret(q))
        n = rate[j] * max(span - free[j], 0)
        rows.append([round(float(v), 4) for v in (a, span, arm, n, n * arm)])
    return rows


def record(name, inputs):
    f = c.Finger(name, inputs)
    F0, F1, extra = choose(f)
    e, lim, d = inputs["equalizer"], inputs["limits_drum_N"], inputs["design"]
    reserve, strain, ea, ok = limits(f)
    at = {p: dict(angles_deg=f.q[p], force_N=f.force(f.q[p]), torque_Nmm=f.resist(f.q[p])) for p in POSES}
    lever, held = f.lever(f.q["bottle"]), at["bottle"]["torque_Nmm"]
    pulls = {}
    for p, F in (("rest", F0), ("fist", F1)):
        pulls[p] = dict(carriage_N=F, main_desk_N=F * f.share[0], assist_desk_N=F * f.share[1], drum_N=F / f.per_drum,
                        drum_travel_from_rest_mm=e["multiplier"] * (f.travel(f.q[p], F) - f.travel(f.q["rest"], F0)))
    room = {}
    for k in ("trial", "work"):
        F = lim[k] * f.per_drum
        room[k] = dict(drum_N=lim[k], carriage_N=F, line_torque_Nmm=F * lever, left_after_returns_Nmm=F * lever - held)
    return name, dict(
        pulls=pulls, checks=ok, dip_extra_at_fist=extra,
        joints={j: dict(
            rate_N_per_mm=f.rate[i], free_length_mm=f.free[i], EA_N=ea[i],
            section_mm2_at_assumed_modulus=ea[i] / d["assumed_MPa"], strain_at_stop=strain[i],
            opening_torque_beyond_weight_Nmm=reserve[i], closing_surplus_to_rest_Nmm=surplus(f, F0, "rest")[i], stops_deg=[f.lo[i], f.hi[i]],
            at={p: dict(angle_deg=v["angles_deg"][i], force_N=v["force_N"][i], torque_Nmm=v["torque_Nmm"][i]) for p, v in at.items()},
            table=joint_table(f.rate, f.free, f.returns, f.lo[i], f.hi[i], i, f.q["rest"]))
            for i, j in enumerate(c.JOINTS)},
        bottle=dict(joints=c.JOINTS, line_torque_per_carriage_N_mm=lever, return_torque_Nmm=held, share_of_working_torque=held / (lim["work"] * f.per_drum * lever), pull=room),
        rest_stiffness_Nmm_per_deg=f.stiffness(f.q["rest"], F0, held=True), leftover_carriage_N_allowed=leftover(f),
        mujoco=c.mujoco_springs(f))


def thumb():
    """Unchanged. The matched set of elastic/balanced, restated in the same form."""
    f = c.loaded.Loaded("thumb")
    s = json.loads((c.ROOT / "elastic/balanced/screen.json").read_text())["digits"]["thumb"]["spans"]
    f.set_forces(*(np.array([r[k] for r in s]) for k in ("rest_N", "fist_N")))
    base = np.array(f.q["rest"], float)
    return dict(source="elastic/balanced/screen.json, unchanged", joints={j: dict(
        rate_N_per_mm=f.rate[i], free_length_mm=f.free[i],
        table=joint_table(f.rate, f.free, f.returns, f.lo[i], f.hi[i], i, base)) for i, j in enumerate(("mcp", "ip"))})


def load(name, law, inputs, mu=None):
    """A Finger carrying the springs of a written law."""
    j = law["fingers"][name]["joints"]
    return c.Finger(name, inputs, mu).set(*([j[k][v] for k in c.JOINTS] for v in ("rate_N_per_mm", "free_length_mm")))


def make(inputs):
    with ProcessPoolExecutor(4) as pool:
        rows = dict(pool.map(record, c.FINGERS, [inputs] * 4))
    return dict(
        status="Calculated from CAD with assumed friction. Nothing printed, hung or measured. No motor commands.",
        inputs=inputs,
        convention=dict(
            sign="Return torque opens the joint, against flexion. Weight and contact are separate.",
            law="force_N = rate * max(span(angle) - free_length, 0). torque_Nmm = force * arm(angle). Depends on that joint's angle only.",
            table=["angle_deg", "span_mm", "arm_mm", "force_N", "torque_Nmm"],
            angles="From the finger's own base, as in assembly/postures.json and grip/target.json. The side angle does not enter.",
            carriage="Desk pull shared by both lines: assist = share * carriage, main = the rest. carriage = drum * multiplier * efficiency.",
            mujoco="Stiffness and springlength for the <joint>_elastic tendons already in dynamics/trimmed.xml, in SI units."),
        fingers=rows, thumb=thumb())


def trim(finger, measured, law, inputs):
    """Correct the springs from angles read on the real finger, its hinges upright.

    measured = {"rest": (three angles, carriage pull), "fist": (...)}. The strips are taken as known from a
    coupon test, so whatever the angles disagree with is put down to the lines: each joint gets a factor on its
    line torque. The angles need not be the wanted ones, only near them and clear of every stop.
    """
    f = load(finger, law, inputs)
    r = law["fingers"][finger]
    torque, factor = {}, {}
    for p, (q, pull) in measured.items():
        q = np.asarray(q, float)
        if q.shape != (3,) or np.any(q <= f.lo + 1) or np.any(q >= f.hi - 1):
            raise ValueError(f"{p}: a joint is on its stop, so its return cannot be read. Change the pull a little and read again")
        factor[p] = f.resist(q) / (pull * f.lever(q))
        torque[p] = r["pulls"][p]["carriage_N"] * factor[p] * f.lever(f.q[p])
    torque["fist"][2] *= 1 + r["dip_extra_at_fist"]  # keep the steeper fingertip return
    old = f.free.copy(), (f.rate * f.free).copy()
    f.fit(torque["rest"], torque["fist"])
    if (f.rate <= 0).any() or (f.free <= 0).any():
        raise ValueError("The readings ask for a spring that softens. Recheck friction and the readings")
    return dict(line_torque_factor=factor, free_length_mm=f.free, mark_change_mm=f.free - old[0],
                EA_N=f.rate * f.free, EA_change_pct=100 * (f.rate * f.free / old[1] - 1), rate_N_per_mm=f.rate)


def take(path, distal=None, sheaths=None, assist=False):
    """Copy arm curves and turns from the CAD studies into an inputs file."""
    d = json.loads(path.read_text())
    if distal:
        for n, v in json.loads(distal.read_text())["digits"].items():
            d["fingers"][n]["dip_arm_ratio"] = [[r["dip_deg"], round(r["arm_mm"][1] / r["arm_mm"][0], 4)] for r in v["dip_sweep_at_bottle"]]
    if sheaths:
        with sheaths.open() as fh:
            bend = {r["tube"]: float(r["wrap_deg"]) for r in csv.DictReader(fh)}
        for n in c.FINGERS:
            d["fingers"][n].update(main_sheath_turn_deg=bend[f"{n}_flex"], assist_sheath_turn_deg=bend[f"{n}_assist"])
    if assist:
        from hardware.assist.geometry import Assist
        a = Assist(c.KIN)
        for n in c.FINGERS:
            arm, turn = [], []
            for q in map(float, range(10 if n == "index" else 0, 91, 5)):
                pose = {**c.KIN.rest, n: np.array([0.0, q, 30, 15])}
                arm.append([q, round(a.state(pose)[f"{n}_assist"]["mcp_arm_mm"], 4)])
                # Only bends before the proximal link cost torque: heel edge and eyelet. What it rubs on in the link pushes on the link.
                v = np.diff(a.routes(pose)[f"{n}_assist"][:5], axis=0)
                v /= np.linalg.norm(v, axis=1)[:, None]
                turn.append([q, round(float(np.degrees(np.arccos(np.clip((v[1:] * v[:-1]).sum(1), -1, 1))).sum()), 2)])
            d["fingers"][n].update(assist_arm_mm=arm, assist_turn_deg=turn)
    text = json.dumps(d, indent=2)
    path.write_text(re.sub(r"\[\s+([^\[\]{}]*?)\s+\]", lambda m: "[" + " ".join(m[1].split()) + "]", text) + "\n")
    c.read(path)


def table(law, path):
    with open(path, "w", newline="") as fh:
        w = csv.writer(fh, lineterminator="\n")
        w.writerow(["joint", "rate_N_per_mm", "free_length_mm", "EA_N", *(f"{p}_{u}" for p in POSES for u in ("deg", "N", "Nmm"))])
        for n, r in law["fingers"].items():
            for j, v in r["joints"].items():
                w.writerow([f"{n}_{j}", *(round(v[k], 4) for k in ("rate_N_per_mm", "free_length_mm", "EA_N")),
                            *(round(float(v["at"][p][k]), 3) for p in POSES for k in ("angle_deg", "force_N", "torque_Nmm"))])


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("what", nargs="?", default="law", choices=("law", "trim"))
    p.add_argument("--inputs", type=Path, default=c.HERE / "inputs.json")
    p.add_argument("--out", type=Path, default=c.HERE / "law.json")
    p.add_argument("--distal", type=Path, help="grip/distal/travel.json, changes the inputs file")
    p.add_argument("--sheaths", type=Path, help="grip/wrist/lines.csv, changes the inputs file")
    p.add_argument("--assist", action="store_true", help="read hardware/assist, changes the inputs file")
    p.add_argument("--finger", choices=c.FINGERS)
    for pose in ("rest", "fist"):
        p.add_argument("--" + pose, type=float, nargs=3, metavar=("MCP", "PIP", "DIP"))
        p.add_argument(f"--{pose}-drum-N", type=float, help="drum line pull during that reading, default: the design pull")
    a = p.parse_args()
    if a.what == "trim":
        if not (a.finger and a.rest and a.fist):
            p.error("trim needs --finger, --rest and --fist")
        law = json.loads(a.out.read_text())
        per, pulls = law["inputs"]["equalizer"], law["fingers"][a.finger]["pulls"]
        read = {q: (v, n * per["multiplier"] * per["efficiency"] if n else pulls[q]["carriage_N"])
                for q, v, n in (("rest", a.rest, a.rest_drum_N), ("fist", a.fist, a.fist_drum_N))}
        r = trim(a.finger, read, law, law["inputs"])
        for i, j in enumerate(c.JOINTS):
            print(f"{j}: relaxed length {r['free_length_mm'][i]:.2f} mm ({r['mark_change_mm'][i]:+.2f}), strip stiffness {r['EA_change_pct'][i]:+.0f} %")
        return
    if a.distal or a.sheaths or a.assist:
        take(a.inputs, a.distal, a.sheaths, a.assist)
    law = make(c.read(a.inputs))
    c.loaded.write(a.out, law)
    table(law, a.out.with_name(a.out.stem.replace("law", "targets") + ".csv"))
    for n, r in law["fingers"].items():
        b = r["bottle"]
        print(n, {k: v["carriage_N"] for k, v in r["pulls"].items()}, "return at bottle", np.round(b["return_torque_Nmm"], 1),
              "share", np.round(b["share_of_working_torque"], 2), "stiffness", round(r["rest_stiffness_Nmm_per_deg"], 3), "DIP extra", r["dip_extra_at_fist"], "leftover N", round(r["leftover_carriage_N_allowed"], 2))
        for j, v in r["joints"].items():
            print("  ", j, *(f"{k} {v[k]:.3f}" for k in ("rate_N_per_mm", "free_length_mm", "EA_N", "section_mm2_at_assumed_modulus", "strain_at_stop", "opening_torque_beyond_weight_Nmm", "closing_surplus_to_rest_Nmm")))


if __name__ == "__main__":
    main()
