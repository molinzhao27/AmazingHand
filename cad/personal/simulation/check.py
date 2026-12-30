"""Rest, release and tendon diagnostics. Writes report.json, exits 1 on failure.

Verifies the simulation against ../rig.py. It says nothing about real hardware.
"""

import argparse
import json

import mujoco
import numpy as np

from model import HERE, MM, NAMES, ORIENTATIONS, build, palm_mesh
from model import parameters, rig_pose, trimmed_springref
from rig import Hand

DEG = 180 / np.pi
SETTLED = 1.0  # deg, worst joint


def world(m, d):
    """Bone origins, rotations and tips, in rig order and mm."""
    ids = [m.body(f"{n}_{i}").id for n in NAMES for i in (1, 2, 3)]
    tips = np.array([d.site(f"{n}_tip").xpos for n in NAMES]) / MM
    return d.xpos[ids] / MM, d.xmat[ids].reshape(-1, 3, 3), tips


def compare(m, d, hand, pose):
    """Worst origin (mm), tip (mm) and rotation (deg) error against rig.py."""
    pos, rot, tips = world(m, d)
    f = hand.frames(pose).reshape(-1, 4, 4)
    marks = hand.landmarks(pose)
    skew = np.einsum("nji,njk->nik", f[:, :3, :3], rot)
    # Chordal form: arccos of the trace loses all precision near zero.
    chord = np.linalg.norm(skew - np.eye(3), axis=(1, 2)) / np.sqrt(8)
    return dict(
        origin_mm=float(np.linalg.norm(pos - f[:, :3, 3], axis=1).max()),
        tip_mm=float(np.linalg.norm(tips - [marks[n][3] for n in NAMES], axis=1).max()),
        rotation_deg=float((2 * np.arcsin(np.clip(chord, 0, 1))).max() * DEG),
    )


def run(m, d, seconds, ctrl=None, force=None, trace=None):
    """ctrl: end spool position, ramped over the first second."""
    start = d.ctrl.copy()
    tips = [(m.site(f"{n}_tip").id, m.body(f"{n}_3").id) for n in NAMES]
    for i in range(round(seconds / m.opt.timestep)):
        if ctrl is not None:
            f = min(1, (i + 1) * m.opt.timestep)
            d.ctrl[:] = start + f * (ctrl - start)
        d.qfrc_applied[:] = 0
        if force is not None:
            for site, body in tips:
                mujoco.mj_applyFT(
                    m, d, force, np.zeros(3), d.site_xpos[site], body, d.qfrc_applied
                )
        mujoco.mj_step(m, d)
        if trace is not None:
            trace.append((d.qpos.copy(), d.actuator_force.copy()))
    d.qfrc_applied[:] = 0
    mujoco.mj_forward(m, d)


def release(m, d, hand, rest, seconds=3.0):
    """Drop every load and command, then watch springs alone recover the pose."""
    before = d.qpos.copy()
    _, _, tips = world(m, d)
    goal = np.array([hand.landmarks("rest")[n][3] for n in NAMES])
    d.ctrl[:] = 0
    d.xfrc_applied[:] = 0
    trace = []
    run(m, d, seconds, trace=trace)
    err = np.abs(np.array([q for q, _ in trace]) - rest).max(1) * DEG
    late = np.flatnonzero(err > SETTLED)
    final = compare(m, d, hand, "rest")
    return dict(
        start_joint_deg=float(np.abs(before - rest).max() * DEG),
        start_tip_mm=[round(float(v), 1) for v in np.linalg.norm(tips - goal, axis=1)],
        settle_1deg_s=float((late[-1] + 1 if len(late) else 0) * m.opt.timestep),
        end_joint_deg=float(np.abs(d.qpos - rest).max() * DEG),
        end_tip_mm=final["tip_mm"],
        tendon_force_max_n=float(max(np.abs(f).max() for _, f in trace)),
    )


def reset(m, d, q=None):
    mujoco.mj_resetDataKeyframe(m, d, 0)
    if q is not None:
        d.qpos[:] = q
    mujoco.mj_forward(m, d)


def attachment(hand):
    """Every digit root sits inside the palm; report depth below its surface."""
    palm = palm_mesh(hand)
    depth = palm.nearest.signed_distance(np.array([hand.roots[n] for n in NAMES]))
    return {n: round(float(v), 2) for n, v in zip(NAMES, depth)}


def gap(m, d):
    """Smallest clearance between link proxies of different digits, mm."""
    best = (np.inf, "")
    for i, a in enumerate(NAMES):
        for b in NAMES[i + 1 :]:
            for j in (1, 2, 3):
                for k in (1, 2, 3):
                    g = [m.geom(f"{a}_{j}").id, m.geom(f"{b}_{k}").id]
                    v = mujoco.mj_geomDistance(m, d, *g, 0.05, None) / MM
                    best = min(best, (v, f"{a}_{j}/{b}_{k}"))
    return {"mm": round(float(best[0]), 2), "pair": best[1]}


def independent_sweep(m, d, p, count=21):
    """Grid over independent pulls for all ten digit pairs, fixed rest bases.

    Each point interpolates joint angles on the spec arc. A separate
    integration test exercises the actual spool commands under gravity.
    """
    ids = [[m.geom(f"{n}_{j}").id for j in (1, 2, 3)] for n in NAMES]
    grid = np.linspace(0.0, 1.0, count)
    ranges = np.repeat(np.arange(5), [3, 3, 3, 3, 2])
    out = {}
    for i, a in enumerate(NAMES):
        for j, b in enumerate(NAMES[i + 1 :], i + 1):
            best = (1.0, 0.0, 0.0)
            for x in grid:
                for y in grid:
                    u = x * (ranges == i) + y * (ranges == j)
                    d.qpos[:] = p["rest"] + u * (p["flexed"] - p["rest"])
                    mujoco.mj_fwdPosition(m, d)
                    best = min(
                        best,
                        (
                            min(
                                mujoco.mj_geomDistance(m, d, s, t, 0.3, None)
                                for s in ids[i]
                                for t in ids[j]
                            ),
                            x,
                            y,
                        ),
                    )
            out[a + "/" + b] = {
                "mm": round(float(best[0] / MM), 3),
                "fractions": [round(float(z), 2) for z in best[1:]],
            }
    return out


def diagnose(variant):
    hand = Hand(variant)
    p = parameters(hand)
    rest = p["rest"]
    m, d, text = build(hand)
    rng = np.random.default_rng(7)
    r = {"mujoco": mujoco.__version__, "joints": m.nq, "variant": variant}
    checks = {}

    # 1. Forward kinematics across the full range, not only at rest.
    r["fk_rest"] = compare(m, d, hand, "rest")
    worst = dict.fromkeys(r["fk_rest"], 0.0)
    for _ in range(200):
        q = rng.uniform(*p["limits"].T)
        reset(m, d, q)
        e = compare(m, d, hand, rig_pose(hand, q * DEG))
        worst = {k: max(worst[k], e[k]) for k in e}
    r["fk_200_random"] = worst
    checks["fk"] = max(*r["fk_rest"].values(), *worst.values()) < 1e-3

    r["root_depth_in_palm_mm"] = attachment(hand)
    checks["roots_attached"] = min(r["root_depth_in_palm_mm"].values()) > 0

    # 2. Hold: start at rest without command, gravity on.
    reset(m, d)
    r["hold"] = release(m, d, hand, rest, 5.0)
    checks["hold"] = r["hold"]["end_joint_deg"] < 0.01
    r["spring_preload_deg"] = dict(
        zip(p["names"], np.round((trimmed_springref(hand) - rest) * DEG, 2).tolist())
    )

    # 3. Release from loads held to steady state.
    full = m.actuator_ctrlrange[:, 1]
    loads = {
        "tendon_flexed": dict(ctrl=full),
        "tips_1N_dorsal": dict(force=np.array([0, 0, 1.0])),
        "tips_1N_palmar": dict(force=np.array([0, 0, -1.0])),
    }
    r["release"] = {}
    for name, load in loads.items():
        reset(m, d)
        run(m, d, 3.0, **load)
        speed = float(np.abs(d.qvel).max() * DEG)
        r["release"][name] = {
            "load_residual_deg_s": speed,
            **release(m, d, hand, rest),
        }
    bad = dict(end_joint_deg=0.0, settle_1deg_s=0.0, tendon_force_max_n=0.0)
    for _ in range(20):
        reset(m, d, rng.uniform(*p["limits"].T))
        e = release(m, d, hand, rest)
        bad = {k: max(bad[k], e[k]) for k in bad}
    r["release"]["worst_of_20_random_starts"] = bad
    checks["release"] = all(
        e["end_joint_deg"] < 0.05 and e["tendon_force_max_n"] == 0
        for e in r["release"].values()
    )

    # 4. Tendons: monotone closing, bounded by travel, tension cap and range.
    r["tendons"] = {}
    ok = True
    for i, n in enumerate(NAMES):
        s = np.array([a.startswith(n + "_") for a in p["names"]])
        reset(m, d)
        rows, taut, near = [], None, []
        for u in np.linspace(0, full[i], 13):
            c = np.zeros(m.nu)
            c[i] = u
            run(m, d, 1.6, ctrl=c)
            rows.append(d.qpos.copy())
            near.append(gap(m, d))
            if taut is None and d.actuator_force[i] < -0.01:
                taut = round(float(u), 1)
        rows = np.array(rows)
        force = float(-d.actuator_force[i])
        cross = float(np.abs(rows[:, ~s] - rest[~s]).max() * DEG)
        monotone = bool((np.diff(rows[:, s], axis=0) > -1e-4).all())
        inside = bool(
            (rows >= p["limits"][:, 0]).all() and (rows <= p["limits"][:, 1]).all()
        )
        miss = float(np.abs(rows[-1, s] - p["flexed"][s]).max() * DEG)
        r["tendons"][n] = {
            "rest_deg": np.round(rest[s] * DEG, 1).tolist(),
            "full_deg": np.round(rows[-1, s] * DEG, 1).tolist(),
            "target_miss_deg": round(miss, 2),
            "travel_mm": round(float(full[i]), 1),
            "taut_by_mm": taut,
            "monotone": monotone,
            "inside_limits": inside,
            "cross_talk_deg": round(cross, 4),
            "min_digit_gap": min(near, key=lambda g: g["mm"]),
            "below_cap": force < 0.99 * -m.actuator_forcerange[i, 0],
        }
        ok &= monotone and inside and cross < 0.01 and miss < 5
    checks["tendons"] = bool(ok)
    # Out-of-range command must stop at the same pose, not run away.
    reset(m, d)
    run(m, d, 3, ctrl=full)
    q = d.qpos.copy()
    r["gap_flexed"] = gap(m, d)
    reset(m, d)
    r["gap_rest"] = gap(m, d)
    run(m, d, 3, ctrl=full * 10)
    r["overcommand_deg"] = float(np.abs(d.qpos - q).max() * DEG)
    checks["bounded"] = r["overcommand_deg"] < 0.01

    # 5. What breaks exact return: orientation, and dry friction.
    r["orientation_sag"] = {}
    for trim in ("palm_down", None):
        out = {}
        for g in ORIENTATIONS:
            mm, dd, _ = build(hand, trim=trim, gravity=g)
            e = release(mm, dd, hand, rest)
            out[g] = {k: round(e[k], 2) for k in ("end_joint_deg", "end_tip_mm")}
        r["orientation_sag"]["preloaded" if trim else "no_preload"] = out
    r["friction"] = {}
    stuck = True
    for f in (0, 0.002, 0.005, 0.01, 0.02):
        mm, dd, _ = build(hand, friction=f)
        out = {"bound_deg": round(float((f / p["stiffness"]).max() * DEG), 2)}
        for name in ("tendon_flexed", "tips_1N_dorsal"):
            reset(mm, dd)
            run(mm, dd, 3, **loads[name])
            e = release(mm, dd, hand, rest)
            out[name] = {k: round(e[k], 2) for k in ("end_joint_deg", "end_tip_mm")}
        r["friction"][f"{f * 1000:g}_mNm"] = out
        # Guards against solver creep faking a perfect return.
        e = out["tendon_flexed"]["end_joint_deg"]
        stuck &= 0.9 * out["bound_deg"] - 0.01 <= e <= out["bound_deg"] + 0.01
    checks["friction_is_dry"] = bool(stuck)

    r["independent_sweep"] = independent_sweep(m, d, p)
    checks["digit_clearance"] = (
        min(
            r["gap_rest"]["mm"],
            r["gap_flexed"]["mm"],
            *(v["min_digit_gap"]["mm"] for v in r["tendons"].values()),
            *(v["mm"] for v in r["independent_sweep"].values()),
        )
        > 0
    )
    r["checks"] = checks
    r["pass"] = all(checks.values())
    return r


if __name__ == "__main__":
    a = argparse.ArgumentParser()
    a.add_argument("--variant", default="slim", choices=["slim", "photo"])
    a.add_argument("--no-write", action="store_true")
    args = a.parse_args()
    r = diagnose(args.variant)
    out = json.dumps(r, indent=1, default=lambda v: v.item())
    print(out)
    if not args.no_write:
        (HERE / "report.json").write_text(out + "\n")
    raise SystemExit(not r["pass"])
