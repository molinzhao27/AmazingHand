"""Export hand10.xml, read it back and test it. Writes report.json, about 10 s.

"checks" say whether the model does what it claims; any failure exits 1.
"findings" say what the mechanism can and cannot do with the present numbers.
Neither is a hardware measurement.
"""

import argparse
import copy
import json
import re
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from types import SimpleNamespace

import mujoco
import numpy as np

import interfaces as side
import model as M
from model import ACTUATORS, HERE, MM, NAMES, digit, hinges

SHEATH = dict(mu=0.1, bend_deg=180.0)  # sensitivity example only. See layout/budget.py for the actual bench.
PLAY_MM = 0.5  # example lost motion
FRICTION = (0.0005, 0.001, 0.002)  # N·m per hinge


# ------------------------------------------------------------------- helpers
def opened(o):
    """The generated design, simulated from the exported file."""
    b = M.build(o.interfaces, **o.assume)
    b.m = mujoco.MjModel.from_xml_path(str(o.out / "hand10.xml"))
    b.d = mujoco.MjData(b.m)
    rest(b)
    return b


def rest(b):
    mujoco.mj_resetDataKeyframe(b.m, b.d, 0)
    mujoco.mj_forward(b.m, b.d)


def q(b, n):
    """(side, finger angles) in degrees."""
    get = lambda j: float(np.degrees(b.d.joint(j).qpos[0]))  # noqa: E731
    return get(f"{n}_side"), np.array([get(j) for j in hinges(n)])


def off(b, digits=NAMES):
    """Worst joint distance from rest, deg."""
    return max(max(abs(q(b, n)[0]), np.abs(q(b, n)[1] - b.geo[n].rest).max()) for n in digits)


def go(b, ctrl, ramp=0.2, limit=4.0, trace=None, sample=None):
    """Move the spools, then wait until every hinge has stopped."""
    start, ctrl = b.d.ctrl.copy(), np.asarray(ctrl, float)
    dt = b.m.opt.timestep
    chunk = max(1, round(.005 / dt))  # hold the input for 5 ms across solver step sizes
    steps = max(1, round(ramp / dt / chunk))
    still = 0
    for i in range(round(limit / dt / chunk)):
        b.d.ctrl[:] = start + (ctrl - start) * min(1, (i + 1) / steps)
        mujoco.mj_step(b.m, b.d, chunk)
        if sample is not None:
            sample()
        if trace is not None:
            trace.append(off(b))
        still = still + 1 if i >= steps and np.abs(b.d.qvel).max() < 1e-4 else 0
        if still > 20:
            break
    return b


def one(name, mm):
    c = np.zeros(10)
    c[ACTUATORS.index(name)] = mm
    return c


def rodrigues(axis, deg):
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    a = np.radians(deg)
    return np.eye(3) + np.sin(a) * k + (1 - np.cos(a)) * k @ k


def analytic(g, qs, qf):
    """Link rotations, hinge points and tip in mm, straight from the drawing."""
    turn = rodrigues(g.hinge["axis"], qs)
    r = turn @ g.frame[:3, :3]
    p = g.hinge["pivot"] + turn @ (g.frame[:3, 3] - g.hinge["pivot"])
    out = [(r, p)]
    for j, a in enumerate(qf):
        r = r @ rodrigues([-1, 0, 0], a)
        out.append((r, p))
        end = g.dims.piv[j + 1] if j + 1 < g.dims.n else g.dims.tip
        p = p + r @ [0, end - g.dims.piv[j], 0]
    return out, p


def tip(b, n):
    return b.d.site(f"{n}_tip").xpos / MM


# ------------------------------------------------------------------ sections
def kinematics(o):
    b, rng = opened(o), np.random.default_rng(1)
    worst = np.zeros(3)
    for _ in range(300):
        b.d.qpos[:] = rng.uniform(*b.m.jnt_range.T)
        mujoco.mj_forward(b.m, b.d)
        for n, g in b.geo.items():
            links, end = analytic(g, *q(b, n))
            for k, (r, p) in zip(("base", *digit.names(g.dims.n)), links):
                body = b.d.body(f"{n}_{k}")
                worst[0] = max(worst[0], np.linalg.norm(body.xpos / MM - p))
                worst[1] = max(worst[1], np.degrees(np.linalg.norm(body.xmat.reshape(3, 3) - r)))
            worst[2] = max(worst[2], np.linalg.norm(tip(b, n) - end))
    rest(b)
    hand = M.dimensions.__globals__["Hand"]()
    frames, gap = hand.frames("rest"), 0.0
    for i, (n, g) in enumerate(b.geo.items()):
        for j, k in enumerate(digit.names(g.dims.n)):
            f = frames[i, j + (n == "thumb")]
            body = b.d.body(f"{n}_{k}")
            gap = max(gap, np.linalg.norm(body.xpos / MM - f[:3, 3]),
                      np.degrees(np.linalg.norm(body.xmat.reshape(3, 3) - f[:3, :3])))
    moves = {}
    for n in NAMES:
        rest(b)
        a, hi = tip(b, n).copy(), b.geo[n].hinge["limits"][1]
        b.d.joint(f"{n}_side").qpos[0] = np.radians(hi)
        mujoco.mj_forward(b.m, b.d)
        moves[n] = (tip(b, n) - a).round(1).tolist()
    outward = all(s * moves[n][0] > 0 for n, s in (("index", -1), ("ring", 1), ("little", 1)))
    r = dict(random_poses=300, joint_mm=worst[0], rotation_deg=worst[1], tip_mm=worst[2],
             rest_vs_rig_mm_or_deg=gap, tip_shift_mm_at_outer_limit=moves)
    return r, dict(joints_match_analytic=worst.max() < 1e-5, rest_matches_rig=gap < 1e-3,
                   positive_is_outwards=outward)


def lines(o):
    """Lengths and torques of every line against digit.py and the pull tables."""
    b, rng, w = opened(o), np.random.default_rng(2), dict.fromkeys(
        ("flex_length_mm", "side_table_mm", "flex_table_mm", "flex_arm_mm", "side_arm_mm",
         "coupling_arm_mm", "cord_arm_mm"), 0.0)
    def note(key, a, c):
        w[key] = max(w[key], float(np.abs(np.asarray(a) - c).max()))
    length = lambda t: b.d.tendon(t).length[0] / MM  # noqa: E731
    base = {t: length(t) for t in ACTUATORS}
    pull_only, slack = True, 0.0
    for i in range(200):
        for n in NAMES:
            b.d.joint(f"{n}_side").qpos[0] = np.radians(rng.uniform(*b.geo[n].hinge["limits"]))
            for j, f in zip(hinges(n), b.geo[n].dims.flex_max):
                b.d.joint(j).qpos[0] = np.radians(rng.uniform(0, f))
        b.d.qvel[:] = 0
        b.d.ctrl[:] = b.m.actuator_ctrlrange[:, 0]
        mujoco.mj_forward(b.m, b.d)
        slack = max(slack, np.abs(b.d.actuator_force).max())
        b.d.ctrl[:] = rng.uniform(*b.m.actuator_ctrlrange.T)
        mujoco.mj_forward(b.m, b.d)
        f = b.d.actuator_force
        pull_only &= bool((f <= 0).all() and (f >= -b.a.line_cap_n - 1e-9).all())
        for k, (n, g) in enumerate(b.geo.items()):
            qs, qf = q(b, n)
            flex, sidepull = M.path_mm(g, qf, qs)
            note("flex_length_mm", base[f"{n}_flex"] - length(f"{n}_flex"), flex)
            note("side_table_mm", base[f"{n}_side"] - length(f"{n}_side"), sidepull)
            tf, ts = -f[k], -f[k + 5]
            torque = np.array([b.d.joint(j).qfrc_actuator[0] for j in hinges(n)]) / MM
            arm = np.array([digit.flexor_at(g.dims, j, a)[1] for j, a in enumerate(qf)])
            if tf > 0.5:
                note("flex_arm_mm", torque / tf, arm)
            # Side hinge torque is both lines through their table slopes.
            expect = ts * side.arms(g.side_spans, qs) + tf * float(side.arms(g.flex_spans, qs))
            got = b.d.joint(f"{n}_side").qfrc_actuator[0] / MM
            if ts > 0.5:
                note("side_arm_mm", (got - expect) / ts, 0)
            for j, a in enumerate(qf):
                e, ae = digit.elastic_at(g.dims, j, a)
                e0 = digit.elastic_at(g.dims, j, g.rest[j])[0]
                cal = b.cal[n]
                pull = max(cal["elastic_n"][j] + (e - e0) * cal["elastic_n_mm"][j], 0)
                if pull > 0.2:
                    got = b.d.joint(hinges(n)[j]).qfrc_passive[0] / MM
                    note("cord_arm_mm", -got / pull, ae)
    fits = {}
    for n, g in b.geo.items():
        t = g.hinge["table"]
        slope = np.diff(t[:, 1:], axis=0) / np.radians(np.diff(t[:, 0]))[:, None]
        rows = []
        for k, spans in enumerate((g.side_spans, g.flex_spans)):
            w[("side_table_mm", "flex_table_mm")[k]] = max(
                w[("side_table_mm", "flex_table_mm")[k]], np.abs(side.pulls(spans, t[:, 0]) - t[:, k + 1]).max())
            model = np.diff(side.pulls(spans, t[:, 0])) / np.radians(np.diff(t[:, 0]))
            if k:
                w["coupling_arm_mm"] = max(w["coupling_arm_mm"], np.abs(model - slope[:, k]).max())
            else:
                w["side_arm_mm"] = max(w["side_arm_mm"], np.abs(model - slope[:, k]).max())
            rows.append([round(float(side.arms(spans, x)), 2) if spans else 0.0
                         for x in (g.hinge["limits"][0], 0, g.hinge["limits"][1])])
        fits[n] = dict(side_arm_mm=rows[0], flexor_arm_on_side_mm=rows[1])
    r = dict(worst_error=w, arms_at_inner_rest_outer=fits, force_when_slack_n=slack)
    return r, dict(
        lines_match_geometry=max(w.values()) < 0.06, pull_only=pull_only and slack == 0)


def calibration(o):
    b = opened(o)
    residual = float(np.abs(b.d.qfrc_passive + b.d.qfrc_actuator - b.d.qfrc_bias).max() / MM)
    go(b, np.zeros(10), limit=5)
    drift = off(b)
    # Knock every joint 5 deg off, both ways: rest must be an attractor.
    back = 0.0
    for s in (-5, 5):
        rest(b)
        b.d.qpos[:] = np.clip(b.d.qpos + np.radians(s), *b.m.jnt_range.T)
        go(b, np.zeros(10))
        back = max(back, off(b))
    table = {}
    for n, g in b.geo.items():
        c = b.cal[n]
        need = [digit.tendon_report(g.dims_in[0], g.dims_in[1], g.rest.tolist(), b.a.hold_n)[j]["k_min_n_per_mm"]
                for j in range(g.dims.n)] if b.a.hold_n else [0] * g.dims.n
        table[n] = dict(
            cord_n=c["elastic_n"].round(2).tolist(), cord_n_per_mm=c["elastic_n_mm"].round(2).tolist(),
            least_stable_n_per_mm=need, cord_stretch_pct=(100 * c["elastic_n"] / b.a.elastic_ea_n).round(0).tolist(),
            side_line_n=round(c["side_line_n"], 2), rest_on_inner_stop=c["on_stop"],
            moving_mass_g=round(float(b.m.body(f"{n}_side").subtreemass[0]) * 1e3, 1))
    sag, margin = {}, {n: np.inf for n in NAMES}
    for name in M.GRAVITY:
        v = M.build(o.interfaces, gravity=name, **o.assume)
        go(v, np.zeros(10))
        sag[name] = dict(
            finger_deg=round(max(np.abs(q(v, n)[1] - v.geo[n].rest).max() for n in NAMES), 1),
            side_deg=round(max(abs(q(v, n)[0]) for n in NAMES), 2),
            tip_mm=round(max(np.linalg.norm(tip(v, n) - analytic(v.geo[n], 0, v.geo[n].rest)[1])
                             for n in NAMES), 1),
            least_line_n=round(float(-v.d.actuator_force.max()), 2))
        for n, g in v.geo.items():  # inward torque left at the inner stop, lines slack
            v.d.qpos[:] = v.m.key_qpos[0]
            v.d.qvel[:] = 0
            v.d.joint(f"{n}_side").qpos[0] = np.radians(g.hinge["limits"][0])
            mujoco.mj_forward(v.m, v.d)
            j = v.d.joint(f"{n}_side")
            margin[n] = min(margin[n], float(j.qfrc_bias[0] - j.qfrc_passive[0]) / MM)
    r = dict(rest_residual_nmm=residual, drift_5s_deg=drift, return_after_5deg_knock_deg=back,
             digits=table, held_rest_by_orientation=sag,
             side_spring_spare_nmm_worst_orientation={n: round(v, 1) for n, v in margin.items()})
    return r, dict(rest_holds=drift < 0.01, rest_is_stable=back < 0.05), dict(
        sag_under_5deg_any_way_up=max(s["finger_deg"] for s in sag.values()) < 5,
        side_springs_return_any_way_up=min(margin.values()) > 0)


def sweep(b, points=45):
    """All five flexors together from rest to full command and back, tracked."""
    top, rows = b.m.actuator_ctrlrange[:5, 1], []
    rest(b)
    grid = np.linspace(0, 1, points)
    for f in np.r_[grid, grid[::-1]]:
        go(b, np.r_[f * top, np.zeros(5)], ramp=0.05)
        rows.append([(f * top[i], q(b, n)[1], -b.d.actuator_force[i]) for i, n in enumerate(NAMES)])
    return rows[:points], rows[points:][::-1]


def best_curl(b, up):
    """One command per flexor that comes closest to the curl pose, rms over its joints."""
    out = {}
    for i, n in enumerate(NAMES):
        u = np.array([r[i][0] for r in up])
        angles = np.array([r[i][1] for r in up])
        fine = np.linspace(0, u[-1], 2000)
        path = np.array([np.interp(fine, u, a) for a in angles.T]).T
        out[n] = float(fine[np.argmin(np.square(path - b.geo[n].curl).sum(1))])
    return out


def side_full(b):
    """Smallest side commands that reach the outer limits, all five digits at once."""
    top = b.m.actuator_ctrlrange[5:, 1]
    hi = np.array([b.geo[n].hinge["limits"][1] for n in NAMES])
    u = np.array([side.pulls(b.geo[n].side_spans, h) for n, h in zip(NAMES, hi)])
    arm = np.array([side.arms(b.geo[n].side_spans, h) for n, h in zip(NAMES, hi)])
    rest(b)
    for _ in range(6):  # add the missing angle as line until it is there or the cap is
        go(b, np.r_[np.zeros(5), u])
        u = np.minimum(u + arm * np.radians(hi - [q(b, n)[0] for n in NAMES]).clip(0), top)
    return dict(zip(NAMES, u.tolist()))


def commands(o):
    """Ten isolated commands, their cross-talk, both lines together, full closing."""
    b = opened(o)
    up, down = sweep(b)
    curl, splay = best_curl(b, up), side_full(b)
    snap = max(np.abs(a[i][1] - c[i][1]).max() for a, c in zip(up, down) for i in range(5))
    rising = min(np.diff([r[i][1].sum() for r in up]).min() for i in range(5)) > -0.01
    rows, far, reach = {}, 0.0, {}
    rest(b)
    go(b, np.zeros(10))
    still = {k: np.r_[q(b, k)] for k in NAMES}  # a digit resting on its stop sinks in 0.001 deg
    for name in ACTUATORS:
        n, what = name.split("_")
        g, i = b.geo[n], ACTUATORS.index(name)
        u = curl[n] if what == "flex" else splay[n]
        rest(b)
        go(b, one(name, u))
        qs, qf = q(b, n)
        far = max(far, *(np.abs(np.r_[q(b, k)] - still[k]).max() for k in NAMES if k != n))
        row = dict(command_mm=round(u, 2), tension_n=round(float(-b.d.actuator_force[i]), 2))
        if what == "flex":
            row |= dict(target_deg=g.curl.tolist(), reached_deg=qf.round(1).tolist(),
                        miss_deg=(qf - g.curl).round(1).tolist(),
                        tip_miss_mm=round(float(np.linalg.norm(tip(b, n) - analytic(g, 0, g.curl)[1])), 1),
                        own_side_moves_deg=round(qs, 2))
        else:
            hi = g.hinge["limits"][1]
            row |= dict(target_deg=hi, reached_deg=round(qs, 2), miss_deg=round(qs - hi, 2),
                        own_finger_moves_deg=(qf - g.rest).round(1).tolist())
            c = one(name, u)
            c[NAMES.index(n)] = float(side.pulls(g.flex_spans, hi))
            go(b, c)
            row["after_flexor_correction_deg"] = (q(b, n)[1] - g.rest).round(2).tolist()
        rows[name] = row
    # Side and flexor of every digit at once, with the table's flexor correction.
    c = np.zeros(10)
    for i, n in enumerate(NAMES):
        c[i] = curl[n] + float(side.pulls(b.geo[n].flex_spans, b.geo[n].hinge["limits"][1]))
        c[i + 5] = splay[n]
    rest(b)
    go(b, c)
    both = {}
    for n in NAMES:
        qs, qf = q(b, n)
        both[n] = dict(side_short_of_outer_deg=round(b.geo[n].hinge["limits"][1] - qs, 2),
                       finger_change_vs_isolated_deg=(qf - rows[f"{n}_flex"]["reached_deg"]).round(1).tolist())
    full = {}
    for i, n in enumerate(NAMES):
        g = b.geo[n]
        stops = np.array(g.dims.flex_max)
        inside = [r[i] for r in up if (r[i][1] < stops).all()]
        full[n] = dict(
            joint_range_deg=stops.tolist(), reached_at_cap_deg=up[-1][i][1].round(1).tolist(),
            tension_before_first_stop_n=round(inside[-1][2], 2),
            pull_rest_to_range_mm=round(M.path_mm(g, stops, 0)[0], 1))
        reach[n] = bool((up[-1][i][1] > stops - 1).all())
    r = dict(isolated=rows, other_digits_worst_deg=far, side_and_curl_together=both, full_closing=full,
             up_down_difference_deg=snap)
    return r, dict(digits_are_independent=far < 1e-3, no_snap_through=snap < 0.1, closes_steadily=bool(rising)), dict(
        one_line_reaches_curl_within_5deg=max(np.abs(rows[f"{n}_flex"]["miss_deg"]).max() for n in NAMES) < 5,
        one_line_reaches_full_range=all(reach.values()),
        side_lines_reach_outer_limit=min(rows[f"{n}_side"]["miss_deg"] for n in NAMES) > -0.25)


def full_command(b):
    curl, splay = best_curl(b, sweep(b, 25)[0]), side_full(b)
    return np.r_[[curl[n] for n in NAMES], [splay[n] for n in NAMES]]


def release(o):
    """Back to the rest command, all lines cut, and both again with dry friction."""
    b = opened(o)
    c = full_command(b)
    cases = {f"{a} released": one(a, c[i]) for i, a in enumerate(ACTUATORS)} | {"all ten released": c}
    out, end = {}, 0.0
    for name, ctrl in cases.items():
        rest(b)
        go(b, ctrl)
        start, trace = off(b), []
        go(b, np.zeros(10), ramp=0.005, trace=trace)
        late = np.flatnonzero(np.array(trace) > 1.0)
        end = max(end, trace[-1])
        out[name] = [round(start, 1), round((late[-1] + 1 if len(late) else 0) * 0.005, 3)]
    # Lines let go completely: only cords, springs and weight remain.
    rest(b)
    go(b, b.m.actuator_ctrlrange[:, 0], ramp=0.01)
    cut = {n: dict(finger_deg=q(b, n)[1].round(1).tolist(), side_deg=round(q(b, n)[0], 1)) for n in NAMES}
    away = off(b)
    go(b, np.zeros(10))
    recovered = off(b)
    friction, dry, creep = {}, True, 0.0
    for f in FRICTION:
        v = M.build(o.interfaces, friction=f, **o.assume)
        ends = []
        for ctrl in (c, v.m.actuator_ctrlrange[:, 0]):
            rest(v)
            go(v, ctrl)
            go(v, np.zeros(10))
            ends.append({n: np.r_[q(v, n)[0], q(v, n)[1] - v.geo[n].rest] for n in NAMES})
        finger = max(np.abs(e[n][1:]).max() for e in ends for n in NAMES)
        sideways = max(abs(e[n][0]) for e in ends for n in NAMES)
        # A stuck hinge carries anything up to the friction torque, never more, without creep.
        held = v.d.qfrc_passive + v.d.qfrc_actuator - v.d.qfrc_bias
        free = (v.d.qpos > v.m.jnt_range[:, 0] + 0.01) & (v.d.qpos < v.m.jnt_range[:, 1] - 0.01)
        before = v.d.qpos.copy()
        mujoco.mj_step(v.m, v.d, 4000)
        creep = max(creep, float(np.degrees(np.abs(v.d.qpos - before)).max()))
        dry &= 0.3 * f < np.abs(held[free]).max() < 1.02 * f and creep < 0.1
        friction[f"{f * 1e3:g} mNm"] = dict(
            finger_deg=round(finger, 1), side_deg=round(sideways, 2),
            band_deg=round(max(np.abs(ends[0][n] - ends[1][n]).max() for n in NAMES), 1))
    r = dict(start_deg_and_settle_1deg_s=out, end_error_deg=end,
             all_lines_slack=dict(pose=cut, worst_from_rest_deg=round(away, 1), after_retensioning_deg=recovered),
             end_error_with_dry_friction=friction, friction_creep_2s_deg=creep)
    return r, dict(releases_to_rest=max(end, recovered) < 0.05, friction_is_dry=dry), dict(
        rest_survives_slack_lines=away < 2)


def backlash(o):
    """Lost motion at the spool, measured as a shift of one command at a time."""
    b = opened(o)
    c, out, least = full_command(b), {}, np.inf
    for i, name in enumerate(ACTUATORS):
        n, what = name.split("_")
        g, row = b.geo[n], {}
        # Half way for the side hinge, whose target is a hard stop.
        for label, u in (("rest", 0.0), ("pulled", c[i] if what == "flex" else c[i] / 2)):
            ends = []
            for s in (-0.5, 0.5):
                # Approach from the matching side, as a reversal would.
                rest(b)
                go(b, one(name, u + 4 * s * PLAY_MM))
                go(b, one(name, u + s * PLAY_MM))
                ends.append((np.r_[q(b, n)[0], q(b, n)[1]], tip(b, n).copy()))
            swing = ends[1][0] - ends[0][0]
            own = swing[1:] if what == "flex" else swing[:1]
            row[label + "_deg"] = round(float(np.abs(own).max()), 1)
            row[label + "_tip_mm"] = round(float(np.linalg.norm(ends[1][1] - ends[0][1])), 1)
        rest(b)
        go(b, one(name, c[i]))
        t = float(-b.d.actuator_force[i])
        wrap = SHEATH["mu"] * np.radians(SHEATH["bend_deg"])
        row["sheath_loss_mm"] = round(2 * np.sinh(wrap) * t / b.a.line_n_per_mm, 2)
        out[name] = row
        least = min(least, float(-b.d.actuator_force.max()))
    # Flexor pull at which the side line can no longer hold the side angle.
    limit = {}
    for n, g in b.geo.items():
        angles = np.linspace(*g.hinge["limits"], 40)
        spring = b.a.side_return_nmm + b.a.side_rate_nmm_deg * angles
        arm, cross = side.arms(g.side_spans, angles), side.arms(g.flex_spans, angles) + 0 * angles
        with np.errstate(divide="ignore"):
            t = np.where(cross > 0, spring, b.a.line_cap_n * arm - spring) / np.abs(cross)
        k = int(np.argmin(t))
        limit[n] = dict(flexor_n=round(float(min(t[k], 999)), 1), at_side_deg=round(float(angles[k]), 1),
                        then="side line slack, digit pushed out" if cross[k] > 0 else "side line at its cap, digit pulled in")
    r = dict(swing_for_play_mm=PLAY_MM, channels=out, least_line_tension_n=least, flexor_limit_for_side_control=limit,
             sheath_example=SHEATH)
    return r, {}, dict(
        lines_stay_tight=least > 0.2,
        side_control_holds_at_flexor_cap=min(v["flexor_n"] for v in limit.values()) > b.a.line_cap_n)


def readback(o):
    path = o.out / "hand10.xml"
    b = M.build(o.interfaces, **o.assume)
    a = mujoco.MjModel.from_xml_path(str(path))
    ids = [a.actuator(i).name for i in range(a.nu)]
    r, runs = dict(hinges=a.nq, lines=a.nu, sha_of_interfaces=b.source["sha256"]), []
    with tempfile.TemporaryDirectory() as tmp:
        again, binary = Path(tmp) / "again.xml", Path(tmp) / "hand.mjb"
        mujoco.mj_saveLastXML(str(again), a)
        mujoco.mj_saveModel(a, str(binary))
        models = [b.m, a, mujoco.MjModel.from_xml_path(str(again)),
                  mujoco.MjModel.from_binary_path(str(binary))]
    for m in models:
        d = mujoco.MjData(m)
        mujoco.mj_resetDataKeyframe(m, d, 0)
        d.ctrl[:] = 0.4 * m.actuator_ctrlrange[:, 1]
        mujoco.mj_step(m, d, 1000)
        runs.append(np.degrees(d.qpos))
    r["motion_difference_deg"] = dict(zip(("file", "file_saved_again", "binary"), (
        float(np.abs(x - runs[0]).max()) for x in runs[1:])))
    names = [f"{n}_{j}" for n in NAMES for j in ("side", *(h.split("_")[1] for h in hinges(n)))]
    return r, dict(readback=path.read_text() == b.text and ids == ACTUATORS and a.nq == 19 and a.nu == 10
                   and [a.joint(i).name for i in range(a.nq)] == names
                   and r["motion_difference_deg"]["file"] == r["motion_difference_deg"]["binary"] == 0
                   # MuJoCo rounds numbers when it writes XML itself.
                   and r["motion_difference_deg"]["file_saved_again"] < 0.05)


def variants(o):
    """Other valid interface files work, broken ones are refused."""
    good, _ = side.load(o.interfaces)
    plain = {n: dict(axis=d["axis"].tolist(), pivot=d["pivot"].tolist(), limits=d["limits"].tolist(),
                     pull_mm=d["table"].tolist()) for n, d in good.items()}
    rng, r = np.random.default_rng(5), {}
    angle = np.linspace(0, 25, 9)

    def tried(data, **k):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "interfaces.json"
            side.write(data, p)
            return M.build(p, **{**o.assume, **k})

    stop, skew = copy.deepcopy(plain), copy.deepcopy(plain)
    for n in NAMES:  # rest on the inner stop, drum-like line, flexor through the axis
        stop[n] |= dict(limits=[0, 25], pull_mm=np.c_[angle, 7 * np.radians(angle), 0 * angle].tolist())
        axis = np.array(plain[n]["axis"]) + rng.normal(0, 0.25, 3)
        a = np.linspace(-6, 20, 9)
        s = np.radians(a)
        skew[n] |= dict(axis=(axis / np.linalg.norm(axis)).tolist(), limits=[-6, 20],
                        pull_mm=np.c_[a, 9 * np.sin(s) - 3 * (1 - np.cos(s)), 1.5 * s + s**2].tolist())
    ok = True
    for name, data in (("rest_on_stop", stop), ("skewed_axes_strong_coupling", skew)):
        b = tried(data)
        go(b, np.zeros(10), limit=2)
        held = off(b)
        pose = max(np.linalg.norm(tip(b, n) - analytic(g, *q(b, n))[1]) for n, g in b.geo.items())
        go(b, np.r_[np.zeros(5), list(side_full(b).values())])
        short = max(g.hinge["limits"][1] - q(b, n)[0] for n, g in b.geo.items())
        go(b, np.zeros(10))
        r[name] = dict(rest_drift_deg=held, tip_mm=float(pose), short_of_outer_deg=short, release_deg=off(b),
                       table_error_mm=max(max(g.fit_mm) for g in b.geo.values()))
        ok &= held < 0.05 and pose < 1e-5 and short < 0.3 and off(b) < 0.1
    broken = {
        "missing_digit": lambda d: d.pop("ring"),
        "limits_without_0": lambda d: d["index"].update(limits=[2, 15]),
        "inward_side_pull": lambda d: d["index"].update(pull_mm=[[a, -s, f] for a, s, f in d["index"]["pull_mm"]]),
        "table_too_short": lambda d: d["thumb"].update(limits=[0, 80]),
        "axis_not_unit": lambda d: d["little"].update(axis=[0, 0, 2]),
        "flexor_beats_side_spring": lambda d: d["index"].update(
            pull_mm=[[a, s, 20 * np.radians(a)] for a, s, f in d["index"]["pull_mm"]]),
    }
    refused = {}
    for name, damage in broken.items():
        data = copy.deepcopy(plain)
        damage(data)
        try:
            tried(data)
            refused[name] = "ACCEPTED"
        except ValueError as e:
            refused[name] = str(e)
    r["refused"] = refused
    return r, dict(interface_variants=bool(ok), broken_files_refused="ACCEPTED" not in refused.values())


CORDS = ((2, 8, "palm_down"), (2, 20, "palm_down"), (2, 20, "none"), (2, 40, "palm_down"),
         (2, 100, "palm_down"), (2, 300, "palm_down"), (0, 20, "palm_down"), (2, "matched", "palm_down"))


def matched(b, at_n=4.0):
    """Cord stiffness per joint that puts one flexor line exactly on the curl pose."""
    rest(b)
    for n, g in b.geo.items():
        for j, a in zip(hinges(n), g.curl):
            b.d.joint(j).qpos[0] = np.radians(a)
    mujoco.mj_forward(b.m, b.d)
    out = {}
    for n, g in b.geo.items():
        k = []
        for j, (h, a, r) in enumerate(zip(hinges(n), g.curl, g.rest)):
            e, arm = digit.elastic_at(g.dims, j, a)
            pull = (at_n * digit.flexor_at(g.dims, j, a)[1] - b.d.joint(h).qfrc_bias[0] / MM) / arm
            k.append((pull - b.cal[n]["elastic_n"][j]) / (e - digit.elastic_at(g.dims, j, r)[0]))
        out[n] = np.round(k, 2).tolist()
    return out


def cords(o, hold, ea, trim):
    """What the cord and the resting flexor tension decide. Rest is recalibrated."""
    assume = {**o.assume, "hold_n": hold} | ({} if ea == "matched" else {"elastic_ea_n": ea})
    b = M.build(o.interfaces, trim=trim, gravity=trim, **assume)
    stiff = matched(b) if ea == "matched" else None

    def use(v):
        for n, ks in (stiff or {}).items():
            for h, k, f in zip(hinges(n), ks, v.cal[n]["elastic_n"]):
                i = v.m.tendon(f"{h}_elastic").id
                was = v.m.tendon_stiffness[i]
                v.m.tendon_stiffness[i] = k / MM
                v.m.tendon_lengthspring[i, 1] += f / was - f * MM / k  # same tension at rest
        rest(v)
        return v

    use(b)
    c = best_curl(b, sweep(b, 25)[0])
    rest(b)
    go(b, np.r_[[c[n] for n in NAMES], np.zeros(5)])
    miss = max(np.abs(q(b, n)[1] - b.geo[n].curl).max() for n in NAMES)
    tension = float(-b.d.actuator_force[:5].min())
    go(b, np.zeros(10))
    back = off(b)
    rest(b)
    go(b, b.m.actuator_ctrlrange[:, 0])
    fingers = lambda v: max(np.abs(q(v, n)[1] - v.geo[n].rest).max() for n in NAMES)  # noqa: E731
    slack, sag = fingers(b), 0.0
    for g in M.GRAVITY:
        v = use(M.build(o.interfaces, trim=trim, gravity=g, **assume))
        go(v, np.zeros(10))
        sag = max(sag, fingers(v))
    name = f"{hold:g} N hold, " + ("matched cords" if stiff else f"{ea} N cord")
    row = dict(curl_miss_deg=round(miss, 1), curl_line_n=round(tension, 1), release_error_deg=round(back, 2),
               lines_slack_error_deg=round(slack, 1), worst_orientation_sag_deg=round(sag, 1))
    if trim == "none":
        name += ", preload set without weight"
    if stiff:
        row["cord_n_per_mm"] = stiff
    return {name: row}


SECTIONS = (kinematics, lines, calibration, commands, release, backlash, readback, variants)


def tidy(v):
    if isinstance(v, dict):
        return {k: tidy(x) for k, x in v.items()}
    if isinstance(v, (list, tuple, np.ndarray)):
        return [tidy(x) for x in v]
    if isinstance(v, (bool, np.bool_)):
        return bool(v)
    return float(f"{v:.4g}") if isinstance(v, (float, np.floating)) else v


def dump(r):
    """JSON with every innermost object or list on one line."""
    text = json.dumps(tidy(r), indent=1, ensure_ascii=False)
    for _ in range(2):
        text = re.sub(r"[\[{][^\[\]{}]*[\]}]", lambda m: " ".join(m.group().split()), text)
    return text + "\n"


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--interfaces", type=Path, help="default ../interfaces.json, else provisional")
    p.add_argument("--set", type=M.assumption, action="append", default=[], metavar="NAME=VALUE")
    p.add_argument("--out", type=Path, default=HERE, help="folder for hand10.xml and report.json")
    o = p.parse_args()
    o = SimpleNamespace(interfaces=side.resolve(o.interfaces), assume=dict(o.set), out=o.out)
    b = M.build(o.interfaces, **o.assume)
    o.out.mkdir(exist_ok=True, parents=True)
    (o.out / "hand10.xml").write_text(b.text)
    report = dict(mujoco=mujoco.__version__, interfaces=b.source, assumed={**M.ASSUMED, **o.assume},
                  checks={}, findings={})
    with ProcessPoolExecutor(5) as pool:
        jobs = {f.__name__: pool.submit(f, o) for f in SECTIONS}
        scan = [pool.submit(cords, o, *c) for c in CORDS]
        for name, job in jobs.items():
            data, checks, *found = job.result(timeout=100)
            report[name] = data
            report["checks"] |= checks
            report["findings"] |= found[0] if found else {}
        report["cords"] = {k: v for job in scan for k, v in job.result(timeout=100).items()}
    report["pass"] = all(report["checks"].values())
    (o.out / "report.json").write_text(dump(report))
    print("PROVISIONAL side hinges" if b.source["provisional"] else f"side hinges from {o.interfaces}")
    for kind in ("checks", "findings"):
        for k, v in report[kind].items():
            print(f"{kind[:-1]:8}", "yes" if v else "NO ", k)
    raise SystemExit(not report["pass"])
