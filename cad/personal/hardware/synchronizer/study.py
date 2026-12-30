"""Does the check cord stop the fingertip drift, and what does it cost? Writes results.json, about 1 min.

    /Users/molin/AmazingHand/.venv/bin/python study.py     # no hardware is driven
"""

import json

import numpy as np

from strap import (A, C, HERE, M, NONE, SPRING, BRAID_K, Cord, Path3, Statics, fitted, hand, into_mujoco, poses)

SIDES = list(M.GRAVITY)
DEFAULT = ("rest", "straight", "fist")


def table(s, labels=DEFAULT):
    """Same line commands as acceptance.json, all six ways up."""
    i, target = M.NAMES.index(s.n), poses(s.n)
    out = {}
    for p in labels:
        out[p] = {}
        for o in SIDES:
            q = s.settle(s.cmd[p][i], o, start=target[p])
            out[p][o] = dict(deg=q, tip_mm=s.drift(q, target[p]), cord_n=s.tension(q), flexor_n=s.flexor(q, s.cmd[p][i]))
    return out


def worst(t, p, key="tip_mm"):
    return max(r[key] for r in t[p].values())


def summary(s):
    t = table(s)
    return {**{p + "_tip_mm": worst(t, p) for p in t}, "cord_n": max(worst(t, p, "cord_n") for p in t)}


def free_travel(s):
    """Close slowly from straight to fist in every orientation. Where does the cord pull, and what does it change?"""
    plain = Statics(NONE, s.n)
    i = M.NAMES.index(s.n)
    u = np.linspace(s.cmd["straight"][i], s.cmd["fist"][i], 60)
    peak = dict(cord_n=0.0, extra_flexor_n=0.0)
    for o in SIDES:
        q = p = poses(s.n)["straight"]
        for x in u:
            q, p = s.settle(x, o, start=q), plain.settle(x, o, start=p)
            peak["cord_n"] = max(peak["cord_n"], s.tension(q))
            peak["extra_flexor_n"] = max(peak["extra_flexor_n"], s.flexor(q, x) - plain.flexor(p, x))
    return peak


def wrap(s, mcp):
    """An object stops the proximal bone. Least flexor pull that still bends the PIP to 80 and the DIP to 50."""
    q = [mcp, 30, 12]
    for u in np.arange(0, 20, 0.1):
        q = s.settle(u, "none", start=q, mcp=mcp)
        f = s.flexor(q, u)
        if f > 15:
            return dict(reached=False, at_15_n_deg=q)
        if q[1] >= 80 and q[2] >= 50:
            return dict(reached=True, flexor_n=f, cord_n=s.tension(q), path_grows_mm=s.path(q) - s.l0)
    return dict(reached=False, at_15_n_deg=q)


def floppy(s):
    """Two joint motions that leave the flexor length alone, and how the cord length changes with them, mm/rad."""
    af = -np.array([M.digit.flexor_at(s.g.dims, j, a)[1] for j, a in enumerate(s.rest)])
    ac = s.path.arms(s.rest)
    two = np.array([-1, -af[0] / -af[1], 0])
    left = np.cross(af, ac)
    return dict(flexor_arms=af, cord_arms=ac, mcp_pip_exchange=float(ac @ two), motion_left=left / np.abs(left).max())


def dynamics(cord):
    """MuJoCo, full ten-line hand, same commands."""
    out = {}
    for o in SIDES:
        b = A.trimmed(A.REFERENCE_K)
        law = 0.0
        if cord is not None:
            b, law = into_mujoco(b, cord)
        b.m.opt.gravity[:] = np.array(M.GRAVITY[o]) * 9.81
        _, cmd = hand()
        row = out[o] = dict(length_law_error_mm=law)
        for p in ("rest", "straight", "fist", "rest_again"):
            label = p.split("_")[0]
            C.go(b, cmd[label], ramp=0.45)
            want = C.analytic(b.geo["index"], 0.0, poses()[label])[1]
            row[p] = dict(deg=C.q(b, "index")[1], tip_mm=float(np.linalg.norm(C.tip(b, "index") - want)),
                          speed_deg_s=float(np.degrees(abs(b.d.qvel).max())))
            if cord is not None:
                t = b.d.tendon("check").length[0] / M.MM - b.m.tendon_lengthspring[b.m.tendon("check").id, 1] / M.MM
                row[p]["cord_n"] = max(0.0, cord.k * t)
    return out


def friction_return(cord):
    """Fist and back to the rest command with 1 N mm of dry friction in every hinge. Tip error, mm."""
    out = {}
    for o in ("palm_down", "palm_up"):
        b = A.trimmed(A.REFERENCE_K)
        if cord is not None:
            b, _ = into_mujoco(b, cord)
        b.m.opt.gravity[:] = np.array(M.GRAVITY[o]) * 9.81
        b.m.dof_frictionloss[:] = 0.001
        for p in ("fist", "rest"):
            C.go(b, hand()[1][p], ramp=0.45)
        want = C.analytic(b.geo["index"], 0.0, poses()["rest"])[1]
        out[o] = float(np.linalg.norm(C.tip(b, "index") - want))
    return out


def tidy(v):
    if isinstance(v, dict):
        return {str(k): tidy(x) for k, x in v.items()}
    if isinstance(v, (list, tuple, np.ndarray)):
        return [tidy(x) for x in v]
    if isinstance(v, (bool, np.bool_)):
        return bool(v)
    return round(float(v), 4) if isinstance(v, (float, np.floating)) else v


def main():
    plain, best = Statics(NONE), Statics(fitted())
    P = poses()
    out = dict(
        scope=__doc__.split("\n")[0] + " Calculated; nothing here was measured. No glove, cord friction or object weight.",
        cord=dict(braid_n_per_mm=BRAID_K, spring=SPRING),
        length_from_rest_mm={k: best.path(q) - best.l0 for k, q in P.items()},
        exchange=floppy(best),
        plain=table(plain), fitted=table(best))
    old = json.loads((HERE.parent / "dynamics/acceptance.json").read_text())["scenarios"]
    out["statics_vs_acceptance_deg"] = max(
        np.abs(np.array(old[o][p]["reached_deg"]["index"][1:]) - out["plain"][p][o]["deg"]).max() for o in SIDES for p in DEFAULT)
    # What each choice buys.
    out["choices"] = {
        "no cord": summary(plain),
        "MCP-PIP only, rigid braid": summary(Statics(Cord(), joints=2)),
        "MCP-PIP only, 0.6 N/mm elastic": summary(Statics(Cord(0.6), joints=2)),
        "three joints, 0.6 N/mm elastic": summary(Statics(Cord(0.6))),
        "three joints, 1.2 N/mm elastic": summary(Statics(Cord(1.2))),
        "three joints, rigid braid": summary(Statics(Cord())),
        "three joints, braid + spring": summary(best),
    }
    out["set_errors"] = {}
    for mm in (-0.3, -0.2, -0.1, 0.0, 0.1, 0.2, 0.3, 0.5):
        out["set_errors"][f"slack {mm:+.1f} mm"] = summary(Statics(fitted(slack=mm)))
    for t0 in (0.5, 0.75, 1.0, 1.41, 2.13):
        out["set_errors"][f"spring opens at {t0} N"] = summary(Statics(Cord(BRAID_K, t0, SPRING["rate"])))
    for name, kw in {"dorsal cords 10% stiffer": dict(dorsal=1.1), "dorsal cords 10% softer": dict(dorsal=0.9),
                     "dorsal free lengths +0.1 mm": dict(free_mm=0.1), "line 2.5 N/mm": dict(line_k=2.5)}.items():
        out["set_errors"][name] = dict(plain=summary(Statics(NONE, **kw)), fitted=summary(Statics(fitted(), **kw)))
    out["free_travel"] = free_travel(best)
    out["wrap_object"] = {f"MCP held at {m}": {k: wrap(Statics(c), m) for k, c in
                          {"no cord": NONE, "rigid braid": Cord(), "braid + spring": fitted()}.items()} for m in (10, 28, 45)}
    out["other_fingers_same_radii"] = {n: dict(plain=summary(Statics(NONE, n)), fitted=summary(Statics(fitted(), n)),
        length_from_rest_mm={k: Path3(hand()[0].geo[n].dims)(q) - Statics(NONE, n).l0 for k, q in poses(n).items()})
        for n in ("middle", "ring", "little")}
    out["mujoco"] = dict(plain=dynamics(None), fitted=dynamics(Cord()))
    out["return_with_joint_friction_tip_mm"] = dict(plain=friction_return(None), fitted=friction_return(Cord()))
    out = tidy(out)
    m = out["mujoco"]
    out["checks"] = checks = dict(
        statics_reproduce_acceptance=out["statics_vs_acceptance_deg"] < 0.1,
        mujoco_follows_length_law=max(r["length_law_error_mm"] for r in m["fitted"].values()) < 1e-4,
        mujoco_matches_statics=max(abs(m["fitted"][o][p]["tip_mm"] - out["fitted"][p][o]["tip_mm"]) for o in SIDES for p in DEFAULT) < 0.1,
        mujoco_settled=max(r[p]["speed_deg_s"] for v in m.values() for r in v.values() for p in ("rest", "straight", "fist")) < 0.05,
        spring_stays_shut_in_free_poses=max(r[p]["cord_n"] for r in m["fitted"].values() for p in ("rest", "straight", "fist")) < SPRING["initial"] - SPRING["initial_tol"],
    )
    (HERE / "results.json").write_text(json.dumps(out, indent=1) + "\n")
    for k in ("length_from_rest_mm", "exchange", "choices", "set_errors", "free_travel", "wrap_object", "other_fingers_same_radii", "return_with_joint_friction_tip_mm", "checks"):
        print(k)
        for a, b in out[k].items():
            print("   ", a, b)
    for k in ("plain", "fitted"):
        for p in DEFAULT:
            print(k, p, {o: (r["deg"], r["tip_mm"], m[k][o][p]["tip_mm"]) for o, r in out[k][p].items()})
    assert all(checks.values()), checks


if __name__ == "__main__":
    main()
