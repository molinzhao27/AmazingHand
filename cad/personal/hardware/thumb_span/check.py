"""Checks of the wide-span thumb hinge against the real palm, lines, poses and finger cores.

    .venv/bin/python cad/personal/hardware/thumb_span/check.py     # under a minute, exits 1 on a failure

Builds only into thumb_span/out (ignored by git) and writes report.json here.
"""

import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import trimesh as tm

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
from hardware import frames  # noqa: E402

frames.BUILD = HERE / "out"  # before hardware.parts reads it, so no shared cache is touched
from digits import digit  # noqa: E402
from hardware import bridge, cords, parts, poses  # noqa: E402
from hardware.frames import NAMES, Kinematics, write  # noqa: E402
from hardware.thumb import check as C  # noqa: E402
from hardware.thumb import module as approved  # noqa: E402
from hardware.thumb_span import module as span  # noqa: E402
from mechanism import dimensions  # noqa: E402
from rig import apply  # noqa: E402

Q = (span.Q_MIN, span.Q_MAX)
SIDE_BUDGET = 9.4  # mm of opposition line, including the two allowances below
FAR = 3.0  # mm, cut-off of the solid to solid gap search, which is slow beyond it
STRETCH_SLACK = 1.33  # mm, thumb side line, transmission/README.md (6.2 - 4.87)


def solid(shape):
    return C.manifold(C.mesh(shape))


def open_pose(kin):
    """The spread preset of poses.py with the thumb on its open stop."""
    return {**poses.presets(kin)["spread"], "thumb": np.r_[kin.interfaces["thumb"]["limits"][0], 0.0, 0.0]}


def cache(n):
    from hardware.knuckles.module import build as knuckle

    parts.CACHE.mkdir(parents=True, exist_ok=True)
    parts.cache_module(n, span.build(n) if n == "thumb" else knuckle(n))
    d = dimensions()[n]
    solids = digit.build_digit(*d.parameters(), screw_side=-1)
    for j, k in enumerate(digit.names(len(d.lengths))):
        m = C.mesh(solids[k])
        m.vertices[:, 1] -= sum(d.lengths[:j])  # origin at its own hinge
        np.savez(parts.CACHE / f"core_{n}{j}.npz", v=m.vertices, f=m.faces)


# ---------------------------------------------------------------- jobs
def hinge(_):
    M = span.base
    part, joint = M.build(), M.frames()[0]
    shapes = {"fixed": part["fixed"], **part["moving"], **part["metal"], **part["static_metal"]}
    meshes = {k: C.mesh(s) for k, s in shapes.items()}
    s = {k: C.manifold(m) for k, m in meshes.items()}
    moving, hits = [*part["moving"], *part["metal"]], {}

    def at(k, q):
        return s[k].transform(M.swing(q, joint)[:3]) if k in moving else s[k]

    for q in np.unique(np.r_[0.0, np.linspace(*Q, 25)]):
        for a in ("fixed", "hinge_pin"):
            for b in moving:
                if (v := C.overlap(s[a], at(b, q))) > 1e-3:
                    hits[f"{a}/{b}@{q:.1f}"] = round(v, 3)
    stops = {q: round(C.overlap(s["fixed"], at("carrier", q)), 2) for q in (Q[0] - 1, Q[1] + 2)}
    # Lines over the full travel, from the wrist
    qs, lines, rub = np.linspace(*Q, 83), {}, {}
    for k in ("flex", "side"):
        length = np.array([cords.length(part["paths"](q)[k]) for q in qs])
        arm = -np.gradient(length, np.radians(qs))[1:-1]
        lines[k] = {"travel_mm": round(np.ptp(length), 2), "arm_mm": [round(arm.min(), 2), round(arm.max(), 2)]}
    for q in np.linspace(*Q, 9):
        for k, p in part["paths"](q).items():
            for t in C.thread(np.vstack([M.LANES[k], p]), C.LINE / 2):
                for n in s:
                    if (v := C.overlap(t, at(n, q))) > 1e-3:
                        rub[f"{k}/{n}@{q:.1f}"] = round(v, 4)
    # Elastic: web hole, over the tongue rim (straight when open), carrier tunnel, clamp
    r, lengths, cord_hits = M.CORD_Z, {}, {}
    for q in (Q[0], Q[0] / 2, 0.0, Q[1] / 2, Q[1]):
        turn = np.linspace(0, np.radians(max(q, 0)), 9)
        rim = [[r * np.sin(t), r * np.cos(t)] for t in turn] if q > 0 else [[0, r]] if q == 0 else []
        back = np.linalg.inv(joint) @ M.swing(q, joint) @ joint
        tail = apply(back, [[0, y, r] for y in ((9.9,) if q < 0 else ()) + (M.CLAMP_Y - 1.5,)])
        for x in (-M.CORD / 2, M.CORD / 2):
            wide = x * 2 * M.CORD_X / M.CORD
            p = np.vstack([[[wide, M.REAR + 1.2, r], [wide, -5, r]], *[[[x, *yz]] for yz in rim], tail + [x, 0, 0]])
            lengths[q] = cords.length(p)
            for t in C.thread(apply(joint, p), M.CORD / 2 - 0.05):
                for n in ("fixed", "carrier"):
                    if (v := C.overlap(t, at(n, q))) > 1e-3:
                        cord_hits[f"{n}@{q:.1f}"] = round(v, 3)
    stretch = lengths[Q[1]] - lengths[Q[0]]
    # Opposition line tension that balances the two strands, without friction or gravity.
    # Elastic: 1 N per strand at the open stop, assumed rates in N/mm per strand.
    side = lambda q: cords.length(part["paths"](q)["side"])  # noqa: E731
    arm = {q: (side(q - 0.5) - side(q + 0.5)) / np.radians(1) for q in (0.0, Q[1])}
    hold = {f"{q:.0f} deg, {k} N/mm": round(2 * (1 + k * (lengths[q] - lengths[Q[0]])) * r / arm[q], 1)
            for q in arm for k in (0.2, 0.5)}
    seat, old = M.frames()[2].frame, approved.build()["moving"]["carrier"]
    down = {k: C.printing({"fixed": meshes["fixed"], "carrier": m}, joint, seat)["carrier"]["-Y seat"]
            for k, m in (("span", meshes["carrier"]), ("approved", C.mesh(old)))}
    return {
        "overlap_mm3": hits, "past_stop_overlap_mm3": stops, "lines": lines, "line_overlap_mm3": rub,
        "side_with_stretch_and_slack_mm": round(lines["side"]["travel_mm"] + STRETCH_SLACK, 2),
        "elastic": {"overlap_mm3": cord_hits, "stretch_from_open_mm": {f"{q:.1f}": round(v - lengths[Q[0]], 2) for q, v in lengths.items()},
                    "free_span_mm": round(lengths[Q[0]], 1), "strain": round(stretch / lengths[Q[0]], 2)},
        "line_tension_to_hold_N": hold,
        "carrier_overhang_and_bed_mm2": down,
        "depth_below_rest_skin_mm": C.skin(meshes),
        "volume_mm3": {k: round(shapes[k].Volume()) for k in ("fixed", "carrier")},
    }


def palm(_):
    data = parts.load_interfaces()
    report = bridge.route_report(bridge.heel_lines(data))
    frame = bridge.palm(data, list(parts.module_parts(data))).shape
    body = solid(frame)
    joint, M = span.base.frames()[0], span.base
    # The fork itself is checked in hinge(); this adds heel, struts and the four finger modules
    clash, gap = {}, {}
    for n, kind in data["thumb"]["parts"].items():
        if kind not in ("moving", "metal"):
            continue
        s = solid(parts.cq.Shape.importBrep(str(parts.CACHE / f"{n}.brep")).Solids()[0])
        for q in np.linspace(*Q, 13):
            if (v := C.overlap(body, s.transform(M.swing(q, joint)[:3]))) > 1e-3:
                clash[f"{n}@{q:.1f}"] = round(v, 3)
    for q in (Q[0], 0.0, Q[1]):
        kin = Kinematics(data)
        for key, p in cords.routes(kin, data, {**kin.rest, "thumb": np.r_[q, kin.rest["thumb"][1:]]}).items():
            n, k = key.split("_")
            open_run = np.vstack([p[0], data[n]["entry"][k]])  # wrist to first guide
            gap[key] = round(min(t.min_gap(body, 5) for t in C.thread(np.vstack([p[1], open_run[1]]), C.LINE / 2)), 2)
    old = json.loads((frames.ASM / "hand_10.json").read_text())["approach"]["closest_centerlines_mm"]
    return {"solids": len(frame.Solids()), "valid": frame.isValid(), "volume_mm3": round(frame.Volume()),
            "moving_overlap_mm3": clash, "line_to_palm_gap_mm": gap,
            "closest_lines_mm": dict(list(report["closest_centerlines_mm"].items())[:3]),
            "closest_lines_approved_mm": dict(list(old.items())[:3])}


class Cores:
    """Printed finger and thumb solids moved by hardware.frames.Kinematics."""

    def __init__(self, kin, module):
        self.kin, self.joint, self.swing = kin, module.frames()[0], module.swing
        self.links = {}
        for n, d in kin.specs.items():
            for j in range(len(d.lengths)):
                with np.load(parts.CACHE / f"core_{n}{j}.npz") as f:
                    self.links[n, j] = C.manifold(tm.Trimesh(f["v"], f["f"], process=False))
        self.hub = {k: solid(s) for k, s in module.build()["moving"].items()}

    def gap(self, pose):
        """(least gap thumb to fingers, pair). FAR means at least that much."""
        w = self.kin.world(pose)
        placed = {(n, j): s.transform(w[frames.LINKS[n][j]][:3]) for (n, j), s in self.links.items()}
        thumb = {j: s for (n, j), s in placed.items() if n == "thumb"}
        thumb |= {k: s.transform(self.swing(pose["thumb"][0], self.joint)[:3]) for k, s in self.hub.items()}
        return min((round(a.min_gap(b, FAR), 2), f"thumb {i}/{n}{j}") for i, a in thumb.items()
                   for (n, j), b in placed.items() if n != "thumb")


def pad(kin, pose):
    """Cosine between the thumb pad normal and the direction to the nearest folded finger."""
    g, pts = kin.world(pose)[15], kin.points(pose)
    m = apply(g, [0, 0.7 * kin.specs["thumb"].lengths[1], 0])
    v, r = zip(*(poses._samples(kin, n, pts[n]) for n in ("index", "middle")))
    v, r = np.vstack(v), np.concatenate(r)
    d = v[np.argmin(np.linalg.norm(v - m, axis=1) - r)] - m
    return float(-g[:3, 2] @ d / np.linalg.norm(d))


def motion(which):
    new = which == "span"
    kin = Kinematics(parts.load_interfaces()) if new else Kinematics()
    P = poses.presets(kin)
    P["open"] = open_pose(kin)
    if new:
        cords.self_check(kin)
        old = Kinematics()
        assert all(np.allclose(kin.world(p)[1:16], old.world(p)[1:16], atol=1e-9) for p in (kin.rest, kin.curl))
    target = kin.hand.landmarks("spread")["thumb"][1:]
    got = kin.points(P["open"])["thumb"]
    core = Cores(kin, span.base if new else approved)
    routes = {"rest>open": ("rest", "open"), "open>clear": ("open", "clear"),
              "clear>folded": ("clear", "folded"), "folded>fist": ("folded", "fist"), "rest>curl": ("rest", "curl")}
    seq = {}
    for k, (a, b) in routes.items():
        steps = [core.gap(frames.interpolate(P[a], P[b], t)) for t in np.linspace(0, 1, 7)]
        for t in np.linspace(0, 1, 41):
            kin.validate(frames.interpolate(P[a], P[b], t))
        seq[k] = min(steps)
    pulls = {k: kin.pulls(P[k]) for k in ("open", "rest", "clear", "fist")}
    sweep = {k: round(v, 2) for k, v in poses.thumb_clearance(kin, P["fist"]).items() if k in ("index", "middle")}
    return {
        "open": {"thumb_deg": P["open"]["thumb"], "tip_mm": got[-1].round(1), "target_tip_mm": target[-1].round(1),
                 "error_mm_mcp_ip_tip": np.linalg.norm(got - target, axis=1).round(1)},
        "fist": {"thumb_deg": P["fist"]["thumb"], "tip_mm": kin.points(P["fist"])["thumb"][-1].round(1),
                 "outline_gap_mm": sweep, "core_gap_mm": core.gap(P["fist"]), "pad_facing": round(pad(kin, P["fist"]), 2)},
        "side_mm_from_rest": {k: round(v["thumb_side"] - pulls["rest"]["thumb_side"], 2) for k, v in pulls.items()},
        "sequence_least_core_gap_mm": seq,
        # Control: the same bends without the swing must run into the fingers
        "fist_without_swing_gap_mm": core.gap({**P["fist"], "thumb": np.r_[0.0, P["fist"]["thumb"][1:]]}),
    }


def passed(r):
    h, p, m = r["hinge"], r["palm"], r["span"]
    return {
        "hinge clear over full travel": not h["overlap_mm3"],
        "both hard stops engage": min(h["past_stop_overlap_mm3"].values()) > 0.1,
        "lines clear": not h["line_overlap_mm3"] and min(p["line_to_palm_gap_mm"].values()) > 0.1,
        "elastic clear": not h["elastic"]["overlap_mm3"],
        "side line within budget": h["side_with_stretch_and_slack_mm"] <= SIDE_BUDGET,
        "inside the rest skin": min(h["depth_below_rest_skin_mm"].values()) > 0.4,
        "one valid palm": p["solids"] == 1 and p["valid"],
        "moving parts clear the palm": not p["moving_overlap_mm3"],
        "fist outline no tighter than 0.3": min(m["fist"]["outline_gap_mm"].values()) > 0.3,
        "sequences clear": min(v[0] for v in m["sequence_least_core_gap_mm"].values()) > 0.3,
        "collision control detects contact": m["fist_without_swing_gap_mm"][0] == 0,
        "opens further than the approved hinge": m["open"]["error_mm_mcp_ip_tip"][-1] < r["approved"]["open"]["error_mm_mcp_ip_tip"][-1],
    }


def main():
    with ProcessPoolExecutor(min(5, os.cpu_count() or 1)) as pool:
        list(pool.map(cache, NAMES))
        jobs = {"hinge": pool.submit(hinge, 0), "palm": pool.submit(palm, 0),
                "span": pool.submit(motion, "span"), "approved": pool.submit(motion, "approved")}
        report = {k: j.result() for k, j in jobs.items()}
    report["design"] = {"phi_psi_deg": [span.PHI, span.PSI], "axis": span.frames()[1].round(4),
                        "pivot_mm": span.frames()[0][:3, 3].round(3), "limits_deg": Q}
    report["checks"] = {k: bool(v) for k, v in passed(report).items()}
    write(HERE / "report.json", report)
    print((HERE / "report.json").read_text())
    if not all(report["checks"].values()):
        sys.exit("Check failed: " + ", ".join(k for k, v in report["checks"].items() if not v))


if __name__ == "__main__":
    main()
