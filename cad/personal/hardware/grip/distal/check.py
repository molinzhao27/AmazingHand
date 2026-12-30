"""Leverage, travel, collisions, line contact and access of the four new fingertip links.

From cad/personal:
  python -m hardware.grip.distal.check                      # everything, two processes
  python -m hardware.grip.distal.check leverage line        # some stages, kept in a temporary folder
  python -m hardware.grip.distal.check --join               # then write report.json and travel.json

Stages: leverage, line, rigid. Independent, so two shells can share the work.
The other parts come from the committed STEP. HAND_CACHE may point at an existing
out/hardware folder with their meshes. It is only read.
"""

import os

for _k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "VECLIB_MAXIMUM_THREADS", "IGL_NUM_THREADS", "TBB_NUM_THREADS"):
    os.environ.setdefault(_k, "1")

import hashlib
import itertools
import json
import sys
import time
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import igl
import manifold3d as mf
import numpy as np
import trimesh as tm

from check_assembly import solid
from digits import digit
from hardware.anchors import extension_limit
from hardware.cords import length
from hardware.frames import ASM, JOINT_LIMITS, LINKS, write
from hardware.poses import ROUTES, presets, route as steps
from hardware.wear import lips, solids
from hardware.wear.sweep import dense, grid
from rig import apply

from . import cad, route

EPS = 1e-3  # mm3, as hardware.check
CLEAR = 0.20  # least centre distance of the 0.25 mm radius line, as hardware.wear.trial
PROBE = 0.7  # threading wire


def hashes():
    return {p.stem: hashlib.sha256(p.read_bytes()).hexdigest()[:16] for p in sorted((route.HERE / "stl").glob("*.stl"))}


def use_cache():
    tag = hashlib.sha256((ASM / "hand_10.step").read_bytes()).hexdigest()[:12]
    given = os.environ.get("HAND_CACHE")
    if given and (Path(given) / "wear" / tag).is_dir():
        have = {p.stem for p in (Path(given) / "wear" / tag).glob("*.npz")}
        if have >= set(solids.step_parts()):
            solids.BUILD = Path(given)
            return
    solids.BUILD = Path(tempfile.gettempdir()) / "hand_10_meshes"


def new_mesh(n):
    return tm.load_mesh(route.HERE / f"stl/{n}_distal.stl")


def poses(h):
    out = {k: dict(v) for k, v in presets(h).items()}
    out["bottle"] = route.bottle()
    return out


def motions(h, ps, count):
    """Every documented motion plus rest to bottle."""
    for name in ROUTES:
        for a, b, t, pose in steps(ps, name, count):
            yield f"{a}-{b}@{t:.3f}", pose
    for t in np.linspace(0, 1, count + 1):
        yield f"rest-bottle@{t:.3f}", {
            n: (1 - t) * h.rest[n] + t * ps["bottle"][n] for n in ps["bottle"]}


# ---------------------------------------------------------------- leverage and travel
def leverage(n):
    h, goal = route.kin(), route.bottle()[n]
    ps = poses(h)
    both = lambda q: [route.evaluate(n, q, new) for new in (False, True)]
    L0 = [x[0] for x in both(h.rest[n])]
    out = {"poses": {}, "dip_sweep_at_bottle": []}
    for k, pose in ps.items():
        was, now = both(pose[n])
        out["poses"][k] = {
            "angles_deg": np.round(pose[n], 3),
            "arms_mm": {"before": was[1].round(4), "after": now[1].round(4)},
            "dip_ratio": round(now[1][3] / was[1][3], 4),
            "pull_from_rest_mm": {"before": round(L0[0] - was[0], 4), "after": round(L0[1] - now[0], 4)},
            "turn_in_finger_deg": {
                w: round(sum(v for g, v in x[2].items() if g.split()[0] in ("MCP", "PIP", "DIP")), 2)
                for w, x in (("before", was), ("after", now))},
            "turn_on_dip_lip_deg": {"before": round(was[2]["DIP tongue"], 2), "after": round(now[2]["DIP tongue"], 2)},
        }
    base = [x[0] for x in both(np.r_[goal[:3], 0.0])]
    for a in np.r_[0:76:5]:
        x = both(np.r_[goal[:3], float(a)])
        out["dip_sweep_at_bottle"].append({
            "dip_deg": int(a),
            "arm_mm": [round(v[1][3], 4) for v in x],
            "pull_mm": [round(b - v[0], 4) for b, v in zip(base, x)]})
    inside = [1.0, 0, 0, 0]  # central differences need room on both sides of the side limit
    err = [np.abs(route.gradient(n, q) - route.evaluate(n, q)[1]).max()
           for q in (goal + inside, 0.5 * (h.rest[n] + goal) + inside, np.array([1.0, 60, 70, 50]))]
    out["arm_vs_length_gradient_max_mm"] = round(float(max(err)), 6)
    # Side, MCP and PIP against the current hand, everywhere.
    worst = {"side": 0.0, "mcp": 0.0, "pip": 0.0}
    last = {"side": None, "mcp": None, "pip": None}  # largest PIP angle at which an arm still differs
    grid_q = [np.array([g, m, p, d]) for g in h.interfaces[n]["limits"]
              for m in np.linspace(max(0.0, extension_limit(n, 0)), 90, 4)
              for p in (0, 3, 6, 9, 12, 15, 20, 30, 50, 75, 100) for d in (0, 5, 12, 25, 45, 66, 75)]
    for q in grid_q:
        was, now = both(q)
        gap = np.abs(now[1] - was[1])[:3]
        worst = {k: max(v, float(g)) for (k, v), g in zip(worst.items(), gap)}
        for k, g in zip(last, gap):
            if g > 0.01:
                last[k] = max(last[k] or 0.0, float(q[2]))
    out["other_joints"] = {
        "checked_poses": len(grid_q),
        "largest_arm_change_mm": {k: round(v, 4) for k, v in worst.items()},
        "changes_over_0.01_mm_only_up_to_pip_deg": last}
    r, f = out["poses"]["rest"]["dip_ratio"], out["poses"]["fist"]["dip_ratio"]
    out["dip_return"] = {
        "tension_at_rest_relative_to_now": r,
        "line_tension_at_fist_after_that_retune": round(r / f, 3),
        "meaning": "Rest needs this share of the present DIP elastic tension. If the whole elastic curve is scaled so, the DIP needs this many times the present line tension at the fist."}
    return n, out


def jaw(n):
    """Joint angle beyond which the closing palmar faces leave less than one line diameter."""
    d = route.dims(route.kin(), n)
    reach = lambda z, y: 76 - 2 * np.degrees(np.arcsin(0.25 / np.hypot(z, y)))
    return {"before": round(reach(d.line_r[2] + digit.CHANNEL_D / 2, digit._guide_y(d, 2)[1]), 1),
            "after": round(reach(route.LINE_Z + route.BORE_D / 2, route.mouth_y()), 1),
            "rule": "Facing planes assumed at the mouth. The middle link's plane really starts at the radius below, outside the new mouth.",
            "faces_start_at_radius_mm": round(d.R[2] + digit.RADIAL_GAP, 2),
            "fist_target": 63.0 if n == "little" else 66.0}


# ---------------------------------------------------------------- solids
def rigid(n):
    """New link against every other part, on the motions and over the whole finger range."""
    use_cache()
    h, ps = route.kin(), poses(route.kin())
    info = {k: b for k, (b, _) in solids.step_parts().items()}
    me = f"{n}_distal"
    meshes = solids.cached_meshes(list(info))
    body = {k: solid(new_mesh(k.split("_")[0]) if k in {f"{f}_distal" for f in route.FINGERS} else m)
            for k, (_, m) in meshes.items()}
    corner = {k: np.array(list(itertools.product(*np.reshape(v.bounding_box(), (2, 3)).T))) for k, v in body.items()}
    hits, count = {}, {"poses": 0, "booleans": 0}

    def test(label, pose, others):
        T = h.transforms(pose)
        a = body[me].transform(T[info[me]][:3])
        c = apply(T[info[me]], corner[me])
        lo, hi = c.min(0), c.max(0)
        count["poses"] += 1
        for k in others:
            c = apply(T[info[k]], corner[k])
            if (c.min(0) > hi).any() or (c.max(0) < lo).any():
                continue
            count["booleans"] += 1
            v = (a ^ body[k].transform(T[info[k]][:3])).volume()
            if v > EPS and v > hits.get(k, (0,))[0]:
                hits[k] = round(v, 5), label

    rest = [k for k in info if k != me and info[k] != info[me]]
    for label, pose in motions(h, ps, 24):
        test(label, pose, rest)
    own = [k for k in rest if k.startswith(n + "_")]
    lim = JOINT_LIMITS[n]
    for m, p, a in itertools.product((max(0.0, extension_limit(n, 0)), lim[0]), (0, lim[1] / 2, lim[1]), range(76)):
        test(f"grid {m:g} {p:g} {a}", {**h.rest, n: np.array([0.0, m, p, a])}, own)
    # Hard stops: straight frame, about the DIP pin.
    inv = np.linalg.inv(h.neutral)
    W = h.world({**h.rest, n: np.r_[h.rest[n][:3], 0.0]})
    a, b = LINKS[n][1:]
    stops = {}
    for x in (-2.0, 77.0):
        turned = W[b].copy()
        turned[:3, :3] = turned[:3, :3] @ digit_rx(-x)
        mid, tip = body[f"{n}_middle"].transform((W[a] @ inv[a])[:3]), body[me].transform((turned @ inv[b])[:3])
        stops[f"{x:g}"] = round((mid ^ tip).volume(), 3)
    return n, {"interferences_mm3": hits, "evaluated": count, "overlap_one_degree_past_the_stops_mm3": stops}


def digit_rx(a):
    from rig import rx
    return rx(a)


def compare(n):
    """What changed against the current link, in the DIP frame. Also the thinnest wall at the pin."""
    use_cache()
    h = route.kin()
    inv = np.linalg.inv(h.neutral[LINKS[n][2]])
    old = solids.cached_meshes([f"{n}_distal"])[f"{n}_distal"][1].copy().apply_transform(inv)
    new = new_mesh(n).apply_transform(inv)
    # Exact, on the CAD solids: the same body with the former cuts is the committed link.
    d = route.dims(h, n)
    former = cad.body(d, 2, cad.side_of(n)).cut(*cad.former_tools(d, 2)).Volume(1e-7)
    committed = lips.link(n, "distal").Volume(1e-7)
    boxes = [t.BoundingBox() for t in cad.flexor_tools(d, 2)]
    # Coarse, on the meshes: the new part sits where the old one was.
    p = np.vstack([new.vertices, new.triangles_center])
    p = p[(p[:, 2] > 0.02) | (np.abs(p[:, 0]) > 1.75)]
    away = float(np.sqrt(igl.point_mesh_squared_distance(p, old.vertices, old.faces)[0].max()))
    # Rays from the pin axis at the middle of the groove.
    ang = np.radians(np.arange(-160, 75, 1.0))
    walls = []
    for t in ang[(ang < np.radians(-20))]:
        u = np.array([0, np.cos(t), np.sin(t)])
        hit = new.ray.intersects_location([[0.013, 0, 0]], [u])[0]
        s = np.unique(np.round((hit - [0.013, 0, 0]) @ u, 4))
        walls.append((s[1] - s[0], np.degrees(t)))
    low = min(walls)
    return {"volume_mm3": [round(old.volume, 2), round(new.volume, 2)],
            "same_body_volume_error_mm3": round(abs(former - committed), 6),
            "new_cuts_reach": {"sideways_mm": round(max(b.xmax for b in boxes), 3),
                               "above_pin_axis_mm": round(max(b.zmax for b in boxes[1:]), 3)},
            "meshes_apart_outside_the_cuts_mm": round(away, 4),
            "size_change_mm": float(np.abs(new.bounds - old.bounds).max().round(4)),
            "least_wall_at_pin_bore_mm": round(low[0], 3), "at_polar_deg": round(low[1])}


# ---------------------------------------------------------------- line and access
def clearance(n):
    names = [f"{n}_{k}" for k in ("base", "proximal", "middle", "distal")] + ["palm_10"]
    C = solids.Clearance(names)
    m = new_mesh(n)
    tree = igl.AABB()
    tree.init(m.vertices, m.faces)
    C.parts[f"{n}_distal"] = LINKS[n][2], m, tree
    return C


def contact(n):
    use_cache()
    h, ps = route.kin(), poses(route.kin())
    C = clearance(n)
    near, tip, count = (9.0, "", ""), (9.0, ""), 0
    todo = [(k, p[n]) for k, p in motions(h, ps, 12)] + [("grid " + str(np.round(q, 1)), q) for q in grid(h, n, "flex")]
    seen = set()
    for label, q in todo:
        key = tuple(np.round(q, 6))
        if key in seen:
            continue
        seen.add(key)
        pose, _, p = route.solve(n, q)
        pts, T = dense(p), h.transforms(pose)
        # Every 8th point first, 0.4 mm apart at most. Distance changes no faster than position,
        # so every point left out is more than 0.3 mm from plastic.
        rough = np.repeat(C(pts[::8], T)[0], 8)[:len(pts)]
        after = np.append(rough[8:], np.full(8, rough[-1]))[:len(pts)]
        pts = pts[(np.minimum(rough, after) < 0.3 + 0.4) | (np.arange(len(pts)) > len(pts) - 9)]
        d, who = C(pts, T)
        i = d.argmin()
        if d[i] < near[0]:
            near = float(d[i]), str(who[i]), label
        mine = who == f"{n}_distal"
        if mine.any() and d[mine].min() < tip[0]:
            tip = float(d[mine].min()), label
        count += 1
    # Threading: a wire bent like a taut line, with the joint part closed.
    q = np.r_[h.rest[n][:3], 35.0]
    pose, rr, p = route.solve(n, q, line=PROBE / 2)
    bones = [i for i, r in enumerate(rr) if r.guide.startswith("DIP") or r.guide == "stopper"]
    wire = dense(p[bones[0]:])
    d, _ = C(wire, h.transforms(pose))
    # Knot and washer: 3.2 mm across, dropped in from the palmar side.
    d0 = route.dims(h, n)
    y = route.pocket_y(d0) + 0.1
    b = solid(new_mesh(n).apply_transform(np.linalg.inv(h.neutral[LINKS[n][2]])))
    disc = mf.Manifold.cylinder(3.8, 1.6, 1.6, 64).rotate([-90, 0, 0]).translate([0, y, -route.LINE_Z])
    drop = mf.Manifold.batch_hull([disc, disc.translate([0, 0, -10])])
    # A straight rod in through the mouth, lying low in the tunnel.
    rod = {}
    for size in (0.7, 0.8, 1.0):
        z = -route.LINE_Z - (route.BORE_D - size) / 2 + 0.02
        s = mf.Manifold.cylinder(18, size / 2, size / 2, 48).rotate([-90, 0, 0]).translate([0, -12, z])
        rod[f"{size:g}"] = round((s ^ b).volume(), 4)
    return n, {
        "poses": count,
        "least_centre_distance_mm": {"mm": round(near[0], 3), "part": near[1], "at": near[2]},
        "least_on_new_link_mm": {"mm": round(tip[0], 3), "at": tip[1]},
        "threading_wire": {"diameter_mm": PROBE, "dip_deg": 35, "least_centre_distance_mm": round(float(d.min()), 3)},
        "stopper_3.2_mm_drop_in_overlap_mm3": round((drop ^ b).volume(), 5),
        "straight_rod_overlap_mm3": rod}


def verdict(r):
    fine = {}
    for n in route.FINGERS:
        a, s, c, g = (r[k][n] for k in ("leverage", "rigid", "line", "geometry"))
        fine[n] = {
            "arms_match_length_gradient": a["arm_vs_length_gradient_max_mm"] < 0.01,
            "pip_mcp_side_same_at_rest_bottle_curl_fist": max(
                np.abs(np.subtract(a["poses"][k]["arms_mm"]["after"], a["poses"][k]["arms_mm"]["before"]))[:3].max()
                for k in ("rest", "bottle", "curl", "fist")) < 0.002,
            "no_interference": not s["interferences_mm3"],
            "both_stops_present": min(s["overlap_one_degree_past_the_stops_mm3"].values()) > 0.05,
            "line_clear": c["least_centre_distance_mm"]["mm"] >= CLEAR,
            "threading_wire_clear": c["threading_wire"]["least_centre_distance_mm"] >= PROBE / 2 - 0.05,
            "stopper_drops_in": c["stopper_3.2_mm_drop_in_overlap_mm3"] < EPS,
            "wall_at_pin": g["least_wall_at_pin_bore_mm"] >= route.MIN_WALL - 0.02,
            "outside_and_dorsal_unchanged": (
                g["same_body_volume_error_mm3"] < 0.01 and g["new_cuts_reach"]["sideways_mm"] < 1.71
                and g["new_cuts_reach"]["above_pin_axis_mm"] < 0 and g["meshes_apart_outside_the_cuts_mm"] < 0.1
                and g["size_change_mm"] < 0.02),
            "fist_before_jaw_pinch": r["jaw_deg"][n]["after"] > r["jaw_deg"][n]["fist_target"],
        }
    return {n: {k: bool(v) for k, v in x.items()} for n, x in fine.items()}


STAGES = {"leverage": leverage, "line": contact, "rigid": rigid}
PARTIAL = Path(tempfile.gettempdir()) / "bottle_distals"


def stamp():
    """Partial results count only for the code and meshes they came from."""
    files = [*sorted(route.HERE.glob("*.py")), *sorted((route.HERE / "stl").glob("*.stl"))]
    return hashlib.sha256(b"".join(f.read_bytes() for f in files)).hexdigest()


def run(job):
    stage, n = job
    t = time.time()
    write(PARTIAL / f"{stage}_{n}.json", {"stamp": stamp(), "row": STAGES[stage](n)[1]})
    print(stage, n, round(time.time() - t, 1), "s", flush=True)


def join():
    use_cache()
    r = {}
    for k in STAGES:
        r[k] = {}
        for n in route.FINGERS:
            part = json.loads((PARTIAL / f"{k}_{n}.json").read_text())
            if part["stamp"] != stamp():
                sys.exit(f"{k} {n} was checked on other files. Run it again.")
            r[k][n] = part["row"]
    r["geometry"] = {n: compare(n) for n in route.FINGERS}
    r["jaw_deg"] = {n: jaw(n) for n in route.FINGERS}
    r["checks"] = verdict(r)
    ok = all(all(v.values()) for v in r["checks"].values())
    ratio = {n: r["leverage"][n]["poses"]["bottle"]["dip_ratio"] for n in route.FINGERS}
    write(route.HERE / "travel.json", {
        "scope": "Frictionless taut line, nominal geometry. Positive pull shortens the line. Arms are torque per newton, [side, MCP, PIP, DIP]. Lists of two are [before, after].",
        "target_dip_ratio": route.TARGET,
        "dip_ratio_at_bottle": ratio,
        "digits": r.pop("leverage")})
    write(route.HERE / "report.json", {
        "scope": "Nominal CAD only. No print, load, friction or grip was tested.",
        "all_checks_pass": ok, "target_dip_ratio": route.TARGET, "dip_ratio_at_bottle": ratio,
        "stl_sha256_16": hashes(),
        "tunnel": {"diameter_mm": route.BORE_D, "axis_below_pin_mm": route.LINE_Z, "lip_radius_mm": route.RHO,
                   "groove_floor_radius_mm": round(route.FLOOR, 3), "drawn_wall_to_pin_bore_mm": round(route.PIN_WALL, 3)},
        **r})
    print("DIP arm at the bottle, after / before", ratio)
    for n, x in r["checks"].items():
        print(n, "failed:", [k for k, v in x.items() if not v], r["geometry"][n], r["jaw_deg"][n]["after"])
    if not ok:
        sys.exit("CHECK FAILED")


def main():
    use_cache()
    names = [a for a in sys.argv[1:] if a in STAGES]
    if "--join" not in sys.argv:
        solids.cached_meshes(list(solids.step_parts()), jobs=2)
        jobs = [(k, n) for k in names or STAGES for n in route.FINGERS]
        with ProcessPoolExecutor(2) as pool:
            list(pool.map(run, jobs))
    if not names:
        join()


if __name__ == "__main__":
    main()
