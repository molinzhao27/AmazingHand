"""Does the trial move, clear its lines and match the hand?  CAD only, about 30 s on three processes, writes report.json

    python -m hardware.grip.first_print.check
"""

import json
from concurrent.futures import ProcessPoolExecutor

import numpy as np
import trimesh as tm

from hardware.assist.geometry import Assist
from hardware.bridge import closest
from hardware.check import Interference
from hardware.frames import Kinematics, write
from hardware.grip.distal import route
from hardware.grip.kit import assembly as kit
from hardware.grip.knuckles.hand import driver, manifold
from hardware.knuckles import module as km
from hardware.trials import trials as t

from . import build as b

LINE_R = 0.25
STEPS = 8


def trial_parts(seated):
    """The index alone, with the palm swapped for the foot. Read back from the print files."""
    info = json.loads((b.HERE / "manifest.json").read_text())["parts"]
    placed = lambda n: tm.load_mesh(b.HERE / info[n]["stl"]).apply_transform(np.array(info[n]["print_to_hand"]))
    out = []
    for name, group, bone, m in kit.rigid_items(kit.make(seated)):
        if name == "palm_10":
            out.append((name, group, bone, placed("index_foot")))
        elif name in b.LINKS_USED:
            out.append((name, group, bone, placed(name)))
        elif name.startswith("index_"):
            out.append((name, group, bone, m))
    return out


def motion(locked):
    """No solid may enter another along the hand's own index motions."""
    hand, test = Kinematics(), Interference(trial_parts(locked))
    for key, pose in kit.trajectory(STEPS, locked):
        test.place(kit.transforms(hand, pose, locked))
        test.rigid(key, False)
    if locked:  # the hand's locked run ends at the bottle; a hand pull goes to the fist
        a, z = kit.POSES["straight"], kit.POSES["fist"]
        for i in range(STEPS * 2 + 1):
            f = i / STEPS / 2
            pose = {n: a[n] * (1 - f) + z[n] * f for n in a}
            pose = {n: np.r_[0.0, q[1:]] if n != "thumb" else q for n, q in pose.items()}
            test.place(kit.transforms(hand, pose, True))
            test.rigid(f"straight_fist_{i:02d}", False)
    return {"parts": test.names, "poses": test.count["poses"], "solid_pairs_cut": test.count["rigid_booleans"], "overlaps_mm3": test.errors}


def same_as_hand():
    """The knuckle, base and links on the plate are the integrated hand's own."""
    parts, info = kit.make(True), json.loads((b.HERE / "manifest.json").read_text())["parts"]
    placed = {n: manifold(tm.load_mesh(b.HERE / p["stl"]).apply_transform(np.array(p["print_to_hand"]))) for n, p in info.items()}
    away = lambda x, y: round((x - y).volume() + (y - x).volume(), 3)
    out = {n: away(placed[n], manifold(parts[n][2])) for n in b.LINKS_USED}
    above = b.block((-80, 20), (t.CUT + t.COLLAR + 0.02, 120), (-40, 40))
    out["index_foot above the foot"] = away(placed["index_foot"] ^ above, b.knuckle(parts["palm_10"][2]) ^ above)
    keep = b.block((-20, 20), (-20, b.COUPON_Y), (-20, 20)).transform(b.link_frame(Assist())[:3])
    out["lip_coupon"] = away(placed["lip_coupon"], manifold(parts["index_proximal"][2]) ^ keep)
    out["palm knuckle cut into"] = round((b.knuckle(parts["palm_10"][2]) - placed["index_foot"]).volume(), 3)
    return out


def lines_and_tools():
    info = json.loads((b.HERE / "manifest.json").read_text())["parts"]["index_foot"]
    m = tm.load_mesh(b.HERE / info["stl"]).apply_transform(np.array(info["print_to_hand"]))
    solid, a = manifold(m), Assist()
    runs = b.lines(assist=a)
    air = {}
    for name, (p, q) in runs.items():
        d = (q - p) / np.linalg.norm(q - p)
        lo = p + d * ((t.CUT - t.FOOT_T - 8 - p[1]) / d[1])
        pts = np.linspace(lo, q, 400)
        if name == "assist":  # beyond this it leans on the rounded eyelet, exactly as in the palm
            pts = pts[pts[:, 1] < t.CUT + t.COLLAR + 6]
        _, dist, _ = tm.proximity.closest_point(m, pts)
        inside = m.contains(pts).any()
        air[name] = round(float(dist.min()) - (0.5 if name == "return" else LINE_R), 2) if not inside else -1.0
    names = list(runs)
    gaps = {f"{x} to {y}": round(float(closest(*runs[x], *runs[y])), 2) for i, x in enumerate(names) for y in names[i + 1:]}
    desk = {n: round(float(t.EDGE_Z - (p + (q - p) * (t.CUT - t.FOOT_T - p[1]) / (q - p)[1])[2]), 2) for n, (p, q) in runs.items()}
    # Straight ways in for the spread pin, its play screw and the 1.5 mm key of the lock.
    from palm import rod
    g, F = km.Geometry("index", km.dimensions()["index"]), a.h.specs["index"].frame
    at = lambda u, v, z: F[:3, :3] @ [g.s * u, v - g.P, z] + F[:3, 3]
    hit = lambda s: round((s ^ solid).volume(), 4)
    tools = {"spread_pin": hit(b.solid_of(rod(at(0, 0, g.z2), at(0, 0, 40), 1.9))),
             "play_screw_key": hit(b.solid_of(rod(at(0, km.PLAY_V, g.top(km.PLAY_V) + 0.4), at(0, km.PLAY_V, 40), 2.0))),
             "lock_key": hit(driver("index", 1.0, 40, None))}
    return {"line_surface_to_foot_mm": air, "between_line_centres_mm": gaps, "hole_past_desk_edge_mm": desk, "tool_path_overlap_mm3": tools}


def pulls():
    """Line drawn in from straight, and lever arms, for the taut rounded path. No stretch or friction."""
    a, out = Assist(), {}
    names = {"straight": "straight", "rest": "rest", "bottle": "bottle", "fist": "fist"}
    q0 = kit.POSES["straight"]
    main0, assist0 = route.evaluate("index", q0["index"])[0], a.state(q0)["index_assist"]["length_mm"]
    for label, key in names.items():
        pose = kit.POSES[key]
        long, arms, _ = route.evaluate("index", pose["index"])
        s = a.state(pose)["index_assist"]
        out[label] = {"angles_deg": pose["index"].round(1), "main_pull_mm": round(main0 - long, 2), "assist_pull_mm": round(assist0 - s["length_mm"], 2),
                      "main_arms_mm": {"MCP": round(arms[1], 2), "PIP": round(arms[2], 2), "DIP": round(arms[3], 2)},
                      "assist_arm_mm": round(s["mcp_arm_mm"], 2)}
    return out


def main():
    with ProcessPoolExecutor(3) as pool:
        jobs = {"same_solid_difference_mm3": pool.submit(same_as_hand), "motion_free": pool.submit(motion, False),
                "motion_locked": pool.submit(motion, True), "lines": pool.submit(lines_and_tools), "pull_from_straight": pool.submit(pulls)}
        r = {k: j.result() for k, j in jobs.items()}
    L = r["lines"]
    checks = {
        "same_parts_as_the_hand": max(r["same_solid_difference_mm3"].values()) < 0.1,
        "no_overlap_free": not r["motion_free"]["overlaps_mm3"],
        "no_overlap_locked": not r["motion_locked"]["overlaps_mm3"],
        "lines_clear_the_foot": min(L["line_surface_to_foot_mm"].values()) > 0.2,
        "lines_apart": min(L["between_line_centres_mm"].values()) > 1.5,
        "holes_hang_past_the_desk": min(L["hole_past_desk_edge_mm"].values()) > 2.0,
        "tools_reach": max(L["tool_path_overlap_mm3"].values()) < 0.01,
    }
    write(b.HERE / "report.json", {"status": "CAD only. Nothing printed, threaded or pulled.", "all_checks_pass": all(checks.values()),
                                   "checks": checks, **r, "stl_sha256_16": {n: p["sha256_16"] for n, p in json.loads((b.HERE / "manifest.json").read_text())["parts"].items()}})
    for k, v in r.items():
        print(k, json.dumps(v, default=lambda x: x.tolist() if hasattr(x, "tolist") else str(x)))
    print(checks)
    if not all(checks.values()):
        raise SystemExit("CHECK FAILED")


if __name__ == "__main__":
    main()
