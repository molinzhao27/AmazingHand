"""Checks the catch against the real hand meshes and stand, writes report.json. About 15 s, four processes."""

import json
from concurrent.futures import ProcessPoolExecutor

import catch as c
import motion as m
import numpy as np
import trimesh as tm

f, s = c.f, c.s
import check_fit as cf  # noqa: E402  ../bench_fit, after its path is set
from hardware.frames import Kinematics  # noqa: E402
from hardware.grip.kit import assembly as kit  # noqa: E402

REPORT = {}


def record(name, ok, **data):
    REPORT[name] = {"pass": bool(ok), **data}
    print("ok  " if ok else "FAIL", name, data)


class Hand:
    """Dense points on every part of the hand, in the world frame. hard leaves the foam out."""

    def __init__(self, n=4000, hard=False):
        self.k, self.w, self.p = Kinematics(), s.world(), {}
        for name, (kind, bone, mesh) in kit.make().items():
            if kind != "steel" and not (hard and kind in kit.FLEXIBLE):
                self.p.setdefault(bone, []).append(np.vstack([mesh.vertices, tm.sample.sample_surface(mesh, n, seed=1)[0]]))
        self.p = {b: np.vstack(v) for b, v in self.p.items()}

    def __call__(self, pose, thumb=None):
        q = {k: np.asarray(v, float) for k, v in (kit.POSES[pose] if isinstance(pose, str) else pose).items()}
        if thumb is not None:
            q["thumb"] = np.asarray(thumb, float)
        T = kit.transforms(self.k, q, False)
        return np.vstack([p @ (self.w @ T[b])[:3, :3].T + (self.w @ T[b])[:3, 3] for b, p in self.p.items()])


def blend(a, b, t):
    return {k: (1 - t) * np.asarray(a[k], float) + t * np.asarray(b[k], float) for k in a}


def boxes(parts):
    """Bounding boxes."""
    out = {}
    for n, q in parts.items():
        b = q.BoundingBox()
        out[n] = (np.array([b.xmin, b.ymin, b.zmin]), np.array([b.xmax, b.ymax, b.zmax]))
    return out


def room(points, box):
    lo, hi = box
    return float(np.linalg.norm(np.maximum(np.maximum(lo - points, points - hi), 0), axis=1).min())


def hand_clear(hand, parts=None):
    """Room between the hand and every fixture part, held bottle to open hand, thumb moving first, last or together."""
    b = boxes(parts or c.solids())
    B, least = kit.POSES["bottle"], {}
    for goal in ("rest", "straight", "spread", "clear"):
        for a in np.linspace(0, 1, 6):
            for t in (0, 0.5, 1):
                q = blend(B, kit.POSES[goal], a)
                v = hand(q, (1 - t) * np.asarray(B["thumb"]) + t * np.asarray(kit.POSES[goal]["thumb"]))
                for n, x in b.items():
                    least[n] = min(least.get(n, 1e9), room(v, x))
    near = min(least, key=least.get)
    record("hand_clear_of_catch", least[near] > 5, closest=near, mm=round(least[near], 1),
           others_mm={n: round(v, 1) for n, v in sorted(least.items(), key=lambda q: q[1])[1:4]})
    v = np.vstack([hand(q) for q in ("curl", "fist", "folded")])
    near = min(b, key=lambda n: room(v, b[n]))
    record("empty_hand_closing", room(v, b[near]) > 0.5, closest=near, mm=round(room(v, b[near]), 1), note="lines pulled with no bottle in the hand")


def path_room(v, d, heading=90.0, reach=150.0):
    """Least distance from the hand to the axis of a bottle of diameter d drawn straight out, its palm side staying put."""
    ctr = np.array([-(d - 65) / 2, 0]) + c.AXIS
    v = v[(v[:, 2] > c.SHELF_Z + c.FLAT) & (v[:, 2] < 400)][:, :2] - ctr
    a = np.radians(heading)
    u = np.array([np.cos(a), np.sin(a)])
    return float(np.linalg.norm(v - np.clip(v @ u, 0, reach)[:, None] * u, axis=1).min())


def loading(hand, hard):
    """Room for a bottle lowered straight down, by thumb angle. The way out to the front is listed for comparison."""
    down = {o: [round(path_room(q("rest", (o, 4, 15)), 65, reach=0) - 32.5, 1) for q in (hand, hard)] for o in (0, 24, 30, 33, 36)}
    front = {n: round(path_room(hand(p, (36, 0, 0)), 65) - 32.5, 1) for n, p in (("fingers straight", "straight"), ("fingers relaxed", "rest"))}
    record("bottle_path_open", down[36][1] > 1.5 and down[36][0] > -0.5 and down[33][0] < 0, room_with_foam_and_to_hard_parts_mm_by_thumb_deg=down, straight_out_to_the_front_mm=front)
    size = {d: round(path_room(hard("rest", (36, 4, 15)), d, reach=0) - d / 2, 1) for d in (60, 63, 65, 67, 70)}
    record("diameters_that_go_in", size[65] > 1, room_to_hard_parts_mm=size)
    deep = -down[0][0]
    record("slack_thumb_pushes_the_bottle", deep > 5, thumb_inside_bottle_mm=deep, note="so the bottle must leave, or stay guarded, before the thumb is let go")


def solids_clear():
    rig = {n: q for n, q in s.solids().items() if n not in ("bottle", "shelf", "leg_left", "leg_right")}
    rig |= {"adapter": s.placed(f.b.adapter(), 90), "cap_a": s.placed(f.b.cap(), 90), "cap_b": s.placed(f.b.turned(f.b.cap(), 180), 90)}
    bad = {}
    for height in c.HEIGHTS:
        for raised in (True, False):
            q = c.solids(raised, height=height)
            q["bottle"] = c.bottle(raised, height=height)
            bad |= cf.overlaps(q, rig)
            for n in ("bottle", "plate", "ladder", "fence_front", "collar"):
                bad |= cf.overlaps({n: q[n]}, {k: v for k, v in q.items() if k != n})
    record("no_overlap", not bad, overlap_mm3=bad)
    hit, move = {}, lambda q, z: q.moved(c.cq.Location(c.cq.Vector(0, 0, z)))  # noqa: E731
    for raised in (True, False):
        q = c.solids(raised, collar=False)
        for z in range(0, 200, 10):
            hit |= cf.overlaps({f"bottle_{z}": move(c.bottle(raised), z + 0.2)}, q)
    top = c.bottle(True)
    over = cf.overlaps({f"collar_{z}": move(c.solids()["collar"], z) for z in range(0, 40, 5)}, {"bottle": top})
    record("loads_from_above", not hit and not over, bottle_overlap_mm3=hit, collar_over_cap_overlap_mm3=over)


def plate():
    lift = np.array([c.lift(p) for p in np.arange(0, c.TRAVEL + 0.1, 0.5)])
    level = float(np.ptp(lift, axis=1).max())
    step = float(-np.diff(lift[:, 0]).min())
    play = c.inside() - c.plate_half()
    record("plate_lowers_level", lift[0].min() == 3.0 and lift[-1].max() == 0 and level < 1e-9 and step <= 0.31 and np.diff(lift[:, 0]).max() <= 0,
           drop_mm=round(float(lift[0, 0]), 2), largest_step_mm=round(step, 2), pull_mm=c.TRAVEL)
    furthest = c.LOW + max(b[0] for b in m.BASES.values())
    record("no_foot_leaves_the_plate", play < 1.5 and furthest < c.plate_half() and furthest < c.pucks()[-1][0] + c.PUCK[0] / 2, foot_reaches_mm=round(furthest, 1), plate_to_mm=c.plate_half())
    a, b = c.solids(True)["plate"].BoundingBox().zmax, c.solids(False)["plate"].BoundingBox().zmax
    record("real_catch_is_3_mm", abs(a - b - 3) < 1e-6 and abs(b - s.shelf_top()) < 1e-6, drop_mm=round(a - b, 3), same_height_as_static_py=True)


def movement():
    corner = {n: round(float(m.worst(b, 2, 5)), 2) for n, b in m.BASES.items()}
    lean = {n: round(m.tilt_at_contact(b, 2), 1) for n, b in m.BASES.items()}
    record("limits_against_the_catch", max(corner.values()) < 0, space_left_at_2_mm_and_5_deg=corner, tilt_that_touches_after_2_mm_slip=lean,
           note="both limits together always touch the catch, so contact can never count as a hold")
    side = {h: c.clearances(h) for h in c.HEIGHTS}
    record("guards_stay_clear_within_limits", all(q["fence_mm"] > q["fence_used_mm"] + 1.5 and q["cap_mm"] > q["cap_used_mm"] + 1 and q["neck_ring_mm"] > q["neck_used_mm"] + 1 for q in side.values()), by_bottle_height=side)
    # Into a corner of the square fence
    record("lean_on_the_catch", max(q["most_lean_on_the_catch_deg"] for q in side.values()) < 12, deg={h: q["most_lean_on_the_catch_deg"] for h, q in side.items()})
    free = {n: m.free_standing(b) for n, b in m.BASES.items()}
    record("bare_shelf_would_not_do", min(q["energy_to_tip_mJ"] for q in free.values()) < m.MASS_G / 1000 * m.G * 3, by_base=free)
    off = np.radians(f.off_target(90, s.TILT))
    record("leftover_lean_of_the_hand", np.degrees(off) < 1, deg=round(float(np.degrees(off)), 2), across_a_58_mm_base_mm=round(58 * float(np.tan(off)), 2), shim_under_left_wedge_mm=round(162 * float(np.tan(off)), 1))


GROUPS = {"solids": lambda: solids_clear(), "sums": lambda: (plate(), movement()), "hand": lambda: hand_clear(Hand(1500)), "loading": lambda: loading(Hand(), Hand(hard=True))}


def group(name):
    """Groups share nothing, so they run side by side."""
    REPORT.clear()
    GROUPS[name]()
    return dict(REPORT)


def main():
    with ProcessPoolExecutor(len(GROUPS)) as pool:
        for part in [pool.submit(group, n) for n in GROUPS]:
            REPORT.update(part.result(timeout=300))
    failed = [n for n, v in REPORT.items() if not v["pass"]]
    REPORT["all_pass"] = not failed
    (c.HERE / "report.json").write_text(f.tidy(json.loads(json.dumps(REPORT, default=float))))
    print("FAILED: " + ", ".join(failed) if failed else "all checks passed")
    return bool(failed)


if __name__ == "__main__":
    raise SystemExit(main())
