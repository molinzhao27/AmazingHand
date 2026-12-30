"""Clearance, access, length and gravity checks for the joined bench. Writes report.json, exit code 1 on a failure.

    python check_fit.py        under a minute, three processes

Uses the real rack, equalizer, wrist, stand and hand solids. CAD and calculation only.
"""

import json
from concurrent.futures import ProcessPoolExecutor
from itertools import combinations

import numpy as np

import fit as f
import static
from hardware.bench import check_bench as cb

b, V = f.b, f.V
REPORT = {}
TINY = 1e-3
ROOM = 25 + b.HEAD_H + 16  # an M3x25 taken out whole, then a short 2 mm hex key, as in ../wrist


def record(name, ok, **values):
    REPORT[name] = {"pass": bool(ok), **json.loads(json.dumps(values, default=float))}
    print("ok  " if ok else "FAIL", name, REPORT[name], flush=True)


def bounds(s):
    q = s.BoundingBox()
    return np.array([[q.xmin, q.ymin, q.zmin], [q.xmax, q.ymax, q.zmax]])


def overlaps(first, second, same=False):
    """{a/b: mm3} between two groups of solids, or inside one group."""
    ab, bb = {n: bounds(s) for n, s in first.items()}, {n: bounds(s) for n, s in second.items()}
    pairs = combinations(first, 2) if same else ((m, n) for m in first for n in second)
    out = {}
    for m, n in pairs:
        if (np.minimum(ab[m][1], bb[n][1]) - np.maximum(ab[m][0], bb[n][0]) > 1e-6).all():
            v = first[m].intersect(second[n]).Volume()
            if v > TINY:
                out[f"{m}/{n}"] = round(v, 4)
    return out


def printed():
    """Printed wrist and stand parts. The breakouts are left out: the rack takes their place."""
    made, _ = f.wp.build(f.C)
    out = {n: s for n, s in made.items() if not n.startswith("breakout")}
    return out | {"sheath_adapter": b.adapter(), "cap_little": b.cap(), "cap_thumb": b.turned(b.cap(), 180), "stand_base": b.base()}


def rack_fit(state):
    # With the sled moved only the sled and its load can touch something new
    wood, rack, stand = f.wood(), f.rack_solids(state, moving_only=state > 0), printed()
    pipes = {n: f.tube_solid(n, last=-0.01 if n in f.wp.wrist_names(f.C) else None) for n in f.C["lines"]}
    bad = overlaps(rack, wood) | overlaps(rack, stand)
    hits = overlaps(pipes, rack)
    # The lid fingers of an equalizer press on their own tubes by 0.05 mm by design.
    own = {k: v for k, v in hits.items() if k.endswith("_lid") and v < 0.5}
    bad |= {k: v for k, v in hits.items() if k not in own}
    top = max(bounds(s)[1, 2] for s in rack.values()) - f.DESK
    record(f"rack_on_the_bench_sled_{state:g}", not bad, overlap_mm3=bad, solids=len(rack), lid_finger_press_mm3=max(own.values(), default=0), rack_top_above_desk=round(float(top), 1))


def seats():
    """The tube must end on plastic: push it 1 mm too far and see how much area stops it."""
    rack, area, line = f.rack_solids(), {}, {}
    for n, p in f.PORTS.items():
        lane = p["lane"]
        own = rack[f"port_{lane}"] if p["seated_in"] == "rack" else rack[f"equalizer_{lane}_base"]
        x, z = f.wr.ends(f.C, n)[0]
        y = f.seat_y(n)
        area[n] = round(b.rod(2.0, x, z, y - 1, y - 0.1).intersect(own).Volume() / 0.9, 2)
        line[n] = cb.hit(b.rod(0.5, x, z, y - 9, f.face_y(n) + 5), [own])
    record("tube_ends_meet_real_stops", min(area.values()) > 1.4 and max(line.values()) < TINY, stop_area_mm2=area, pressure_mpa_at_12_n=round(12 / min(area.values()), 1))


def tube_job(name):
    """Taut line in one tube, as in ../wrist/check.py, with the real rack seats."""
    from hardware.sheaths import rod
    q = f.path(name)
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(q, axis=0), axis=1))]
    t = np.linspace(0, s[-1], round(s[-1] / 2.5) + 1)
    x = np.column_stack([np.interp(t, s, q[:, k]) for k in range(3)])
    at, window = f.wr.stations(f.C), name in f.wp.wrist_names(f.C)
    seat = (x[:, 1] <= f.face_y(name)) | (x[:, 1] >= (0 if window else b.REAR))
    held = [(at[k], f.C["combs"]["bore"]) for k in f.C["combs"]["at"]]
    held += [(f.WRIST["combs_y"]["wrist"], f.C["combs"]["wrist_bore"])] if window else []
    model = rod.Tube(x, seat, [(int(abs(x[:, 1] - a).argmin()), (d - 2.0) / 2) for a, d in held], 600.0)
    out = {}
    for T in (0.2, f.wr.LOAD[f.wr.kind(name)], 12.0):
        ok = model.solve(T)
        tube, _ = model.shape()
        r = np.r_[0, np.cumsum(np.linalg.norm(np.diff(tube, axis=0), axis=1))]
        fine = np.column_stack([np.interp(np.arange(0, r[-1], 0.25), r, tube[:, k]) for k in range(3)])
        out[T] = ok, fine
    return name, list(out.values())


def fixed_parts():
    wood, stand = f.wood(), printed()
    record("wood_and_printed_parts", not (bad := overlaps(wood, wood, True) | overlaps(wood, stand) | overlaps(stand, stand, True)), overlap_mm3=bad)
    # Blocks, boards and feet really touch
    down = lambda s, d=0.05: s.moved(f.cq.Location(V(0, 0, -d)))  # noqa: E731
    touch = {}
    for n, (x, y, w, l, z0, z1) in f.BLOCKS.items():
        under = "base" if n.startswith("C") else "sole" if n.startswith("B") else "desk"
        over = "deck" if n.startswith("C") else "base"
        if under != "desk":
            touch[f"{n}/{under}"] = down(wood[n]).intersect(wood[under]).Volume() / 0.05
        touch[f"{over}/{n}"] = down(wood[over]).intersect(wood[n]).Volume() / 0.05
    for n in ("comb_rear", "comb_middle", "comb_front"):
        touch[f"{n}/deck"] = down(stand[n]).intersect(wood["deck"]).Volume() / 0.05
    touch["stand_base/sole"] = down(stand["stand_base"]).intersect(wood["sole"]).Volume() / 0.05
    record("everything_rests_on_wood", min(touch.values()) > 300, contact_mm2={k: round(v) for k, v in touch.items()})

    pipes = {n: f.tube_solid(n, last=-0.01 if n in f.wp.wrist_names(f.C) else None) for n in f.C["lines"]}
    hits = overlaps(pipes, wood | stand)
    # Each cap flattens its own five tubes by 0.25 mm on purpose
    grip = {k: v for k, v in hits.items() if "/cap_" in k and v < 8.1}
    bad = {k: v for k, v in hits.items() if k not in grip}
    low = min(float(p.distance(wood[n])) for p in pipes.values() for n in ("base", "deck"))
    record("tubes_miss_wood_and_stand", not bad and len(grip) == 10 and low > 0.5, overlap_mm3=bad, tubes_held_by_caps=len(grip), to_boards_mm=round(low, 2))

    screws = {f"{i}_{r[0]}_{r[1]}": f.screw(r) for i, r in enumerate(f.SCREWS)}
    allowed = lambda i: {f.SCREWS[i][0], f.SCREWS[i][1]}  # noqa: E731
    bad = {k: v for k, v in overlaps(screws, wood | stand | pipes).items() if k.split("/")[1] not in allowed(int(k.split("_")[0]))}
    bad |= overlaps(screws, screws, True)
    bite = {"4x30 in a block": f.CSK["length"] - f.BOARD, "4x16 in the deck": f.PAN["length"] - f.wp.FOOT_T, "4x16 in the sole": f.PAN["length"] - b.BASE_T}
    # Each screw stays 6 mm inside its block, and its head stays inside the board
    side = min(min(w / 2 - abs(r[2] - x), l / 2 - abs(r[3] - y)) for r in f.SCREWS if r[1] in f.BLOCKS for x, y, w, l, *_ in [f.BLOCKS[r[1]]])
    record("wood_screws", not bad and side >= 8 and all(5 < v < 60 for v in bite.values()) and bite["4x16 in the deck"] <= f.BOARD - 0.4 and bite["4x16 in the sole"] <= f.BOARD - 0.4,
           overlap_mm3=bad, bite_mm=bite, screw_to_block_side_mm=round(side, 1), count_4x30=sum(r[6] == "csk" for r in f.SCREWS), count_4x16=sum(r[6] == "pan" for r in f.SCREWS))

    # Straight driver from above for all that must come off with the bench standing
    tools = {f"{i}_{r[0]}": f.zcyl(r[2], r[3], r[4] + (3.01 if r[6] == "pan" else 0.01), r[4] + 150, 7 if r[6] == "csk" else 5)
             for i, r in enumerate(f.SCREWS) if r[5] < 0 and r[0] in ("deck", "stand_base") or r[0].startswith("comb")}
    hit = overlaps(tools, wood | stand | pipes)
    record("deck_combs_and_stand_come_off_from_above", not hit, screws=len(tools), blocked=hit)

    # Rack screws and the pin stay open below the raised base
    under = [q for n, q in f.BLOCKS.items() if not n.startswith("C")]
    near = {}
    for use, x, y, d in f.rk.base_holes():
        r = d / 2 if d > 5 else f.rk.CBORE[0] / 2
        k = "pin" if d > 5 else "rack screws"
        near[k] = min(near.get(k, 99), min(side_gap(x + f.SHIFT[0], y + f.SHIFT[1], q) for q in under) - r)
    web = min(np.hypot(p[2] - q[2], p[3] - q[3]) - (p[4] + q[4]) / 2 for p, q in combinations([h for h in f.holes() if h[0] == "base"], 2))
    record("rack_screws_open_from_below", min(near.values()) > 3 and web > 6, to_nearest_block_mm={k: round(float(v), 1) for k, v in near.items()},
           height_below_base_mm=f.AXIS - f.rk.LINE_Z, least_wood_between_holes_mm=round(float(web), 1))

    room = {}
    seat = b.REAR - b.UP_T + b.SINK
    for label, (x, z), y in (("palm", b.PALM_BOLT, -b.WEB), ("stand", (b.STAND_BOLT,) * 2, seat)):
        for zz in (-z, z):
            back = -b.REAR + b.UP_T + f.wp.WRIST_T
            stop = []
            for s in (-1, 1):
                way = b.rod(b.HEAD_D, s * x, zz, -back - 0.1, -330)
                stop += [way.intersect(o).BoundingBox().ymax for o in (*wood.values(), *stand.values(), *pipes.values()) if cb.hit(way, [o]) > TINY]
            room[f"{label}_z{zz:+g}"] = round(-back - max(stop)) if stop else "open"
    nut = b.rod(12, 20, -b.AXIS_H + b.BASE_BOLT[1], b.REAR - b.UP_T - 5.3, f.FRONT)
    record("hand_comes_off", all(v == "open" or v >= ROOM for v in room.values()) and cb.hit(nut, wood.values()) < TINY, room_behind_mm=room, needed_mm=round(ROOM, 1),
           base_nut_room_mm=round(b.REAR - b.UP_T - 5.2 - f.FRONT, 1))
    over = {n: bounds(s) for n, s in (wood | {k: v for k, v in stand.items() if k.startswith("comb")}).items()}
    behind = {n: q for n, q in over.items() if q[1, 1] > b.REAR and q[1, 2] > f.STAND_FLOOR + TINY}
    record("lift_path_open", not behind, wood_or_combs_beside_the_hand=list(behind))


def side_gap(x, y, q):
    """Distance from a point to the edge of a block in plan, negative inside."""
    return max(abs(x - q[0]) - q[2] / 2, abs(y - q[1]) - q[3] / 2)


def clamps():
    pads = {f"clamp_{i}": f.zcyl(x, y, f.BASE_TOP + 0.01, f.BASE_TOP + 45, 20) for i, (x, y) in enumerate(f.CLAMPS)}
    hit = overlaps(pads, f.rack_solids() | {k + "_slack": s for k, s in f.rack_solids(f.rk.SLACK, moving_only=True).items()} | printed())
    on = all(any(side_gap(x, y, q) < -5 for n, q in f.BLOCKS.items() if n.startswith("A")) for x, y in f.CLAMPS)
    record("clamps", not hit and on, blocked=hit, opening_needed_mm=f"{f.BASE_TOP - f.DESK:g} plus the desk top", pads_over_blocks=on)


def hand_room():
    """Revised hand from ../kit in every saved pose, above the stand and the boards."""
    from hardware.frames import Kinematics
    from hardware.grip.kit import assembly as kit
    parts, h, low, tip = kit.make(), Kinematics(), {}, 0
    for pose, q in kit.POSES.items():
        T = kit.transforms(h, q, False)
        v = np.vstack([m.vertices @ T[k][:3, :3].T + T[k][:3, 3] for _, k, m in parts.values()])
        low[pose], tip = round(float(v[:, 2].min() + b.AXIS_H), 1), max(tip, float(v[:, 1].max()))
        assert v[:, 1].min() > -0.5
    c, r = np.array(f.TARGET["center_mm"]), f.TARGET["diameter_mm"] / 2
    ends = [c + s * f.DOWN for s in (-static.BOTTLE["above"], static.BOTTLE["below"])]
    drop = r * np.sqrt(1 - f.DOWN[2] ** 2)
    record("hand_and_bottle_above_the_stand", min(low.values()) > 20, room_above_stand_base_mm=low, bottle_gauge_above_stand_base_mm=round(float(min(e[2] for e in ends) - drop + b.AXIS_H), 1))
    x = max(abs(f.BOARDS["base"][0]), max(np.abs(bounds(s)[:, 0]).max() for s in f.rack_solids().values()))
    y0 = min(f.BOARDS["base"][2], min(bounds(s)[0, 1] for s in f.rack_solids().values()))
    REPORT["desk_envelope_mm"] = {"across": round(2 * float(x), 1), "along_wood_and_stand": round(float(f.BOARDS["sole"][3] - y0), 1), "along_with_straight_fingers": round(float(tip - y0), 1),
                                  "floor_contact": "four A blocks and the sole"}
    print("     ", REPORT["desk_envelope_mm"])
    return parts, h, kit


def fixture(parts, h, kit):
    """Collisions and balance of the separate gravity fixture."""
    import trimesh as tm
    from hardware.grip.knuckles.hand import manifold

    def mesh(s):
        v, t = s.tessellate(0.05, 0.2)
        m = tm.Trimesh([p.toTuple() for p in v], t)
        return m

    T, W = kit.transforms(h, kit.POSES["bottle"], False), static.world()
    hand = {n: m.copy().apply_transform(W @ T[k]) for n, (g, k, m) in parts.items() if g not in kit.FLEXIBLE}
    rig = static.solids()
    rig["sheath_adapter"] = static.placed(b.adapter(), 90)
    rig |= {f"cap_{t}": static.placed(b.turned(b.cap(), t), 90) for t in (0, 180)}
    bad = overlaps({"bottle": rig["bottle"]}, {n: s for n, s in rig.items() if n != "bottle"})
    support = {n: s for n, s in rig.items() if n.startswith(("shelf", "leg"))}
    bad |= overlaps(support, {n: s for n, s in rig.items() if n not in support and n != "bottle"})
    solid = {n: manifold(mesh(s)) for n, s in rig.items()}
    for n, m in hand.items():
        q = manifold(m)
        for k, s in solid.items():
            v = (q ^ s).volume()
            if v > 0.05 and not (n.startswith("palm") and k == "sheath_adapter"):
                bad[f"{n}/{k}"] = round(v, 3)
    shelf = bounds(rig["shelf"])
    over = [m.vertices[(np.abs(m.vertices[:, 0]) < shelf[1, 0]) & (m.vertices[:, 1] > shelf[0, 1]) & (m.vertices[:, 1] < shelf[1, 1]), 2].min(initial=1e9) for m in hand.values()]
    # Balance without clamps: bottle fully on the hand, printed parts solid, boards at 0.6 g/cm3
    rho = lambda n: 0.6 if n.startswith(("sole", "wedge")) else b.PETG  # noqa: E731
    mass = [(s.Volume() / 1000 * rho(n), np.array(s.Center().toTuple())) for n, s in rig.items() if n not in support and n != "bottle"]
    dense = {"steel": 7.85, "pin": 7.85}
    mass += [(m.volume / 1000 * dense.get(parts[n][0], b.PETG), m.center_mass) for n, m in hand.items()]
    mass.append((2 * f.TARGET["filled_mass_g"], static.bottle_points()[1]))
    total = sum(m for m, _ in mass)
    cg = sum(m * c for m, c in mass) / total
    lean = f.off_target(90, static.TILT)
    record("gravity_fixture", not bad and lean < 1 and 20 < cg[1] < static.WEDGE_L - 20 and abs(cg[0]) < 80 and min(over) - shelf[1, 2] > 5,
           overlap_mm3=bad, gravity_off_axis_deg=round(lean, 2), hand_above_shelf_mm=round(float(min(over) - shelf[1, 2]), 1),
           balance_with_twice_the_bottle={"from_rear_edge_mm": round(float(cg[1]), 1), "to_front_edge_mm": round(static.WEDGE_L - float(cg[1]), 1), "sideways_mm": round(float(cg[0]), 1)}, **static.summary())


def tables():
    t = f.tubes()
    same = all(v["wrap_deg"] == float(f.OLD[n]["wrap_deg"]) and v["min_radius_mm"] == float(f.OLD[n]["min_radius_mm"]) for n, v in t.items())
    drift = {n: v["change_mm"] for n, v in t.items()}
    drawn = max(abs(f.tube_solid(n).Volume() / (np.pi * v["tube_mm"]) - 1) for n, v in t.items())
    record("bends_and_lengths", same and max(drift.values()) <= 0.005 and min(drift.values()) >= -0.51 and drawn < 1e-3, bends_unchanged=same, change_mm=drift,
           total_tube_mm=round(sum(v["tube_mm"] for v in t.values())), straight_after_face_mm=sorted({v["straight_after_face"] for v in t.values()}))
    faces = [f.face_y(n) for n in f.PORTS], [f.seat_y(n) for n in f.PORTS]
    record("port_planes", np.isclose(max(faces[0]) - min(faces[0]), 2.5) and np.isclose(max(faces[1]) - min(faces[1]), 0.5), face_step_mm=max(faces[0]) - min(faces[0]), tube_end_step_mm=max(faces[1]) - min(faces[1]))
    record("equalizer_snapshot_is_current", all(f.rk.EQ[k] == f.EQ[k] for k in ("body_mm", "ports", "screws_M3_through")))
    z = f.BASE_TOP + f.rk.LINE_Z
    record("line_height", abs(z) < 1e-9 and abs(sum((f.AXIS, f.BOARD)) + f.DESK) < 1e-9, drum_line_minus_hand_axis_mm=z, before_blocks_mm=f.rk.LINE_Z - f.AXIS)
    slip = {}
    for d in (-2.0, -1.0, 1.0, 2.0):
        k = f.wr.changed(f.C, **{"rack.line_below_hand_axis": d})
        slip[f"{-d:+g} mm"] = round(max(v["wrap_deg"] - t[n]["wrap_deg"] for n, v in f.wr.table(k).items()), 2)
    record("height_error_is_harmless", max(slip.values()) < 3, most_added_bend_deg_if_the_rack_is_off_by=slip)
    bow = {k: f.insertion_bow(d) for k, d in (("equalizer", 8.0), ("rack_port", 10.0))}
    record("tubes_can_be_fitted_in_place", min(v["least_radius_mm"] for v in bow.values()) > 40, bow=bow)
    # Cutting plan: base along a 610 x 914 sheet, the rest in the strip beside it. 3 mm per saw cut
    size = {n: (q[1] - q[0], q[3] - q[2]) for n, q in f.BOARDS.items()}
    strip, run = 610 - size["base"][0] - 3, size["sole"][1] + size["deck"][0] + 3
    stud = sum(z1 - z0 + 3 for *_, z0, z1 in f.BLOCKS.values())
    record("wood_fits_common_stock", size["base"][1] <= 914 and strip >= max(size["sole"][0], size["deck"][1]) and run <= 914, sheet_mm=[610, 914],
           strip_beside_base_mm=strip, strip_length_used_mm=round(run, 1), stud_38x89_length_mm=round(stud))
    g = f.gravity()
    record("flat_bench_does_not_load_the_bottle_axis", g["flat_bench"]["off_target_deg"] > 80, **g)


def tube_shapes(shapes):
    for i, label in enumerate(("slack", "working_pull", "all_at_12_n")):
        q = {n: v[i][1] for n, v in shapes.items()}
        near = f.wr.gaps(f.C, q)[0]
        low = min(float(p[(p[:, 1] < f.FRONT) & (p[:, 1] > f.BOARDS["deck"][2])][:, 2].min()) for p in q.values()) - 1 - f.DECK_TOP
        record(f"tube_model_{label}", all(v[i][0] for v in shapes.values()) and near[0] > 0.3 and low > 0, closest=near, to_deck_mm=round(low, 2))


def group(job):
    """Groups share nothing, so three run side by side."""
    REPORT.clear()
    {"rack": lambda: rack_fit(0.0), "slack": lambda: rack_fit(f.rk.SLACK), "seats": seats, "tables": tables, "parts": fixed_parts, "clamps": clamps,
     "hand": lambda: fixture(*hand_room())}[job]()
    return dict(REPORT)


def main():
    with ProcessPoolExecutor(3) as pool:
        groups = [pool.submit(group, g) for g in ("parts", "rack", "hand", "slack", "clamps", "seats", "tables")]
        runs = [pool.submit(tube_job, n) for n in f.C["lines"]]
        done = [g.result(timeout=600) for g in groups]
        shapes = dict(j.result(timeout=600) for j in runs)
    REPORT.clear()
    for r in done:
        REPORT.update(r)
    tube_shapes(shapes)
    failed = [n for n, v in REPORT.items() if v.get("pass") is False]
    REPORT["all_pass"] = not failed
    (f.HERE / "report.json").write_text(f.tidy(REPORT))
    print("FAILED: " + ", ".join(failed) if failed else "all checks passed")
    return bool(failed)


if __name__ == "__main__":
    raise SystemExit(main())
