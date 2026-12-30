"""Clearance, seats, release and balance of the upright line rig. Writes report.json, exit code 1 on a failure.

    python check_upright.py        about a minute, three processes. CAD and calculation only
"""

import importlib.util
import json
from concurrent.futures import ProcessPoolExecutor

import numpy as np

import pulls as P  # also puts ../bench_fit on the path
import upright as u
import check_fit as cf  # noqa: I001

b, f, st = u.b, u.f, u.st
REPORT = {}


def record(name, ok, **values):
    REPORT[name] = {"pass": bool(ok), **json.loads(json.dumps(values, default=float))}


def tubes():
    # the four middle tubes end inside the palm, which is not in this check
    return {f"tube_{n}": u.tube_solid(n) for n in u.LINES}


def fits(state):
    """Every solid against every other. state is how far the slide has run to the hand."""
    parts = u.moving(state)
    if not state:
        parts |= {"pin": u.pin()} | u.weights()
    still = u.stand() | u.fixed() | u.catch_frame()
    lines = tubes() | {f"line_{n}": u.line_solid(n, state) for n in u.LINES}
    bad = cf.overlaps(parts, still) | cf.overlaps(parts, parts, True)
    if not state:
        # static.py stands on the bed, so only new parts against old ones and each other
        new = u.fixed() | u.catch_frame()
        bad |= cf.overlaps(new, new, True) | cf.overlaps(new, u.stand()) | cf.overlaps({"pin": u.pin()}, lines)
    hits = cf.overlaps(lines, still | parts) | cf.overlaps(lines, lines, True)
    # a cap flattens its own tubes by 0.25 mm on purpose
    own = {k: v for k, v in hits.items() if "/cap_" in k and v < 8.1}
    # a line lies in the groove of its own wheel
    bad |= {k: v for k, v in hits.items() if k not in own and k != f"line_{k.split('/')[0][5:]}/wheel_{k.split('/')[0][5:]}"}
    bad = {k: v for k, v in bad.items() if not (k.startswith("pin/") and k.split("/")[1] in ("slide", "bed"))}
    record(f"no_overlap_slide_{state:g}", not bad and len(own) == 6, overlap_mm3=bad, solids=len(parts) + len(still) + len(lines), tubes_held_by_caps=len(own))


def seats():
    """Push each tube 1 mm too far and see how much wood stops it. Then the line must pass freely."""
    area, line, under = {}, {}, {}
    for n in u.LINES:
        p, d, _ = u.seat(n)
        own = u.block(n)
        q = u.world(p + d * (u.SEAT_DEEP + 0.1)), u.world(p + d * (u.SEAT_DEEP + 1.0))
        area[n] = round(f.wp.bore(*q, 2.0).intersect(own).Volume() / 0.9, 2)
        line[n] = f.wp.bore(u.world(p), u.world(p + d * u.TILE), 0.5).intersect(own).Volume()
        under[n] = u.BORE_UP[u.TILES[n]] - b.SEAT_D / 2 - (25 - u.PLY)
    worst = max(q["most_N"] / area[n] for s in P.report(P.load())["stages"] for n, q in s["lines"].items())
    record("tube_ends_meet_wood", min(area.values()) > 1.9 and max(line.values()) < 1e-3, stop_area_mm2=area, highest_pressure_MPa=round(worst, 1), pressure_at_8_N_MPa=round(8 / min(area.values()), 1),
           note="Plywood is only good for this if end grain faces the tube. Try one block first")
    record("block_screws_stay_below_the_hole", min(under.values()) > 2, wood_between_4x25_tip_and_hole_mm={n: round(v, 1) for n, v in under.items()})


def contact():
    down = lambda s, d=0.05: s.moved(u.cq.Location(u.V(0, 0, -d)))  # noqa: E731
    q, touch = u.fixed(), {}
    for n in ("left", "right"):
        touch[f"seat_board/post_{n}"] = down(q["seat_board"]).intersect(q[f"post_{n}"]).Volume() / 0.05
        touch[f"post_{n}/bed"] = down(q[f"post_{n}"]).intersect(q["bed"]).Volume() / 0.05
    for n in u.LINES:
        touch[f"block_{n}/seat_board"] = down(q[f"block_{n}"]).intersect(q["seat_board"]).Volume() / 0.05
        for x, y in [u.block_screw(n)]:
            assert u.SEAT_BOARD[0] + 8 < x < u.SEAT_BOARD[1] - 8 and u.SEAT_BOARD[2] + 8 < y < u.SEAT_BOARD[3] - 8
    s = {n: v for n, v in u.stand().items() if n.startswith(("wedge", "leg"))}
    for n, v in s.items():
        touch[f"{n}/bed"] = down(v).intersect(q["bed"]).Volume() / 0.05
    record("everything_rests_on_wood", min(touch.values()) > 400, contact_mm2={k: round(v) for k, v in touch.items()})
    into = {}
    for use, x, y in u.BED_SCREWS:
        rod = u.zcyl(x, y, 0.1, 8 if use == "guide" else 18, 4.0)
        own = {"post": ("post_left", "post_right"), "guide": ("guide_left", "guide_right"), "wedge": ("wedge_left", "wedge_right"), "shelf_leg": ("leg_left", "leg_right")}[use]
        body = (q | s)[own[x > 0]]
        into[f"{use}_{x:g}_{y:g}"] = round(rod.intersect(body).Volume() / rod.Volume(), 3)
    for x, y in u.POST_SCREWS:
        rod = f.wp.bore(u.world([x, y, u.SEAT_TOP - u.PLY - 0.1]), u.world([x, y, u.SEAT_TOP - 30]), 4.0)
        into[f"seat_board_{x:g}_{y:g}"] = round(rod.intersect(q["post_right" if x > 0 else "post_left"]).Volume() / rod.Volume(), 3)
    heads = {f"head_{x:g}_{y:g}": u.to_world(u.zcyl(x, y, u.SEAT_TOP + 0.05, u.SEAT_TOP + 60, 8.5)) for x, y in u.POST_SCREWS}
    way = cf.overlaps(heads, {n: s for n, s in q.items() if n.startswith("block")})
    record("screws_bite_wood", min(into.values()) > 0.98 and not way, share_of_thread_in_wood=into, driver_blocked_by=way)
    # tubes push the blocks away from the hand
    push = sum(u.CAP[u.kind(n)] for n in u.LINES)
    lift = push * u.world([0, u.MOUTH["lower"], 0])[2] / 2 / (u.BED_SCREWS[1][2] - u.POST_Y[0])
    record("posts_hold_the_push", lift < 80, tube_push_at_all_caps_N=push, pull_on_the_front_screw_of_a_post_N=round(float(lift), 1), note="a 4 mm screw in end grain is taken as good for 80 N. Glue the joint as well")


def routes():
    r, g = u.routes(), u.gaps()
    # the assist ports themselves are only 1.4 mm apart, so 1 mm is what the wrist allows
    record("ten_routes", len(r) == 10 and max(v["tube_turn_deg"] for v in r.values()) < 35 and min(v["min_radius_mm"] for v in r.values()) > 100 and max(v["edge_turn_deg"] for v in r.values()) < 6
           and g[0][0] > 1.0, most_tube_turn_deg=round(max(v["tube_turn_deg"] for v in r.values()), 1), least_radius_mm=round(min(v["min_radius_mm"] for v in r.values())),
           most_edge_turn_deg=round(max(v["edge_turn_deg"] for v in r.values()), 1), total_tube_mm=round(sum(v["tube_mm"] for v in r.values())), closest_mm=[list(q) for q in g[:4]])
    order = [u.seat(n)[0][0] for n in u.LINES], [u.WHEEL_X[n] for n in u.LINES]
    swaps = []
    for i, m in enumerate(u.LINES):
        for n in u.LINES[i + 1:]:
            y = np.linspace(-302, -45, 300)
            a, c = (np.interp(y, t[::-1, 1], t[::-1, 0]) - 0 for t in (u.tube(m)[0], u.tube(n)[0]))
            if (np.sign(np.round(a - c, 3)) > 0).any():
                swaps.append([m, n])
    high = {tuple(s): abs(u.port(s[0])[1] - u.port(s[1])[1]) for s in swaps}
    record("same_order_at_blocks_and_wheels", all(list(q) == sorted(q) for q in order) and all(v > 5 for v in high.values()),
           pairs_that_pass_over_each_other_near_the_wrist={"/".join(k): round(v, 1) for k, v in high.items()}, note="value is the height between them at the wrist")


def release():
    d = P.load()
    rep = P.report(d)
    lines_ok = all(q["ok"] for s in rep["stages"] for q in s["lines"].values())
    record("line_caps", lines_ok, provisional=d["provisional"], highest_N={k: max(q["most_N"] for s in rep["stages"] for n, q in s["lines"].items() if u.kind(n) == k) for k in u.CAP}, caps_N=u.CAP,
           most_grams={n: u.most_grams(n) for n in u.LINES})
    s = [q["slide"] for q in rep["stages"]]
    heavy = P.slide_forces({n: u.most_grams(n) for n in u.LINES})
    s.append(heavy)
    # drawer rule: a guide of length L jams if the pull is further off centre than L / (2 mu)
    grip = u.SLIDE[3] - max(u.SLIDE[2], u.GUIDE[2])
    record("slide_lets_go", min(q["slides_if_friction_below"] for q in s) > 0.8 and max(abs(q["load_centre_x_mm"]) for q in s) < 0.5 * grip / (2 * 0.6),
           friction_limit=[q["slides_if_friction_below"] for q in s], load_centre_x_mm=[q["load_centre_x_mm"] for q in s], guide_length_mm=round(grip, 1), jams_beyond_mm=round(grip / 1.2, 1),
           push_to_load_N=[q["push_to_load_N"]["plain"] for q in s], pin_pull_N=[q["pin_pull_N"] for q in s])
    record("slide_does_not_tip", max(q["front_lift_Nmm"] for q in s) < -300, front_lift_Nmm=[q["front_lift_Nmm"] for q in s], note="negative presses the front down. Last value is at the most grams")
    lens = json.loads((f.GRIP / "kit/free_lines.json").read_text())["lengths"]
    open_up = {n: round(max(lens[k][n] for k in ("rest", "clear", "straight")) - lens["bottle"][n], 1) for n in u.LINES}
    left = {n: round(u.given_up(n) - u.HANG - open_up[n], 1) for n in u.LINES}
    record("everything_goes_slack", min(left.values()) > 5, line_given_up_mm={n: round(u.given_up(n), 1) for n in u.LINES}, finger_opening_from_the_grip_mm=open_up, slack_left_mm=left)
    # the drop must stay off bed and desk until the weights have landed
    land = max(next(s for s in np.arange(0, 43, 0.25) if u.given_up(n, s) >= u.HANG) for n in u.LINES)
    off = {n: round(float(u.BED[2] - u.weight_xy(n, land)[1]) - 0.25, 2) for n in u.LINES}
    record("lines_clear_the_bed_until_landed", min(off.values()) > 0.5, slide_travel_when_all_have_landed_mm=float(land), line_to_bed_edge_mm=min(off.values()),
           bottle_to_desk_edge_mm=round(float(u.DESK_EDGE - max(u.weight_xy(n, land)[1] for n in u.LINES)) - u.BOTTLE_D / 2, 1))


def access():
    """Pin from above, room to push the slide back, tool path of the post screws, and the weights apart."""
    hits = cf.overlaps({"pin_way": u.zcyl(*u.PIN[:2], u.PLY + 5, 230, 20)}, u.fixed() | u.stand() | u.moving() | tubes() | {f"line_{n}": u.line_solid(n) for n in u.LINES})
    near = min(abs(float(np.interp(u.PIN[1], [q[1][1], q[0][1]], [q[1][0], q[0][0]])) - u.PIN[0]) for q in (u.bare(n) for n in u.LINES))
    front = u.SLIDE[3] + u.TRAVEL
    push = {f"push_{s:+d}": b.box(*sorted((s * 125, s * 185)), front + 0.1, front + 90, 0.1, 60) for s in (-1, 1)}
    hand = cf.overlaps(push, u.fixed() | u.stand() | tubes() | {f"line_{n}": u.line_solid(n) for n in u.LINES})
    pads = {f"clamp_{i}": u.zcyl(*c, u.PLY + 0.01, u.PLY + 45, 20) for i, c in enumerate(u.CLAMPS)}
    hits |= cf.overlaps(pads, u.fixed() | u.moving() | {k + "_slack": v for k, v in u.moving(u.TRAVEL).items()})
    record("pin_and_slide_in_reach", not hits and not hand, blocked=hits | hand, line_to_pin_axis_mm=round(near, 1), free_beside_the_seat_board_mm=[60, 90, 60])
    q = {n: u.weight_xy(n) for n in u.LINES}
    row = [np.hypot(*(q[m] - q[n])) - u.BOTTLE_D for m in q for n in q if m < n and u.ROW[m] == u.ROW[n]]
    lane = [abs(q[m][0] - q[n][0]) - u.BOTTLE_D / 2 for m in q for n in q if u.ROW[m] == "upper" and u.ROW[n] == "lower"]
    record("weights_hang_free", min(row) > 8 and min(lane) > 4, between_bottles_mm=round(float(min(row)), 1), lower_line_to_upper_bottle_mm=round(float(min(lane)), 1),
           floor_to_lower_catch_mm_on_a_730_desk=round(730 + u.PLY + u.CATCH["lower"] - u.PLY, 0))


def hand():
    """The real hand in every saved pose never reaches the new parts, and the whole thing stands without its clamps."""
    from hardware.frames import Kinematics
    from hardware.grip.kit import assembly as kit
    parts, h, W = kit.make(), Kinematics(), st.world()
    near, mass = {}, []
    for pose, q in kit.POSES.items():
        T = kit.transforms(h, q, False)
        v = np.vstack([m.vertices @ (W @ T[k])[:3, :3].T + (W @ T[k])[:3, 3] for _, k, m in parts.values()])
        near[pose] = round(float(v[:, 1].min()), 1)
        assert v[:, 2].min() > 0
        if pose == "bottle":
            dense = {"steel": 7.85, "pin": 7.85}
            mass += [(m.volume / 1000 * dense.get(g, b.PETG), (W @ T[k] @ np.r_[m.center_mass, 1])[:3]) for g, k, m in parts.values() if g not in kit.FLEXIBLE]
    back = u.world([0, u.SEAT_BOARD[3], u.SEAT_TOP + 48])[1]
    record("hand_stays_in_front", min(near.values()) - back > 100, rearmost_hand_point_y=near, seat_blocks_end_at_y=round(float(back), 1))
    rho = lambda n: 0.65 if n.startswith(("bed", "seat", "guide", "block", "sole", "shelf", "slide")) else 0.45 if n.startswith(("post", "wedge", "leg")) else b.PETG  # noqa: E731
    solid = {n: s for n, s in (u.stand() | u.fixed() | u.moving()).items() if n != "bottle"}
    mass += [(s.Volume() / 1000 * rho(n), np.array(s.Center().toTuple())) for n, s in solid.items()]
    own = sum(m for m, _ in mass)
    cg = sum(m * c for m, c in mass) / own
    most = sum(u.most_grams(n) for n in u.LINES)
    out = {}
    for name, held in (("bottle on its shelf or in the hand", 530.0), ("no bottle", 0.0)):
        # the lines pull on the bed, on nothing outside it. Only the hanging weights and the masses count
        moment = own * (cg[1] - u.DESK_EDGE) + held * (st.bottle_points()[1][1] - u.DESK_EDGE) - most * (u.DESK_EDGE - min(u.weight_xy(n)[1] for n in u.LINES))
        out[name] = round(float(moment / (own + held + most)), 1)
    record("stands_without_clamps", min(out.values()) > 30, fixture_g=round(own), weights_g=most, centre_in_front_of_desk_edge_mm=out, note="Clamp it all the same")


def way_in():
    """The shelf closes the way from below that the sideways test uses, so the bottle is lowered from above, base first."""
    spec = importlib.util.spec_from_file_location("sideways_check", u.HERE.parent / "fixture/check.py")
    side = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(side)
    top = np.array(f.TARGET["center_mm"], float) - 400 * f.DOWN
    swept = side.solids({"bottle": u.cq.Solid.makeCylinder(st.BOTTLE["radius"], 400 + st.BOTTLE["below"], u.V(*top), u.V(*f.DOWN))})
    gap = {pose: side.gap(side.hand(pose, True), swept) for pose in ("clear", "rest")}
    record("bottle_goes_in_from_above", gap["clear"][0] > 1.5 and gap["rest"][0] < 0.1, thumb_swung_under_the_palm_first_mm=gap["clear"], thumb_left_at_rest_mm=gap["rest"],
           note="hard parts only, 65 mm bottle")


def nest():
    """One 610 x 1220 sheet of 12 mm plywood, 3 mm per cut: x, y, size x, size y."""
    w = {q[0]: q for q in u.wood()}
    L, B = (lambda n: w[n][2]), (lambda n: w[n][3])  # noqa: E731
    lay = [("bed", 0, 0, B("bed"), L("bed")), ("catch", 453, 0, B("catch"), L("catch")), ("catch", 0, 589, L("catch"), B("catch")),
           ("slide", 0, 692, L("slide"), B("slide")), ("seat_board", 379, 692, L("seat_board"), B("seat_board")),
           ("sole", 0, 800, L("sole, from static.py"), B("sole, from static.py")), ("shelf", 270, 800, L("shelf, from static.py"), B("shelf, from static.py")),
           ("guide", 270, 892, L("guide"), B("guide")), ("guide", 383, 892, L("guide"), B("guide")), ("tile strip", 270, 931, L("tile strip"), B("tile strip"))]
    lay += [("tile strip", 556 + 27 * i, 123 * j, B("tile strip"), L("tile strip")) for i in range(2) for j in range(4)]
    ok = all(x + a <= 610 and y + c <= 1220 for _, x, y, a, c in lay)
    for i, (_, x, y, a, c) in enumerate(lay):
        ok &= all(x + a + 2.9 <= q[1] or q[1] + q[3] + 2.9 <= x or y + c + 2.9 <= q[2] or q[2] + q[4] + 2.9 <= y for q in lay[i + 1:])
    count = {n: sum(q[0] == n for q in lay) for n in ("catch", "guide", "tile strip")}
    ok &= count == {n: w[n][1] for n in count}
    stud = 2 * (max(u.post_side(y) for y in u.POST_Y) + 3) + 2 * (w["catch side, stud"][2] + 3) + st.WEDGE_L + 15 + 2 * (w["shelf leg, stud, from static.py"][2] + 3)
    record("wood_fits_one_sheet", ok, sheet_mm=[610, 1220], used_length_mm=max(q[2] + q[4] for q in lay), stud_38x89_mm=round(stud), layout_x_y_sizex_sizey=[[n, *(round(v, 1) for v in q)] for n, *q in lay])


def group(job):
    REPORT.clear()
    {"run": lambda: fits(0.0), "slack": lambda: fits(u.TRAVEL - 0.05), "rest": lambda: (seats(), contact(), routes(), release(), access(), nest()), "hand": hand, "way_in": way_in}[job]()
    return dict(REPORT)


def main():
    with ProcessPoolExecutor(3) as pool:
        done = [g.result(timeout=500) for g in [pool.submit(group, j) for j in ("run", "slack", "hand", "rest", "way_in")]]
    out = {k: v for r in done for k, v in r.items()}
    bad = [n for n, v in out.items() if not v["pass"]]
    out["all_pass"] = not bad
    (u.HERE / "report.json").write_text(f.tidy(out))
    for n, v in out.items():
        print(n, v)
    print("FAILED: " + ", ".join(bad) if bad else "all checks passed")
    return bool(bad)


if __name__ == "__main__":
    raise SystemExit(main())
