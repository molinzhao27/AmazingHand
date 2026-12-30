"""Clearance, release order, falls, guards, clamps, screws and wood of the joined station. Writes report.json, exit code 1 on a failure.

    python check_station.py        four processes. CAD and calculation only
"""

import json
from collections import Counter
from concurrent.futures import ProcessPoolExecutor

import numpy as np

import slides as d
import station as s
import check_catch as k
import check_fit as cf  # noqa: I001

u, c, f, V = s.u, s.c, s.f, s.V
REPORT = {}
OUT = s.TRAVEL - 0.05


def record(name, ok, **values):
    REPORT[name] = {"pass": bool(ok), **json.loads(json.dumps(values, default=float))}


def lines(main=0.0, thumb=0.0):
    at = {n: thumb if n == s.THUMB else main for n in u.LINES}
    return {f"tube_{n}": u.tube_solid(n) for n in u.LINES} | {f"line_{n}": u.line_solid(n, at[n]) for n in u.LINES}


def clash(parts, ropes):
    bad = cf.overlaps(parts, parts, True)
    hits = cf.overlaps(ropes, parts) | cf.overlaps(ropes, ropes, True)
    # a cap flattens its own tubes by 0.25 mm, and a line lies in the groove of its own wheel. Both on purpose
    return bad | {a: v for a, v in hits.items() if not ("/cap_" in a and v < 8.1) and a != f"line_{a.split('/')[0][5:]}/wheel_{a.split('/')[0][5:]}"}


STATES = {"holding": (0.0, 0.0, True), "holding, plate down": (0.0, 0.0, False), "fingers slack, thumb held": (OUT, 0.0, False), "all slack": (OUT, OUT, False), "thumb slack only": (0.0, OUT, False)}


def fits(name):
    main, thumb, raised = STATES[name]
    parts = s.everything(main, thumb, raised)
    ropes = lines(main, thumb)
    record(f"no_overlap: {name}", not clash(parts, ropes), overlap_mm3=clash(parts, ropes), solids=len(parts) + len(ropes))


def handles():
    """Lift the lever in steps with both pins on it. Then the green knob alone."""
    still = {n: q for n, q in s.everything().items() if not n.startswith(("red", "green", "pin"))} | lines()
    bad = {}
    for t in np.linspace(0, s.FULL_LIFT, 6):
        up = s.pin_lift(t)
        bad |= {f"{a} at {t:.2f}": v for a, v in cf.overlaps({"lever": s.lever(t)} | s.pins(up), still).items()}
    record("handles_move_freely", not bad, overlap_mm3=bad, note="pins and lever against everything, lifted together")
    n = 41
    theta = np.linspace(0, s.FULL_LIFT, n)
    free = s.PIN_IN_BED
    order, full = [], []
    for a in (-1, 1):
        for b in (-1, 1):
            play = {q: s.PLAY[q][0] + x * s.PLAY[q][1] for q, x in (("main", a), ("thumb", b))}
            full.append(min(s.pin_lift(s.FULL_LIFT, play=play).values()))
            order += [(s.angle_to("main", x, play["main"]), s.angle_to("thumb", y, play["thumb"])) for x in (s.PIN_LEAST, free) for y in (s.PIN_LEAST, free)]
    record("red_lever_frees_fingers_then_thumb", all(a < b for a, b in order) and min(full) > 20, pin_free_after_mm=free,
           grip_lift_when_fingers_go_mm=[round(g(s.hand_rise(a) for a, _ in order), 1) for g in (min, max)], grip_lift_when_thumb_goes_mm=[round(g(s.hand_rise(b) for _, b in order), 1) for g in (min, max)],
           least_pin_lift_at_full_stroke_mm=round(min(full), 1), full_stroke_at_the_grip_mm=round(s.hand_rise(s.FULL_LIFT)), note="every end of the cord tolerance, each pin 5 or 8 deep in the bed")
    green = [s.pin_lift(0, g) for g in np.linspace(0, 60, n)]
    never = [s.pin_lift(t) for t in theta]
    # leaning on the free end of the lever rocks it over the end of the beam, as far as the hinge screw allows
    over = s.BEAM[0] - s.LEVER[0]
    rock = s.HINGE_PLAY / (s.HINGE[0] - s.BEAM[0])
    bump = {q: round((s.PINS[q][0] - s.BEAM[0]) * rock, 1) for q in s.PINS}
    record("no_handle_frees_the_thumb_alone", max(g["thumb"] for g in green) == 0 and max(g["main"] for g in green) > 20 and all(q["main"] >= free for q in never if q["thumb"] >= free),
           green_pull_60_mm=green[-1])
    record("leaning_on_the_lever_frees_nothing", max(bump[q] - s.PLAY[q][0] + s.PLAY[q][1] for q in bump) < s.PIN_LEAST / 2, cord_lift_mm=bump, overhang_mm=over)
    # with the slide forward the pin can wait in its own hole with the tip on the bed, so it drops in when the slide comes back
    x = {q: float(np.hypot(s.TRAVEL, s.BEAM_Z[0] - u.PLY - 4 - free) - (s.BEAM_Z[0] - u.PLY - 4)) for q in s.PINS}
    record("pins_ride_with_their_slides", all(v < s.PLAY[q][0] - s.PLAY[q][1] for q, v in x.items()), cord_needed_mm=x, cord_slack_least_mm={q: a - b for q, (a, b) in s.PLAY.items()})
    pull = {name: q["main"]["pin_pull_N"] for name, q in d.report().items()}
    ratio = (s.LEVER[1] - s.PINS["main"][0]) / (s.LEVER[1] - s.GRIP_X)
    record("pull_by_hand", max(pull.values()) < 40, green_knob_N=pull, red_lever_N={a: round(v * ratio, 1) for a, v in pull.items()}, note="pin friction 0.3 assumed on both sides")


def run():
    r = d.report()
    flat = [q for v in r.values() for q in v.values()]
    record("slides_let_go", min(q["starts_if_friction_below"] for q in flat) > 0.6 and min(q["coasts_that_far_if_friction_below"] for q in flat) > 0.5 and min(q["carried_inside_the_edge_mm"] for q in flat) > 5, by_stage=r,
           note="bare plywood is about 0.4, waxed about 0.2. The tilt test in noload.csv sorts out anything above 0.37")
    slack = {n: round(u.given_up(n) - u.HANG - o, 1) for n, o in d.openings().items()}
    record("everything_goes_slack", min(slack.values()) > 5, slack_left_with_the_finger_straight_mm=slack)
    land = {n: next(x for x in np.arange(0, 43, 0.25) if u.given_up(n, x) >= u.HANG) for n in u.LINES}
    off = min(float(u.BED[2] - u.weight_xy(n, land[n])[1]) - 0.25 for n in u.LINES)
    desk = float(u.DESK_EDGE - max(u.weight_xy(n, land[n])[1] for n in u.LINES)) - u.BOTTLE_D / 2
    lens = json.loads((f.GRIP / "kit/free_lines.json").read_text())["lengths"]
    hang = {n: [round(u.HANG + lens[p][n] - lens["bottle"][n], 1) for p in ("fist", "bottle", "rest", "straight")] for n in u.LINES}
    high = {n: max(v) for n, v in hang.items()}
    joule = max(u.most_grams(n) / 1000 * d.G * h / 1000 for n, h in high.items())
    record("weights_fall_short_and_land_on_wood", max(high.values()) < 30 and off > 0.5 and desk > 5 and max(land.values()) <= s.LANDED, height_above_the_boards_mm={"poses": ["fist", "bottle", "rest", "straight"], **hang},
           highest_mm=max(high.values()), fastest_m_s=round((2 * 9.81 * max(high.values()) / 1000) ** 0.5, 2), hardest_blow_J=round(joule, 2), line_to_bed_edge_mm=round(off, 2), bottle_to_desk_edge_mm=round(desk, 1), landed_after_mm=max(land.values()),
           note="a weight below 0 stands on its board and pulls nothing, so an empty fist unloads that line")


def guards():
    """What the bottle can do when everything lets go at once: 3 mm down and onto the fence or the collar."""
    deg = {h: c.clearances(h)["most_lean_on_the_catch_deg"] for h in c.HEIGHTS}
    a, b = s.bottle_catch(True)["bottle_plate"].BoundingBox().zmax, s.bottle_catch(False)["bottle_plate"].BoundingBox().zmax
    old = u.st.solids()["shelf"].BoundingBox().zmax
    record("bottle_guard", max(deg.values()) < 12 and abs(a - b - 3) < 1e-6 and abs(b - old) < 1e-6, most_lean_deg=deg, most_drop_mm=round(a - b, 2), plate_z=[round(a, 2), round(b, 2)], energy_of_the_drop_mJ_at_530_g=round(0.53 * 9.81 * 3, 1),
           lowered_plate_matches_the_old_shelf_top=True, room_mm={"fence": c.LOW, "collar": c.HOLE - c.CAP_R}, note="only with the collar on. Without it a loose bottle can tip")
    names = [n for n in s.everything() if "shelf" in n]
    p = s.bottle_catch(collar=False)
    tray = {n: q for n, q in p.items() if n.startswith(("bottle_shelf", "bottle_fence", "bottle_front"))}
    rest = {n: q for n, q in s.everything(collar=False).items() if n not in tray and not n.startswith(("weight", "bottle_plate", "bottle_ladder"))}
    v = k.Hand(1200)("rest")
    room = min(k.room(v - np.array([0, y, 0]), q) for q in k.boxes(tray).values() for y in range(0, 160, 10))
    out = {a: b for y in range(0, 160, 20) for a, b in cf.overlaps({n: q.moved(s.cq.Location(V(0, y, 0.01))) for n, q in tray.items()}, rest).items()}
    tools = {f"driver_{x:+g}_{y:g}": u.zcyl(x, y, c.SHELF_Z + 0.1, c.SHELF_Z + 110, 9) for x in (-130, 130) for y in (190, 236)}
    out |= cf.overlaps(tools, s.everything())
    record("shelf_comes_out_to_the_front", room > 5 and not out, room_to_the_hand_mm=round(room, 1), blocked=out, note="four screws from above, with collar and cleats in place. For moving a fence")
    record("test_bar_fits", not cf.overlaps({"bar": s.box(*s.TEST_BAR)}, s.everything()), note="against the front edges of both collar posts, hand off")
    record("one_shelf_only", names == ["bottle_shelf"], shelves=names, bottle_legs=[n for n in s.everything() if n.startswith("bottle_leg")])


def hand():
    k.REPORT.clear()
    p = s.stand() | s.fixed() | s.gantry() | s.moving()
    near = {n: q for n, q in p.items() if n not in ("stand_base", "upright_slotted", "wrist_comb", "sheath_adapter", "cap_0", "cap_180", "sole", "bed", "seat_board") and not n.startswith(("wedge", "block", "post"))}
    k.hand_clear(k.Hand(1200), s.bottle_catch() | near | {"lever_up": s.lever(s.FULL_LIFT)})
    REPORT.update(k.REPORT)


def loading():
    k.REPORT.clear()
    k.loading(k.Hand(), k.Hand(hard=True))
    REPORT.update(k.REPORT)
    tall = {}
    for h in c.HEIGHTS:
        q = {n: v for n, v in s.everything(OUT, 0.0, True, collar=False).items() if not n.startswith("weight")}
        for z in range(0, 260, 20):
            tall |= {f"{h:g} at {z}: {a}": v for a, v in cf.overlaps({"bottle": c.bottle(True, height=h).moved(s.cq.Location(V(0, 0, z + 0.2)))}, q).items()}
    record("bottle_in_and_out_with_only_the_thumb_held", not tall, overlap_mm3=tall, note="straight down from above, collar off, main slide released")


def body(q):
    n = s.LENGTH[q["kind"]]
    r = 1.5 if q["kind"][0] in "Mn" else 1.95
    way = q["way"] / np.linalg.norm(q["way"])
    rod = lambda a, b, d=r: s.cq.Solid.makeCylinder(d, b - a, V(*(q["head"] + way * a)), V(*way))  # noqa: E731
    return rod, n


def screws(parts=None):
    """Every screw: bites its wood, goes through nothing else, does not come out, meets no other screw and can be reached when it is its turn."""
    parts = parts or {n: q for n, q in s.everything().items() if not n.startswith("weight_") or "catch" in n}
    wrong, bite, rods = {}, {}, {}
    for i, q in enumerate(s.SCREWS):
        name = f"{i}: {q['kind']} {q['through']} to {q['into']}"
        rod, n = body(q)
        own = {q["through"], q["into"]} | ({"guide_left", "guide_right"} if q["kind"].startswith("4x50") else set())
        into = parts[q["into"]]
        whole = rod(0.05, n)
        inside = whole.intersect(into).Volume() / whole.Volume() * n
        bite[name] = round(float(inside), 1)
        # the axle only cuts a thread into the 2.62 pilot of the far cheek, 3.1 long
        need = {"M3x12 button": 7.5, "M3x20 button": 0.6}.get(q["kind"], 7.0)
        if inside < need:
            wrong[name] = f"only {inside:.1f} in {q['into']}"
        tip = rod(n, n + 0.4)
        if not q["kind"].startswith("M3x20") and tip.intersect(into).Volume() < 0.95 * tip.Volume():
            wrong[name + " tip"] = "comes out"
        hits = cf.overlaps({"s": whole}, {a: b for a, b in parts.items() if a not in own})
        if hits:
            wrong[name + " hits"] = hits
        rods[name] = whole
        # driver from the head outwards, against what is there already
        tool = rod(-110, -(0.1 if q["kind"] != "4x16 pan" else 3.1), 4.4)
        there = {a: b for a, b in parts.items() if s.arrives(a) <= q["step"] and a not in own}
        if q["kind"].startswith("M3x20"):
            left = s.u.LINES[:s.u.LINES.index(q["into"][5:]) + 1]
            tool = rod(-45, -2, 2.9)
            there = {a: b for a, b in there.items() if not a.startswith(("fork", "wheel")) or a.split("_", 1)[1] in left}
        if q["step"] in (1, 2, 6):                          # done on the table, nothing else is near
            there = {a: b for a, b in there.items() if s.arrives(a) == q["step"]}
        if hits := cf.overlaps({"t": tool}, there):
            wrong[name + " driver"] = hits
    for a, v in cf.overlaps(rods, rods, True).items():
        wrong[a] = v
    count = Counter(q["kind"] for q in s.SCREWS)
    record("screws", not wrong, wrong=wrong, count=dict(count), thread_in_wood_or_print_mm={a: [min(v for n, v in bite.items() if f" {a} " in n), max(v for n, v in bite.items() if f" {a} " in n)] for a in count})
    left = u.PLY - (s.LENGTH["M3x12 button"] - s.fx.FORK[3])
    record("fork_screws_stay_inside_the_slide", left > 2, wood_under_the_tip_mm=left, with_the_old_M3x16_mm=u.PLY - (16 - s.fx.FORK[3]))


def clamps():
    p = s.everything()
    solid = p | {n + "_out": q for n, q in s.moving(s.TRAVEL, s.TRAVEL).items()}
    at = {f"pad_{i}": u.zcyl(x, y, u.PLY + 0.01, u.PLY + 45, 20) for i, (x, y) in enumerate(u.CLAMPS)}
    at |= {f"bar_{i}": s.box(x - 10, x + 10, u.DESK_EDGE - 14, u.DESK_EDGE - 1, -60, 260) for i, (x, y) in enumerate(u.CLAMPS)}
    at |= {f"arm_{i}": s.box(x - 10, x + 10, u.DESK_EDGE - 14, y + 10, u.PLY + 45, 110) for i, (x, y) in enumerate(u.CLAMPS)}
    hits = cf.overlaps(at, solid)
    push = {"push main left": (-135, -95), "push main right": (125, 185), "push thumb": (-188, -170.5)}
    ways = {n: s.box(*q, s.FRONT + s.TRAVEL + 0.1, s.FRONT + s.TRAVEL + 60, 0.1, 40) for n, q in push.items()}
    ways["lift red lever"] = s.box(s.LEVER[0], s.BEAM[0] - 2, s.LEVER[2] - 10, s.LEVER[3] + 10, s.BEAM_Z[1] - 40, s.BEAM_Z[1] - 0.1)
    ways["lift green knob"] = u.zcyl(*s.PINS["main"], s.BEAM_Z[1] + s.LEVER_T + 13, s.BEAM_Z[1] + 140, 70)
    ways["ladder tab"] = s.box(c.AXIS[0] - 45, c.AXIS[0] + 45, c.AXIS[1] + 96, c.AXIS[1] + 96 + 40, c.SHELF_Z - 20, c.SHELF_Z + 60)
    ways["collar off"] = s.box(-144.5, 144.5, c.AXIS[1] - 50, c.AXIS[1] + 64, c.collar_z() + 20, c.collar_z() + 200)
    blocked = cf.overlaps(ways, {n: q for n, q in (p | s.moving(s.TRAVEL, s.TRAVEL) | lines(s.TRAVEL, s.TRAVEL)).items() if not n.startswith("weight")})
    record("clamps_and_hands_fit", not hits and not blocked, clamp_hits=hits, reach_blocked=blocked, clamp_opening="24 mm plus the desk top")
    rho = lambda n: 0.45 if n.startswith(("post", "wedge", "gantry", "beam", "bottle_leg", "red", "bottle_cleat")) else u.b.PETG if n.startswith(("fork", "wheel", "stand", "upright", "wrist", "sheath", "cap")) else 7.8 if n.startswith("pin") else 0.65  # noqa: E731
    mass = [(q.Volume() / 1000 * rho(n), q.Center().toTuple()[1]) for n, q in p.items() if not n.startswith("weight")]
    own, turn = sum(m for m, _ in mass), sum(m * (y - u.DESK_EDGE) for m, y in mass)
    back = u.DESK_EDGE - min(u.weight_xy(n)[1] for n in u.LINES)
    out = {name: round((turn - g * back) / (own + g), 1) for name, g in [("every line at its cap", sum(u.most_grams(n) for n in u.LINES)), ("no weights", 0)]}
    record("stands_before_it_is_clamped", min(out.values()) > 30, station_g=round(own), centre_in_front_of_desk_edge_mm=out, note="without hand and bottle, which only help. Clamp it all the same")


def wood():
    rows = {q[0]: q for q in s.cut_list()}
    want = {i: q[2] for i, q in rows.items() if q[6] == "ply 12"}
    got = Counter(q[0] for q in s.NEST)
    ok = dict(got) == want
    for i, (n, x, y, a, b) in enumerate(s.NEST):
        ok &= sorted((a, b)) == [round(v, 1) for v in sorted(rows[n][3:5])] and x >= 0 and y >= 0 and x + a <= s.SHEET[0] and y + b <= s.SHEET[1]
        ok &= all(x + a + 2.9 <= q[1] or q[1] + q[3] + 2.9 <= x or y + b + 2.9 <= q[2] or q[2] + q[4] + 2.9 <= y for q in s.NEST[i + 1:])
    stud = sum(q[2] * (q[3] + 3) for q in rows.values() if q[6] == "stud" and q[1] != "wedge") + 268
    bat = sum(q[2] * (q[3] + 3) for q in rows.values() if q[6].startswith("batten") and q[1] != "cleat") + 63
    record("wood_fits", ok and stud < 2400, sheets_610_x_1220=1, stud_38x89_mm=round(stud), batten_19x38_mm=round(bat), pieces=sum(q[2] for q in rows.values()))
    # each solid of the model is on the list, and nothing is on it twice
    made = Counter()
    for n in s.everything():
        for key, i in MAP.items():
            if n.startswith(key):
                made[i] += 1
                break
        else:
            made["?" + n] += 1
    made = {i: n for i, n in made.items() if i}
    # blocks are cut from the tile strips, the plate solid includes its four pucks, the test bar is a tool
    listed = {i: q[2] for i, q in rows.items() if i not in ("A8", "C8", "T1")}
    record("list_matches_the_model", made == listed and len(rows) == len(s.cut_list()), not_the_same={i: [made.get(i), listed.get(i)] for i in made.keys() | listed.keys() if made.get(i) != listed.get(i)})


MAP = {"bed": "A1", "slide_main": "A2", "slide_thumb": "A3", "rail": "A4", "thumb_stop": "A5", "guide": "A6", "seat_board": "A7", "block": None, "sole": "A9", "weight_catch_upper": "B1", "weight_catch_lower": "B1",
       "weight_catch_side": "B2", "weight_": None, "bottle_shelf": "C1", "bottle_collar": "C2", "bottle_post": "C3", "bottle_fence_rear": "C4", "bottle_fence_front": "C5", "bottle_front_stop": "C6", "bottle_plate": "C7",
       "bottle_strip": "C9", "bottle_ladder": None, "bottle_leg": "C10", "bottle_fence": "C11", "bottle_cleat": "C12", "post": "A10", "wedge": "A11", "gantry_leg": "D2", "beam": "D3", "red_lever": "D4", "green_knob": "D1",
       "fork": None, "wheel": None, "pin": None, "stand_base": None, "upright_slotted": None, "wrist_comb": None, "sheath": None, "cap": None}

JOBS = {**{n: (fits, n) for n in STATES}, "handles": (handles,), "sums": (lambda: (run(), guards(), wood()),), "hand": (hand,), "loading": (loading,), "screws": (screws,), "clamps": (clamps,)}


def group(name):
    REPORT.clear()
    todo, *args = JOBS[name]
    todo(*args)
    return dict(REPORT)


def main():
    first = ["loading", "hand", "screws"]                    # longest first
    with ProcessPoolExecutor(4) as pool:
        out = {a: b for r in pool.map(group, first + [n for n in JOBS if n not in first], timeout=400) for a, b in r.items()}
    bad = [n for n, v in out.items() if not v["pass"]]
    out = dict(sorted(out.items())) | {"all_pass": not bad}
    (s.HERE / "report.json").write_text(f.tidy(out))
    for n, v in out.items():
        print("ok  " if v is True or (isinstance(v, dict) and v["pass"]) else "FAIL", n, v if n in bad else "")
    print("FAILED: " + ", ".join(bad) if bad else "all checks passed")
    return bool(bad)


if __name__ == "__main__":
    raise SystemExit(main())
