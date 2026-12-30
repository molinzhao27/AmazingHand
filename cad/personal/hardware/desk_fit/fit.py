"""Cross-module fit of the whole remote bench: rack, spread springs, couplers, gang release, shelf, board, combs, stand.

From cad/personal:  python -m hardware.desk_fit.fit      about 1 min, writes report.json, exit code 1 if a check fails

Rigid nominal CAD. Rack frame, mm, z = 0 on the board. Pairs inside one module are left to that module's own checks.
"""

import csv
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from itertools import combinations
from math import cos, radians, sin
from pathlib import Path

import manifold3d as m3
import numpy as np
import trimesh as tm

from . import parts as Q
from .parts import B, G, K, LANES, P, R, S, TOP

HERE = Path(__file__).resolve().parent
EPS = 0.05  # mm3, faceting where round faces touch
FAR = 30.0  # gaps are searched this far; a result of 30 means 30 or more
BUDGET = P.read("layout/budget.json")["channels"]
DRUM = {c: BUDGET["nominal"][c]["drum_capacity_mm"] for c in P.keys}  # all the line one drum can take in
COIL_MAX = 3.305  # largest optional steel coil, coil/coil.py OD_MAX
JACK_FACE = K.BAR_Y + K.BAR_T + K.SL_L + 13.0  # hand-side face of the slider jack's head


# ---------------------------------------------------------------- small geometry helpers
def box_of(m):
    b = np.asarray(m.bounding_box())
    return b[:3], b[3:]


def apart(a, b):
    """Distance between bounding boxes: a cheap lower bound of the gap."""
    (p, q), (r, s) = box_of(a), box_of(b)
    return float(np.linalg.norm(np.maximum(0, np.maximum(r - q, p - s))))


def hit(a, b):
    return (a ^ b).volume() if apart(a, b) == 0 else 0.0


def blocked(tool, obstacles):
    """{name: mm3} of everything a solid runs into."""
    return {"/".join(n) if n[0] != n[1] else n[0]: round(v, 2) for n, o in obstacles.items() if (v := hit(tool, o)) > EPS}


def nearest(a, obstacles, limit=FAR):
    best, who = limit, None
    for n, o in sorted(obstacles.items(), key=lambda kv: apart(a, kv[1])):
        if apart(a, o) >= best:
            break
        if (d := a.min_gap(o, best)) < best:
            best, who = d, n
    return round(best, 2), "/".join(who) if who else None


def add(ms):
    return m3.Manifold.batch_boolean(list(ms), m3.OpType.Add)


def drop(d, *prefixes):
    return {k: v for k, v in d.items() if not any(f"{k[0]}/{k[1]}".startswith(p) for p in prefixes)}


# ---------------------------------------------------------------- the bench
def moving(n):
    return n.startswith(("hand_", "drive_")) or n in ("magnet", "nut", "bolt")


CAGE = ("cage", "spring")


def bench(raw):
    old = {}  # the four pillar bolts that the gang release replaces
    out = {}
    for (u, n), m in raw.items():
        m = Q.solid(m)
        if u == "coupler":
            out |= {(f"coupler_{c}", n): m.translate((x, P.y_release, TOP)) for c, x in LANES.items()}
        elif u == "spring":
            out |= {(f"spring_{c}", n): m.translate((LANES[c], P.y_spring, P.z)) for c in P.splay}
        else:
            lo, hi = box_of(m)
            x, y = (lo + hi)[:2] / 2
            if u.startswith("board_bolt") and abs(abs(x) - 177) < 0.1 and min(abs(y - 190), abs(y - 323)) < 0.1:
                old[(u, n)] = m
            else:
                out[(u, n)] = m
    assert len(old) == 4 and len([k for k in out if k[0].startswith("coupler_")]) == 10 * len([k for k in raw if k[0] == "coupler"])
    return out, old


def lane_bodies(parts, c):
    """Moving solids of one lane at the 0 mark, joined by what they move with: couplers, cage, drawbar."""
    own = lambda u: {k[1]: m for k, m in parts.items() if k[0] == f"{u}_{c}"}
    out = {"coupler": add(m for n, m in own("coupler").items() if moving(n))}
    if c in P.splay:
        inside = {n: m for n, m in own("spring").items() if slides(n)}
        out["cage"] = add(m for n, m in inside.items() if n.startswith(CAGE))
        out["drawbar"] = add(m for n, m in inside.items() if not n.startswith(CAGE))
    return out


def slides(n):
    """Parts of a spring module that move with the line."""
    return n not in ("housing", "plug") and not n.startswith("mount")


def bare_lines(c, s, series):
    """The open 0.5 mm line of one lane with s mm of it on the drum, `series` of that in the spring gap."""
    x, up = LANES[c], s - series
    butt = P.y_release + R.Y_REST - up
    runs = [(butt + R.HAND_L, P.y1 - R.SHEATH_DEPTH)]
    if c in P.splay:
        runs += [(1, P.y_spring - 2 - S.CAGE - S.SHOULDER - S.TAIL - s), (P.y_spring - 2 - up, butt - R.DRIVE_L)]
    else:
        runs += [(1, butt - R.DRIVE_L)]
    return [Q.rod((x, a, P.z), (x, b, P.z), 0.5, 16) for a, b in runs]


# ---------------------------------------------------------------- checks
def static_pairs(parts, old, tubes):
    """Every solid against every solid of another module, everything fitted, bar parked, all tabs at 0."""
    thread = lambda a, b: "mount_" in a[1] + b[1] and "nut_" in a[1] + b[1] and "_nut" not in a[1] + b[1]
    parts = parts | {("sheath", c): t for c, t in tubes.items()}
    lo, hi = np.array([box_of(m)[0] for m in parts.values()]), np.array([box_of(m)[1] for m in parts.values()])
    keys, hits, n = list(parts), {}, 0
    for i, a in enumerate(keys):
        near = np.all((lo[i] <= hi) & (lo <= hi[i]), axis=1)
        for j in np.flatnonzero(near[i + 1:]) + i + 1:
            b = keys[j]
            if a[0] == b[0] and a[0] != "sheath" or thread(a, b):
                continue
            n += 1
            if (v := (parts[a] ^ parts[b]).volume()) > EPS:
                hits[f"{'/'.join(a)} x {'/'.join(b)}"] = round(v, 3)
    for k, m in old.items():  # bench without the gang release keeps its M4x65 here
        hits |= {f"plain bench {k[0]} x {n}": v for n, v in blocked(m, drop(parts, "relief", "nut_")).items()}
    total = sum(1 for a, b in combinations(keys, 2) if a[0] != b[0])
    return dict(solids=len(parts), cross_module_pairs=total, boxes_that_meet=n, overlaps_mm3=hits, ok=not hits)


GROUPS = {
    "rack": ("rack/",), "springs": ("spring_",), "couplers": ("coupler_",), "gang release": ("relief/",), "stand and wrist": ("stand/",),
    "combs": ("rear_comb", "front_comb"), "shelf and pillars": ("shelf", "pillar"), "sheaths": ("sheath/",), "feet": ("foot",), "M4 under the board": ("board_bolt", "relief/m4x70"),
}
WANT = [  # bodies that must not touch, and the least gap accepted
    ("rack", "springs", 5), ("rack", "couplers", 5), ("rack", "shelf and pillars", 3), ("rack", "gang release", 5), ("springs", "couplers", 2),
    ("springs", "gang release", 5), ("couplers", "gang release", 0.5), ("stand and wrist", "combs", 5), ("couplers", "combs", 5),
    ("sheaths", "gang release", 3), ("sheaths", "shelf and pillars", 3), ("sheaths", "combs", 0.5), ("feet", "M4 under the board", 3),
]


def gaps(parts, tubes, coils):
    out, ok = {}, True
    everything = parts | {("sheath", c): t for c, t in tubes.items()}
    pick = lambda g: {k: v for k, v in everything.items() if f"{k[0]}/{k[1]}".startswith(GROUPS[g])}
    for a, b, least in WANT:
        best = min((nearest(m, pick(b)) + ("/".join(k),) for k, m in pick(a).items()), key=lambda t: t[0])
        good = best[0] >= least
        ok &= good
        out[f"{a} to {b}"] = dict(mm=best[0], least=least, between=[best[2], best[1]], ok=good)
    lanes = {f"{u} side by side": min(nearest(parts[k], {q: m for q, m in parts.items() if q[0].startswith(u) and q[0] != k[0]})[0]
                                      for k in parts if k[0].startswith(u)) for u in ("coupler_", "spring_")}
    others = drop(parts, "coupler_", "stand/", "rear_comb", "front_comb")  # coil.py covers those three itself
    lanes["largest steel coil to rail, bar, shelf, screws"] = min(nearest(t, others)[0] for t in coils.values())
    ok &= min(lanes.values()) > 1
    return out | lanes | {"ok": bool(ok)}


def bolts(parts, old):
    """Every M4 and M3 that joins two modules: thread left past the nut, and room to the desk under the feet."""
    out, ok, desk = {}, True, min(box_of(m)[0][2] for k, m in parts.items() if k[0].startswith("foot"))
    holes = [h for h in P.holes() if h[0] == "board"]
    for k, m in {**parts, **old}.items():
        if k[0].startswith("board_bolt"):
            lo, hi = box_of(m)
            x, y = (lo + hi)[:2] / 2
            use = min(holes, key=lambda h: np.hypot(h[2] - x, h[3] - y))[1]
            length = 65 if use == "pillar" else 25
            out.setdefault(f"M4x{length} {use}", []).append((-16.0 - lo[2], lo[2] - desk))
        if k[1].startswith("m4x70"):
            lo = box_of(m)[0]
            out.setdefault("M4x70 gang release rail", []).append((-16.0 - lo[2], lo[2] - desk))
    rows = {n: dict(qty=len(v), past_nut_mm=round(min(a for a, _ in v), 2), above_desk_mm=round(min(b for _, b in v), 2)) for n, v in out.items()}
    under = P.shelf[4] - 2.4
    for n, pre in (("M3x20 coupler", "coupler_"), ("M3x10 spring", "spring_")):
        v = [under - box_of(m)[0][2] for k, m in parts.items() if k[0].startswith(pre) and k[1].startswith("mount_")]
        rows[n] = dict(qty=len(v), past_nut_mm=round(min(v), 2), above_desk_mm=None)
    for r in rows.values():
        r["ok"] = 0.7 <= r["past_nut_mm"] and (r["above_desk_mm"] or 9) > 1  # one M4 pitch is 0.7
        ok &= r["ok"]
    # Washer room under the M4 head on the rail foot. Normal M4 washers are 9.0 across.
    rail = parts[("relief", "rail_right")]
    seat = lambda d: hit(Q.rod((G.PILLAR_X, G.REAR_Y, TOP + 5.05), (G.PILLAR_X, G.REAR_Y, TOP + 5.75), d), rail)
    rows["rail pocket overlap_mm3 by washer OD"] = {d: round(seat(d), 2) for d in (8.0, 9.0)}
    return rows | {"ok": bool(ok)}


def lid_nuts(parts):
    """With the coupler on the shelf its two lid nuts drop onto the plate. Can the lid screw still pick them up?"""
    c = f"coupler_{P.keys[0]}"
    tip = min(box_of(m)[0][2] for k, m in parts.items() if k[0] == c and k[1].startswith("lid_m3")) - TOP
    lo, hi = box_of(parts[(c, "lid_nut_0")])
    high = float(hi[2] - lo[2])
    pocket = 5.1  # release.base(): depth of the hexagon from the mounting face
    seat_lo, seat_hi = box_of(parts[(c, "seat_0")])
    seat = float(seat_hi[2] - seat_lo[2])
    start = min(high, high + seat - tip)
    room = pocket - seat - high
    good = bool(room >= 0.25 and start >= 2.0 and abs(seat_lo[2] - TOP) < 1e-4)
    return dict(screw_tip_above_shelf_mm=round(float(tip), 2), nut_height_mm=round(high, 2),
                thread_without_seat_mm=round(float(high-tip), 2), seat_height_mm=round(seat, 2),
                available_engagement_with_seat_mm=round(float(start), 2),
                stack_compression_clearance_mm=round(room, 2), in_place_refit_works_as_drawn=good, ok=good)


def lanes(parts):
    """All ten lanes over the whole line the drum can take in, against every other module and the neighbouring lanes."""
    out, ok, reach = {}, True, {}
    fixed = {k: m for k, m in parts.items() if not (k[0].startswith("coupler_") and moving(k[1]) or k[0].startswith("spring_") and slides(k[1]))}
    for c in P.keys:
        full, near = DRUM[c], 8.0
        series = max(BUDGET[a][c]["series_mm"] for a in ("nominal", "full_wrap", "adverse"))
        # The bare line runs through its own slider, spring and coupler. Its drum, drawn line and drawn sheath are itself.
        own = [f"rack/{kind}:{c}_{q}" for kind in ("flex", "side") for q in ("line", "sheath", "spool", "horn", "servo")]
        for_line, for_body = drop(fixed, *own), drop(fixed, f"coupler_{c}/", f"spring_{c}/")
        body, wire, bodies = (near, None, 0.0), (5.0, None, 0.0), lane_bodies(parts, c)
        reach[c] = [min(box_of(m)[0][0] for m in bodies.values()), max(box_of(m)[1][0] for m in bodies.values())]
        for s in np.linspace(0, full, 9):
            for gap in {0.0, min(series, s)}:
                shift = dict(coupler=s - gap, cage=s - gap, drawbar=s)
                for n, m in bodies.items():
                    body = min(body, (*nearest(m.translate((0, -float(shift[n]), 0)), for_body, near), round(float(s), 1)), key=lambda t: t[0])
                for m in bare_lines(c, float(s), float(gap)):
                    wire = min(wire, (*nearest(m, for_line, 5.0), round(float(s), 1)), key=lambda t: t[0])
        end_wall = R.Y_REST - full - R.Y_IN
        room = S.STROKE - 2 - full if c in P.splay else None
        good = body[0] > 0.5 and wire[0] > 0.1 and end_wall > 1 and (room is None or room > 1)
        ok &= good
        out[c] = dict(drum_travel_mm=round(full, 2), moving_parts_gap=body, bare_line_gap=wire, coupler_left_to_end_wall_mm=round(end_wall, 2),
                      drawbar_left_to_rear_wall_mm=None if room is None else round(room, 2), ok=bool(good))
    side = {f"{a}/{b}": round(reach[b][0] - reach[a][1], 2) for a, b in zip(P.keys, P.keys[1:])}  # x never changes with travel
    return out | {"note": "gap, nearest part, line taken in. 8 means 8 or more", "neighbouring_moving_parts_mm": side, "ok": bool(ok and min(side.values()) > 3)}


def bar_sweep(parts, tubes):
    """The gang bar over its stroke with tabs still under tension or already home, against other modules only."""
    carriage = add(m for k, m in parts.items() if k[0] == "relief" and not k[1].startswith(("rail", "m4")))
    still = {k: m for k, m in parts.items() if k[0] != "relief" and not (k[0].startswith("coupler_") and moving(k[1]))}
    still |= {("sheath", c): t for c, t in tubes.items()}
    rows = [(*nearest(carriage.translate((0, s, 0)), still), round(float(s), 1)) for s in np.linspace(0, G.STROKE, 16)]
    best = min(rows, key=lambda t: t[0])
    return dict(least_gap=best, ok=best[0] > 0.5)


def tools(parts, tubes):
    """Straight drivers onto every screw that joins modules, with the finished bench around them."""
    all_ = parts | {("sheath", c): t for c, t in tubes.items()}
    out = {}

    def test(name, spots, d, z0, z1, less=(), into=all_):
        found = {}
        for x, y in spots:
            for k, v in blocked(Q.rod((x, y, z0), (x, y, z1), d), drop(into, *less)).items():
                found[k] = max(v, found.get(k, 0))
        out[name] = dict(screws=len(spots), driver_mm=d, blocked_by_mm3=found, ok=not found)

    H = list(P.holes())
    pick = lambda part, start: [(x, y) for p, n, x, y, _ in H if p == part and n.startswith(start)]
    outer = [p for p in pick("board", "rack") if abs(p[0]) > 100]
    inner = [p for p in pick("board", "rack") if abs(p[0]) < 100]
    test("rack outer feet, from above", outer, 9.0, 6.3, 160)
    test("rack inner feet, tray fitted", inner, 9.0, 6.3, 160)
    test("rack inner feet, tray out", inner, 9.0, 6.3, 160, less=("rack/tray", "rack/bus_adapter"))
    rails = [(x, y) for x, y in P.posts if abs(x) == 177 and y > 100]
    test("pillar screws, middle row and motor end", [p for p in P.posts if p not in rails], 7.5, TOP + 2.3, 160)
    test("gang rail M4x70", rails, 8.0, TOP + 9.9, 160)
    test("comb feet", pick("board", "guide"), 8.0, 6.8, 160)
    test("stand base", pick("board", "stand"), 8.0, 8.3, 160)
    mounts = pick("shelf", "release")
    test("coupler mounts through the lid, bar parked", mounts, 5.6, TOP + R.MOUNT_SEAT + 1.7, 160)
    test("spring mounts, cage and drawbar out", pick("shelf", "spring"), 5.6, P.z + S.FLOOR - 0.5, 160,
         less=[f"spring_{c}/{n}" for c in P.splay for n in ("cage", "drawbar", "spring", "wheel", "screw", "rod")])
    clamps = [(LANES[c] + S.PINCH[0], P.y_spring + y) for c in P.splay for y in (-2 - S.PINCH[1], -2 - S.CAGE - S.SHOULDER - S.TAIL + S.PINCH[1])]
    test("spring line clamps", clamps, 5.6, P.z + 4.1, 160)
    test("nuts under the board, 12 mm socket", [(x, y) for p, _, x, y, _ in H if p == "board"], 12.0, -60, -16.1, less=("board_bolt", "relief/m4x70"))
    off = drop(all_, "board", "foot", "relief/m4x70")  # shelf assembly on the bench top, before it goes on the board
    test("nuts under the shelf, 9 mm socket, shelf off the board", mounts + pick("shelf", "spring"), 9.0, 0, P.shelf[4] - 2.5, into=drop(off, "coupler_", "spring_"))
    known = {"rack inner feet, tray fitted"}  # desk/README.md step 7 already says inner feet first
    for n in known:
        out[n] |= dict(expected="tray goes in after the inner feet", ok=True)
    return out | {"ok": all(v["ok"] for v in out.values())}


def jacks(parts, tubes):
    """Hex key room at the ten M3 jacks that set the line length. Ø5.5 straight driver, or a 2.5 mm L key (18 + 56)."""
    out, ok = {}, True
    around = drop(parts, "stand/", "rear_comb", "front_comb") | {("sheath", c): t for c, t in tubes.items()}
    around |= {("line", c): Q.rod((x, 1, P.z), (x, P.y_release + 40, P.z), 0.5, 12) for c, x in LANES.items()}
    for c, x in LANES.items():
        x -= K.SCREW_X
        way = Q.rod((x, JACK_FACE + 0.05, P.z), (x, JACK_FACE + 150, P.z), 5.5)
        stops = {k: box_of(way ^ o)[0][1] for k, o in around.items() if hit(way, o) > EPS}
        who = min(stops, key=stops.get) if stops else None
        room = stops[who] - JACK_FACE if stops else 150.0
        y = JACK_FACE - 1.3 + 18 - 1.25  # bend of the key, seated 1.3 deep
        free = [not blocked(Q.rod((x, y, P.z), (x + 56 * cos(radians(a)), y, P.z + 56 * sin(radians(a))), 2.9, 12), around) for a in range(0, 360, 5)]
        leg = not blocked(Q.rod((x, JACK_FACE + 0.05, P.z), (x, y + 1.45, P.z), 2.9, 12), around)
        run = best = 0
        for f in free + free:
            run = run + 1 if f else 0
            best = max(best, min(run, 72))
        swing = max(0, (best - 1) * 5) if leg else 0
        good = room > 100 or swing >= 60
        ok &= good
        out[c] = dict(straight_room_mm=round(float(room), 1), first_obstacle="/".join(who) if who else None, L_key_swing_deg=swing, ok=bool(good))
    return out | {"ok": bool(ok)}


def moves(parts, tubes):
    """Parts that must come off or go on with their neighbours in place. Each is slid along straight steps."""
    all_ = parts | {("sheath", c): t for c, t in tubes.items()}
    out = {}

    def slide(name, who, steps, less=(), expect=None):
        """who: prefixes of what moves; less: what has been taken off first. expect: a reason when it should be blocked."""
        rest = {k: m for k, m in all_.items() if k not in (them := {k for k in all_ if f"{k[0]}/{k[1]}".startswith(tuple(who))})}
        rest, found = drop(rest, *less), {}
        assert them, name
        for step in steps:
            for k in them:
                if not f"{k[0]}/{k[1]}".startswith(tuple(less) or ("-",)):
                    found |= {n: max(v, found.get(n, 0)) for n, v in blocked(all_[k].translate(tuple(map(float, step))), rest).items()}
        ok = bool(found) == bool(expect)
        out[name] = dict(blocked_by_mm3=dict(sorted(found.items(), key=lambda t: -t[1])[:4]), **({"expected": expect} if expect else {}), ok=ok)

    up = lambda *z: [(0, 0, d) for d in z]
    lift = up(0.4, 1, 2, 4, 7, 10, 14, 18, 23, 28, 34, 40, 55)
    c = "index_side"
    plug = [(0, d, 0) for d in np.arange(0.25, 2.51, 0.25)] + [(0, 2.5, d) for d in (1, 3, 5, 8, 11, 14, 18, 25)]
    slide("spring plug out 2.5 mm, then up", [f"spring_{c}/plug"], plug)
    carriage = [f"spring_{c}/{n}" for n in ("cage", "drawbar", "spring", "wheel", "screw", "rod")]
    slide("spring cage and drawbar up, plug out", carriage, lift, less=[f"spring_{c}/plug"])
    lid = [f"coupler_{c}/lid"]
    screws = [f"coupler_{c}/lid_m3", f"coupler_{c}/lid_nut"]
    bar = ["relief/bar", "relief/comb", "relief/shoe", "relief/pin"]
    slide("one coupler lid up, bar parked", [f"{lid[0]}"], lift, less=screws, expect="the bar covers the lids: take it off first, four M3x10 into the shoes")
    slide("one coupler lid up, bar off", [f"{lid[0]}"], lift, less=[*screws, *bar])
    slide("bar with combs up, shoes stay", ["relief/bar", "relief/comb"], lift)
    slide("tray and adapter up between the modules", ["rack/tray", "rack/bus"], up(0.4, 1, 3, 6, 10, 15, 20, 30, 40, 50, 60), less=["rack/tray_bolts"])
    for kind in ("flex", "side"):
        slide(f"{kind} rack module up, tray out", [f"rack/{kind}:"], lift,
              less=["rack/tray", "rack/bus", *(b[0] for b in all_ if b[0].startswith("board_bolt"))])
    shelf = ["shelf", "nut_", "shim", "coupler_", "spring_", "relief/"]
    slide("whole shelf up, tubes out", shelf, up(0.5, 2, 5, 10, 20, 40),
          less=["sheath/", "board_bolt", "relief/m4x70"])
    # A servo while its module stays bolted to the board. desk/README.md lets it drop out below.
    n, k = "rack/flex:ring_flex", "ring_flex"
    whole = [f"{n}_{q}" for q in ("servo", "horn", "spool")]
    gone = ["rack/flex:keeper", "rack/flex:cover", "rack/flex:bar", "rack/flex:fasteners", f"{n}_line", f"{n}_slider", f"{n}_jack", f"{n}_sheath"]
    slide("servo with spool straight down, module on the board", whole, up(-1, -3, -6, -9, -12, -15, -20), less=gone,
          expect="the board is in the way: use the next two moves, or unbolt the module")
    slide("spool with horn up through the deck", [f"{n}_{q}" for q in ("horn", "spool")], lift, less=[*gone, f"{n}_horn_screws"])
    back = [(0, 0, -d) for d in (1, 2, 3)] + [(0, -y, -3) for y in range(3, 60, 3)]
    slide("then servo down 3 mm and out at the back", [f"{n}_servo"], back, less=[*gone, f"{n}_horn", f"{n}_spool"])
    return out | {"ok": all(v["ok"] for v in out.values())}


def axes(parts):
    """The one line axis as each module defines it, and the shelf holes against the module's own holes."""
    ports = K.ports()
    rows = {c: dict(rack=ports[c]["xyz"][::2], coupler=[round(LANES[c], 3), round(TOP + R.AXIS_Z, 3)],
                    **({"spring": [round(LANES[c], 3), round(TOP + P.springs_shim - S.BASE, 3)]} if c in P.splay else {})) for c in P.keys}
    off = max(float(np.hypot(*np.subtract(v, r["rack"]))) for r in rows.values() for v in r.values())
    seat = dict(plug_front_y=round(P.y_spring + 14.0, 2), coupler_face_y=round(P.y_release, 2))
    seat["bare_line_between_mm"] = round(seat["coupler_face_y"] - seat["plug_front_y"], 2)
    seat["left_with_plug_drawn_2.5_mm"] = round(seat["bare_line_between_mm"] - 2.5, 2)
    return dict(worst_offset_mm=round(off, 4), spring_shim_mm=round(P.springs_shim, 3), spring_to_coupler=seat, hand_face_y=P.y1, ok=off < 0.05)


def files():
    """Committed tables and printable STLs against the live source, so that the right parts get cut and printed."""
    out = {"layout.json lines": P.read("layout/layout.json")["lines"] == json.loads(json.dumps(P.report()["lines"])),
           "rack.json ports": P.rack["ports"] == K.ports()}
    fresh = json.loads(json.dumps(R.interface()))
    out["release.json"] = {k: v for k, v in P.release.items() if k != "parts"} == {k: v for k, v in fresh.items() if k != "parts"}
    with (P.HERE / "holes.csv").open() as f:
        rows = [(r["part"], r["use"], float(r["rack_x_mm"]), float(r["rack_y_mm"]), float(r["diameter_mm"])) for r in csv.DictReader(f)]
    out["holes.csv"] = rows == [(a, b, round(float(x), 3), round(float(y), 3), d) for a, b, x, y, d in P.holes()]
    want = {f"release/stl/{n}.stl": lambda n=n: R.printed(n) for n in R.PRINTED}
    want |= {f"relief/stl/{n}.stl": lambda n=n: G.printed(n) for n in G.PRINTED}
    want |= {f"splay/stl/{n}.stl": lambda n=n: S.PRINTED[n]() for n in S.PRINTED}
    want |= {f"layout/stl/{t}_comb.stl": lambda a=(t, *q): B.guide(*a) for t, *q in P.slides}
    for n, make in want.items():
        m = tm.load_mesh(P.HW / n)
        out[n] = bool(m.is_watertight and abs(m.volume / make().Volume() - 1) < 0.004)
    return out | {"ok": all(out.values())}


# ---------------------------------------------------------------- run
CHECKS = dict(axes=axes, static=static_pairs, gaps=gaps, bolts=bolts, lid_nuts=lid_nuts, lanes=lanes, gang_bar=bar_sweep, tools=tools, jacks=jacks, moves=moves, files=files)


def run(name, raw=None):
    parts, old = bench(raw) if raw else ({}, {})
    have = dict(parts=parts, old=old)
    fn = CHECKS[name]
    need = fn.__code__.co_varnames[:fn.__code__.co_argcount]
    if "tubes" in need:
        have["tubes"] = Q.sheaths(1.0)
    if "coils" in need:
        have["coils"] = Q.sheaths(COIL_MAX / 2)
    return fn(**{n: have[n] for n in need})


def main():
    out = {"status": "Rigid nominal CAD only. Nothing printed, assembled, pulled or powered."}
    with ProcessPoolExecutor(6) as pool:
        table = pool.submit(run, "files")
        raw = Q.build(pool)
        jobs = {n: table if n == "files" else pool.submit(run, n, raw) for n in CHECKS}
        out |= {n: j.result() for n, j in jobs.items()}
    good = {n: out[n]["ok"] for n in CHECKS}
    out["all_ok"] = all(good.values())
    (HERE / "report.json").write_text(json.dumps(out, indent=1, default=lambda o: o.item()) + "\n")
    for n, v in good.items():
        print("ok  " if v else "FAIL", n)
        if not v:
            print("     ", json.dumps({k: r for k, r in out[n].items() if not (isinstance(r, dict) and r.get("ok"))}, default=str)[:3000])
    return not out["all_ok"]


if __name__ == "__main__":
    sys.exit(main())
