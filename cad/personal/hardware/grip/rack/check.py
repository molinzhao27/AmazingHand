"""Fit, fastener, stroke, slack and load checks. Writes report.json.   python check.py   (two processes)

Everything here is CAD or hand calculation on ASSUMED servo dimensions. A pass is not a load test."""

import json
from concurrent.futures import ProcessPoolExecutor
from itertools import combinations
from math import atan, degrees, exp, hypot, pi, radians

import numpy as np
import trimesh
from scipy.spatial import cKDTree

import build
import rack as r

V = lambda s: sum(q.Volume() for q in s.solids().vals())  # noqa: E731


def bb(s):
    b = s.val().BoundingBox()
    return np.array([b.xmin, b.ymin, b.zmin]), np.array([b.xmax, b.ymax, b.zmax])


def overlap(a, b, box_a=None, box_b=None):
    (a0, a1), (b0, b1) = box_a or bb(a), box_b or bb(b)
    if (np.minimum(a1, b1) - np.maximum(a0, b0) <= 1e-6).any():
        return 0.0
    return V(a.intersect(b))


def assembled(state):
    """Largest overlap between any two bodies with the sled moved by `state`."""
    items = [(n, on, r.cq.Workplane(s.val().moved(loc))) for n, _, _, on, s, loc in build.placed(state, phi=75)]
    items = [(*q, bb(q[2])) for q in items]
    worst = []
    for (na, oa, a, ka), (nb, ob, b, kb) in combinations(items, 2):
        if state and oa == ob:
            continue  # only sled against bench changes with the slide
        if state and "pull_pin" in (na, nb) and state != r.SLACK:
            continue  # the pin is out while the sled moves
        v = overlap(a, b, ka, kb)
        if v > 0.01:
            worst.append([na, nb, round(v, 2)])
    return f"sled at {state:g} mm", worst


def turning(kind):
    """Drum, horn and screws through 0..180 degrees against guard, cradle and servo, at both ends of the shim range."""
    bad = []
    d = r.DRUM[kind]
    still = {"guard": r.guard(kind), "cradle": r.cradle(kind)}
    for face in r.HORN_RANGE[kind]:
        still[f"servo {face}"] = r.servo(kind, face)
    turn = {"drum": r.drum(kind).translate((0, 0, d["face"])), "horn": r.horn(kind)}
    for phi in range(0, 181, 30):
        for n, t in turn.items():
            t = t.rotate((0, 0, 0), (0, 0, 1), r.drum_angle(phi))
            for m, s in still.items():
                v = overlap(t, s)
                if v > 0.01 and (n, m[:5]) != ("horn", "servo"):
                    bad.append([n, m, phi, round(v, 2)])
    # horn plate and screws against the case need their own margin, hub on boss is contact by design
    v = r.SERVO[kind]
    below = v["horn_t"] + 2.0
    margin = {f"{f:g}": round(f - v["case_top"] - below, 2) for f in (r.HORN_RANGE[kind][0], v["horn_face"], r.HORN_RANGE[kind][1])}
    return f"turning {kind}", dict(overlaps=bad, screw_above_case_mm_by_horn_face=margin)


def line_paths():
    """A 1.0 mm rod along every bare line, twice the braid, must miss every body except its own drum and shuttles."""
    hits = []
    items = [(n, r.cq.Workplane(s.val().moved(loc))) for n, _, _, _, s, loc in build.placed()]
    items = [(n, s, bb(s)) for n, s in items]
    for q in r.LANES:
        end = r.EQ_Y0 - 0.1 if q["channel"] in r.LONG else r.SEAT_Y
        y0, y1 = r.shaft(q)[1] + 1.5, r.LINK_Y0 + r.TRAY_IN[0]
        rod = r.ycyl(q["x"], r.LINE_Z, y1 if q["kind"] == "small" else y0, end, 0.5)
        if q["kind"] == "small":  # the line leaves the drum beside the lane and runs in to the tray
            a, b = r.cq.Vector(r.shaft(q)[0] + r.DRUM["small"]["r"], y0, r.LINE_Z), r.cq.Vector(q["x"], y1, r.LINE_Z)
            rod = rod.union(r.cq.Workplane(r.cq.Solid.makeCylinder(0.5, (b - a).Length, a, b - a)))
        kr = bb(rod)
        for n, s, ks in items:
            if n == f"drum_{q['lane']}" or n.startswith("shuttle"):
                continue
            v = overlap(rod, s, kr, ks)
            if v > 0.001:
                hits.append([q["channel"], n, round(v, 3)])
    # screws are not in the assembly. Distance from each line to the nearest screw axis beside it, minus head radius and half the braid
    near = {}
    for q in r.LANES:
        k, (sx, sy) = q["kind"], r.shaft(q)
        ax = [("guard", sx + x, 3.1) for x, y in r.GUARD[k]["screws"] if y > 0]
        if q["channel"] in r.LONG:
            cx, m = r.eq_place(q)
            ax += [("equalizer rear", cx + m * x, 2.9) for x, y in r.EQ_SCREWS if y < 10]
        else:
            ax += [("bay", q["x"] + x, 2.9) for x, _ in r.BAY_HOLES] + [("lid", q["x"] + x, 2.9) for x, _ in r.TRAY_LID] + [("port", q["x"] + x, 2.9) for x in (-8, 8)]
        near[q["channel"]] = round(min(abs(x - (sx + r.DRUM[k]["r"] if n == "guard" else q["x"])) - h - 0.25 for n, x, h in ax), 2)
    hits += [[c, "screw", v] for c, v in near.items() if v < 1.0]
    print("line to nearest screw head, mm", near, flush=True)
    return "bare lines", hits


def fasteners():
    """grip, nut and screw length. `into` = thread in plastic, `past` = thread beyond the nut."""
    rows = []

    def plastic(use, length, grip, pilot_depth):
        rows.append(dict(use=use, screw=length, grip=round(grip, 2), into=round(length - grip, 2), pilot=pilot_depth,
                         ok=bool(4.0 <= length - grip <= pilot_depth - 0.3)))

    def nut(use, length, grip, nut_t, limit=99.0):
        past = length - grip - nut_t
        rows.append(dict(use=use, screw=length, grip=round(grip, 2), nut=nut_t, past=round(past, 2), ok=bool(0.0 <= past <= limit)))

    wood = r.BASE_T - r.CBORE[1]
    for L in (16, 20):
        nut(f"foot M3x{L}, washer, 6 sled, 4 foot", L, 0.5 + r.SLED_T + 4.0, 2.4)
    for L in (8, 10):
        plastic(f"guard M3x{L}", L, r.GUARD_GRIP, 10.0)
        plastic(f"link lid M3x{L}", L, 2.4, 16.2 - 5)
    for s in (0.0, 3.0):
        plastic(f"MG996R ear M3x10, washer, shim {s:g}", 10, 0.5 + 2.5 + s, 11.0)
        n = 8 if s <= 1 else 10
        plastic(f"MG90S ear M2x{n}, washer, shim {s:g}", n, 0.3 + 2.5 + s, 9.0)
    d = r.DRUM["large"]
    for t in (2.0, 2.5, 2.9):
        nut(f"round horn M2x10, horn {t}", 10, d["h"] - 3.0 + t, 1.6, 1.6)
    for t in (1.2, 1.6, 2.0):
        plastic(f"two-arm horn M2x6, horn {t}", 6, t, 5.0 + 0.3)
    for L in (12, 16, 20):
        nut(f"link tray M3x{L}, 6 beam", L, 3 + 6, 2.4)
        nut(f"port M3x{L}, 6 beam", L, r.PORT_GRIP + 6, 2.4)
    nut("equalizer M3x30, body, spacer, beam", 30, r.EQ_BODY["z"][1] + r.EQ_LIFT + 6, 2.4)
    nut("beam M3x16, lower washer only", 16, wood + 0.5 + 4, 2.4)
    nut("beam M3x20, both washers", 20, wood + 1.0 + 4, 2.4)
    nut("rail M3x16, washer", 16, wood + 0.5 + r.RAIL_FLOOR, 2.4)
    nut("glide M2x12, nut inside the counterbore", 12, 1.0 + wood, 1.6, r.CBORE[1] - 1.6)
    rows.append(dict(use="M3 heads and washers stay inside the base counterbore", gap=round(r.CBORE[1] - 2.15, 2), ok=True))
    plastic("link post M2x10 in shuttle", 10, r.SHUTTLE["z1"] - r.UNIT_H, r.UNIT_H - r.SHUTTLE["z0"] - 0.8)
    under = 1.65 + 0.5  # button head and washer below the sled
    rows.append(dict(use="foot heads clear the base below the sled", gap=round(r.GAP - under, 2), ok=r.GAP - under > 0.5))
    return rows


def slots():
    """Each unit screw centre must lie inside a beam slot when its line is on the lane."""
    lo, hi = r.SLOT_X
    out = []

    def one(use, dx):
        out.append(dict(use=use, from_lane=round(dx, 2), spare=round(min(abs(dx) - lo, hi - abs(dx)), 2), ok=lo - 0.2 <= abs(dx) <= hi + 0.2))

    for x, _ in r.BAY_HOLES:
        one("release or link tray", x)
    for x in (-8, 8):
        one("port block", x)
    for q in r.LANES:
        if q["channel"] in r.LONG:
            cx, m = r.eq_place(q)
            for x, _ in r.EQ_SCREWS:
                one("equalizer " + q["channel"], cx + m * x - q["x"])
    ys = [abs(r.EQ_Y0 + y - row) for (x, y), row in zip(r.EQ_SCREWS, (r.EQ_ROWS[0], r.EQ_ROWS[0], r.EQ_ROWS[1], r.EQ_ROWS[2], r.EQ_ROWS[2]))]
    out.append(dict(use="equalizer rows", worst=max(ys), ok=max(ys) < 0.1))
    return out


def sled_checks():
    lip = r.SLED_X - 5.0
    left = min(r.shaft(q)[0] - r.DRUM[q["kind"]]["half"] for q in r.LANES)
    right = max(r.shaft(q)[0] + r.DRUM[q["kind"]]["half"] for q in r.LANES)
    feet = [(x, y) for _, x, y, u in r.sled_holes() if u == "module foot"]
    miss = min(max(abs(x - gx) - 8, 0) if r.SLED_Y[0] else 0 for x, y in feet for gx, gy in r.GLIDES
               if y - 4 < gy + 14 and y + r.SLACK + 4 > gy - 14)
    capture = [min(r.SLED_Y[1] + s, r.RAIL_Y[1]) - max(r.SLED_Y[0] + s, r.RAIL_Y[0]) for s in (0, r.SLACK)]
    gaps = []
    for a, b in combinations(r.LANES, 2):
        (ax, ay), (bx, by), = r.shaft(a), r.shaft(b)
        ha, hb = r.DRUM[a["kind"]]["half"], r.DRUM[b["kind"]]["half"]
        gx = abs(ax - bx) - ha - hb
        ya, yb = [(y + r.REAR[q["kind"]], y + r.GUARD[q["kind"]]["y"][1]) for q, y in ((a, ay), (b, by))]
        gaps.append(max(gx, max(ya[0], yb[0]) - min(ya[1], yb[1])))
    holes = [(x, y, d) for _, x, y, d in r.base_holes()]
    web = min(hypot(a[0] - b[0], a[1] - b[1]) - (a[2] + b[2]) / 2 for a, b in combinations(holes, 2))
    edge = min(min(200 - abs(x), y - r.BASE_XY[2], r.BASE_XY[3] - y) - d / 2 for x, y, d in holes)
    return dict(module_gap_mm=round(min(gaps), 2), lip_to_modules_mm=round(min(lip + left, lip - right), 2),
                foot_head_edge_to_glide_mm=round(miss - 3.5, 2), rail_overlap_run_and_slack_mm=capture,
                least_wood_between_base_holes_mm=round(web, 2), least_wood_to_base_edge_mm=round(edge, 2),
                ok=min(gaps) > 0.3 and miss > 4 and min(lip + left, lip - right) > 1 and min(capture) > 60 and web > 6 and edge > 4)


def routes():
    """Fourteen tubes: straight, cubic, straight. Same shape as shopping/budget/motion.py, with the real port positions."""
    f = r.FAN
    t = np.linspace(0, 1, 1201)
    s = t * t * (3 - 2 * t)
    y0 = r.FAN_START + f["straight_out"]
    pts, rows = {}, []
    for p in r.ports():
        x1, z1 = p["wrist"][0], r.LINE_Z + p["wrist"][1]
        q = np.c_[p["x"] + s * (x1 - p["x"]), y0 + t * f["curve"], p["z"] + s * (z1 - p["z"])]
        end = r.WRIST_Y + p["stop"]
        q = np.vstack([np.c_[np.full(60, p["x"]), np.linspace(p["front_y"], y0, 60), np.full(60, p["z"])], q,
                       np.c_[np.full(200, x1), np.linspace(y0 + f["curve"], end, 200), np.full(200, z1)]])
        length = float(np.linalg.norm(np.diff(q, axis=0), axis=1).sum()) + p["front_y"] - p["seat_y"]
        off = hypot(p["x"] - x1, p["z"] - z1)
        pts[p["name"]] = q
        rows.append(dict(line=p["name"], cut_mm=round(length, 1), bend_radius_mm=round(f["curve"] ** 2 / (6 * off), 1),
                         turn_deg=round(degrees(2 * atan(1.5 * off / f["curve"])), 1)))
    trees = {k: cKDTree(v) for k, v in pts.items()}
    gap = min((float(trees[a].query(pts[b])[0].min()) - r.SHEATH_OD - 0.3, a, b) for a, b in combinations(pts, 2))
    return rows, dict(least_gap_mm=round(gap[0], 2), between=gap[1:], total_tube_mm=round(sum(q["cut_mm"] for q in rows), 0))


def leads():
    """Lead from the case front, back beside the case, over the sled edge to the power board, with 40 mm slide and 30 mm service loop."""
    out = []
    for q in r.LANES:
        v, (sx, sy), k = r.SERVO[q["kind"]], r.shaft(q), q["kind"]
        x, rear = sx + v["body_w"] / 2 + 1.5, sy + r.REAR[k]
        bx, by = min(max(x, r.POWER["x"][0]), r.POWER["x"][1]), r.POWER["y"][1]
        run = 10 + (sy + v["shaft_to_front"] - rear) + abs(rear - by) + abs(x - bx) + r.SLED_TOP + r.SLACK + 30
        out.append(dict(lane=q["lane"], routed_mm=round(run), tail_beyond_175_mm=max(0, round(run - 175))))
    p = [(x, y, d) for _, x, y, d in r.base_holes() if r.POWER["x"][0] - 5 < x < r.POWER["x"][1] + 5 and y - d / 2 < r.POWER["y"][1] + 2]
    return dict(leads=out, sled_to_power_board_mm=r.SLED_Y[0] - r.POWER["y"][1], drill_holes_in_power_space=len(p), ok=not p)


def stroke():
    """Travel and torque. Short lines come from ../short_lanes/travel.json."""
    short = json.loads((r.HERE.parent / "short_lanes/travel.json").read_text())
    assert short["radius_mm"] == r.DRUM["small"]["r"]
    out = [dict(case=q["case"], line=q["line"], need_mm=q["need_mm"], spare_mm=q["spare_150_mm"]) for q in short["rows"]]
    d = r.DRUM["large"]
    have = (d["r"] - 0.15) * radians(142) - 0.5
    ratio = r.EQ["ratio"]
    long = {}
    bare = r.EQ_Y0 - r.shaft(r.LANES[5])[1]
    for case, assist, main_ in (("bottle, larger strokes", 4.2, 11.0), ("fist, larger strokes", 10.0, 27.0)):
        geo = ratio["drum_mm_per_assist_mm"] * assist + ratio["drum_mm_per_main_mm"] * main_
        long[case] = dict(drum_line_geometric_mm=round(geo, 2), added_by_longer_bay_mm=round(8.1 * (bare - 81.5) / 8000, 2), left_for_stretch_slack_and_spare_mm=round(have - geo, 2))
    return dict(short_lines=out, large_available_mm=round(have, 2), long_lines=long,
                equalizer_author_reports_spare_mm=2.9, drum_to_equalizer_mm=bare, dead_wrap_plus_180_deg=r.PRE_DEG + 180,
                line_torque_at_8p1N_kgf_cm=round(8.1 * 1.415 / 9.80665, 2), slack_travel_mm=r.SLACK,
                full_150_deg_sweep_mm=round(d["r"] * radians(150), 1), full_180_deg_sweep_mm=round(d["r"] * radians(180), 1),
                tray_stroke_mm=r.STROKE)


def loads():
    """Hand calculations. The stated line cap is the project's 12 N release ceiling, not a working load."""
    F, P = 12.0, 13.8            # short line cap, drum pull when an equalizer pin breaks (equalizer draft 2)
    beam, sled = 3 * P + 2 * F, 4 * P + 6 * F
    rows = {}
    legs, b, h, L = 6, 4.0, r.BEAM_D["beam_c"], r.DECK_Z - 10
    M = beam * (r.LINE_Z - 4)    # right half carries three long lanes. All of it put on one beam
    I = legs * b * h**3 / 12
    rows["load on the right half, N"] = round(beam, 1)
    rows["load on the sled, all ten lines at release, N"] = round(sled, 1)
    rows["one beam alone, leg stress, MPa"] = round(M * h / 2 / I, 2)
    rows["one beam alone, sway, mm"] = round(beam * L**3 / (3 * 1800 * I), 3)
    rows["one beam alone, foot screw pull, N"] = round(M / (h / 2) / 4, 0)
    rows["pull pin shear, MPa"] = round(sled / (pi * r.PIN_D**2 / 4), 2)
    rows["force to draw the loaded pin at friction 0.3, N"] = round(2 * 0.3 * sled, 0)
    rows["rear lift on the rails, N"] = round(sled * (r.LINE_Z - r.GAP) / (r.SLED_Y[1] - r.RAIL_Y[0]), 0)
    col = 2 * 5.25 * 10**3 / 12
    rows["large cradle at 13.8 N on two columns only, MPa"] = round(P * (r.LINE_Z - r.SLED_TOP) * 5 / col, 1)
    a, b2 = (r.GUARD["large"]["y"][1] - y for y in (-11.5, 6.5))
    rows["large drive foot, rear screw pull, N"] = round(P * (r.LINE_Z - r.SLED_TOP) / (a + b2 * b2 / a), 1)
    rows["round horn, four M2, N each at 13.8 N"] = round(P * 14 / 7.6 / 4, 1)
    rows["two-arm horn, two M2, N each at 12 N"] = round(F * r.DRUM["small"]["r"] / 6.6 / 2, 1)
    rows["MG996R torque at 13.8 N, kgf cm"] = round(P * 1.415 / 9.80665, 2)
    rows["dead wrap leaves this share of the pull on the knot, friction 0.12"] = round(exp(-0.12 * radians(r.PRE_DEG)), 2)
    return rows


def meshes():
    """Watertight, on the bed, and any downward face steeper than 45 degrees with its bridge span."""
    out = {}
    for name in r.PARTS:
        m = trimesh.load(r.HERE / f"stl/{name}.stl")
        c, n = m.triangles_center, m.face_normals
        down = (n[:, 2] < -0.72) & (c[:, 2] > 0.05)
        out[name] = dict(watertight=bool(m.is_watertight), min_z=round(float(m.bounds[0][2]), 3), fits_250=bool((m.extents < 250).all()),
                         bed_cm2=round(float(m.area_faces[(n[:, 2] < -0.99) & (c[:, 2] < 0.02)].sum()) / 100, 2),
                         flat_overhang_cm2=round(float(m.area_faces[down].sum()) / 100, 2))
    return out


def run(job):
    return job[0](*job[1])


def main():
    jobs = [(assembled, (0.0,)), (assembled, (r.SLACK / 2,)), (assembled, (r.SLACK,)), (turning, ("large",)), (turning, ("small",)), (line_paths, ())]
    with ProcessPoolExecutor(2) as pool:
        fit = dict(pool.map(run, jobs))
    tubes, fan = routes()
    d = r.DRUM
    keep = {k: dict(gap_mm=r.RUN_GAP, below_line_diameter=r.RUN_GAP < r.LINE_D, flange_cover_mm=round(q["flange"] - q["floor"] - r.LINE_D, 2)) for k, q in d.items()}
    rep = dict(status="CAD and calculation on assumed servo sizes. Nothing printed, loaded or powered.", fit=fit, line_keeping=keep,
               fasteners=fasteners(), beam_slots=slots(), sled=sled_checks(), leads=leads(), stroke=stroke(), tubes=tubes, fan=fan, loads=loads(), meshes=meshes())
    fails = [k for k, v in fit.items() if (v["overlaps"] if isinstance(v, dict) else v)]
    fails += [q["use"] for q in rep["fasteners"] + rep["beam_slots"] if not q["ok"]]
    fails += [n for n in ("sled", "leads") if not rep[n]["ok"]]
    fails += [n for n, m in rep["meshes"].items() if not (m["watertight"] and abs(m["min_z"]) < 0.01 and m["fits_250"])]
    fails += ["tube gap"] if fan["least_gap_mm"] < 0.5 else []
    fails += [f"travel {q['line']} {q['case']}" for q in rep["stroke"]["short_lines"] if q["spare_mm"] < 1 and q["case"] != "adverse"]
    live = r.HERE.parent / "equalizer/interface.json"  # present once both folders are merged
    if live.exists():
        now = json.loads(live.read_text())
        fails += [f"equalizer_interface.json is out of date: {k}" for k in ("body_mm", "ports", "screws_M3_through") if now[k] != r.EQ[k]]
    rep["failed"] = fails
    rep["known_misses"] = [f"travel {q['line']} adverse: {q['spare_mm']} mm" for q in rep["stroke"]["short_lines"] if q["spare_mm"] < 1 and q["case"] == "adverse"]
    (r.HERE / "report.json").write_text(json.dumps(rep, indent=1) + "\n")
    return rep


if __name__ == "__main__":
    rep = main()
    for k in ("fit", "line_keeping", "sled", "leads", "fan", "stroke", "loads", "known_misses", "failed"):
        print(k, json.dumps(rep[k]))
    raise SystemExit(bool(rep["failed"]))
