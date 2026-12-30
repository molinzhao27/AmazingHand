"""How far can the desk drums really turn? Measured on the rack's printed STLs, checked against the desk budget.

Run:  python check.py [BUDGET.json]    writes report.json, exits 1 on any failed check
The optional file replaces ../layout/budget.json, to test a new drum radius before that budget is regenerated.
Unpowered geometry only: mm and degrees. Nothing here is a controller setting or a load rating.

Wrap angle W: how much line lies on the drum, from the line's exit tangent back to the knot, clockwise from above.
Paying out makes W smaller, winding in makes it larger. The drum's middle position is W0.
"""

import json
import sys
from math import cos, degrees, hypot, pi, radians, sin
from pathlib import Path

import numpy as np
import trimesh as tm
from shapely.geometry import Point, Polygon

HERE = Path(__file__).resolve().parent
HW = HERE.parent
sys.path.insert(0, str(HW / "desk"))
import rack as R  # noqa: E402

BUDGET = json.loads((Path(sys.argv[1]) if len(sys.argv) > 1 and __name__ == "__main__" else HW / "layout/budget.json").read_text())["channels"]
TAUT = json.loads((HW / "wear/trial.json").read_text())["lines"]  # stroke of a taut line over the rounded trial rims
LAYOUT = json.loads((HW / "layout/layout.json").read_text())["lines"]
PORTS = json.loads((HW / "desk/rack.json").read_text())["ports"]
MOTION = json.loads((HW / "assembly/interference.json").read_text())["range_relative_rest_mm"]
COUPLER = json.loads((HW / "release/release.json").read_text())["travel"]["useful"]

TURN = 4096  # output-shaft steps per turn, used only to translate the rack's +-1300 into degrees
WINDOWS = json.loads((HW / "layout/windows.json").read_text())
HALF = WINDOWS["half_turn_counts"]
W0 = WINDOWS["center_wrap_deg"]
W_MIN = 60.0  # dead wrap the rack already insists on, desk/check_rack.py
TOOTH = 3.6 / 2  # 25-tooth spline and four horn holes together index in 3.6 deg steps
READ = {"flex": 2.0, "side": 3.0}  # I: reading the paper dial by eye, deg
CORE_TOL, LINE_RANGE = 0.1, (0.4, 0.6)  # I: printed core radius; line diameter accepted in drive/README.md
MIDDLE_NEED = 31.4  # 26.6 mm taut middle stroke with rounded rims, plus line losses
FULL_STROKE = 35.4  # D: most line the window may move, on the largest drum and the thickest line
BED_IN = 0.5  # I: knot settling, same allowance as splay/README.md


def polygon(mesh, z):
    """Cross-section as shapely, holes included."""
    out = Polygon()
    for p in mesh.section([0, 0, 1], [0, 0, z]).discrete:
        out = out.symmetric_difference(Polygon(p[:, :2]).buffer(0))
    return out


def rings(poly):
    parts = poly.geoms if poly.geom_type == "MultiPolygon" else [poly]
    return [Polygon(r) for p in parts for r in p.interiors]


def installed(stem):
    """A rack STL moved from the print bed back to where it sits, z = 0 on the desk."""
    make, turn, _ = {**R.PRINTS, **R.CELL}[stem]
    src = make()
    b = (src if turn is None else src.rotate(*turn)).val().BoundingBox()
    m = tm.load_mesh(HW / "desk/stl" / f"{stem}.stl")
    m.apply_translation([(b.xmin + b.xmax) / 2, (b.ymin + b.ymax) / 2, b.zmin])
    if turn is not None:
        m.apply_transform(tm.transformations.rotation_matrix(radians(-turn[2]), turn[1]))
    b = src.val().BoundingBox()
    assert m.is_volume and np.allclose(m.bounds, [[b.xmin, b.ymin, b.zmin], [b.xmax, b.ymax, b.zmax]], atol=0.03), stem
    return m


def turned(x, y, deg):
    c, s = cos(radians(deg)), sin(radians(deg))
    return c * x - s * y, s * x + c * y


def drum(kind):
    """Radii, notch and pocket, read from the spool STL."""
    m = tm.load_mesh(HW / "desk/stl" / f"spool_{kind}.stl")
    mid = R.FLANGE_T + R.GROOVE / 2
    core = max(hypot(*p) for p in polygon(m, R.FLANGE_T + 0.3).exterior.coords)
    small = lambda z, d: [h for h in rings(polygon(m, z)) if abs(2 * (h.area / pi) ** 0.5 - d) < 0.06]
    holes, pockets = small(9.2, 1.4), small(11.0, 3.0)
    assert len(holes) == len(pockets) == 2 and abs(core + R.LINE / 2 - R.KINDS[kind]["pitch"]) < 0.01
    # outline inside the groove shows the open notch: angle it takes out of the core
    ring = polygon(m, mid).exterior
    open_ = [a for a in range(3600) if ring.distance(Point(*turned(core, 0, a / 10))) > 0.02]
    hole = min(holes, key=lambda h: abs(degrees(np.arctan2(h.centroid.y, h.centroid.x)) - 45))
    return dict(mesh=m, core=core, hole=hole, notch_deg=len(open_) / 20,
                pocket_r=float(np.mean([hypot(p.centroid.x, p.centroid.y) for p in pockets])),
                pocket_d=2 * (pockets[0].area / pi) ** 0.5)


def wind_limit(d, line, taut):
    """Largest W before the line coming in touches the line rising out of the notch.

    The incoming line runs along +y at x = core + line/2. The riser may sit anywhere its hole allows, or, when
    taut, against the side it is pulled to."""
    pts = np.array(d["hole"].buffer(-line / 2).exterior.coords)
    x, y = turned(pts[:, 0], pts[:, 1], -45)  # hole centre now on +x
    if taut:
        keep = y > y.max() - 0.02
        x, y = x[keep], y[keep]
    for w in np.arange(360, 200, -0.1):  # hole centre at angle 360 - w ahead of the tangent point
        px, _ = turned(x, y, 360 - w)
        if (d["core"] + line / 2 - px).min() >= line:
            return round(float(w), 1)
    raise AssertionError("no limit found")


def fixed_parts(kind):
    """Everything the turning drum can meet, moved so that the drum axis is x = y = 0 (second channel)."""
    x = R.shafts(kind, R.N)[1]
    out = {n: installed(f"{n}_{kind}" if n in ("bar", "cover") else f"keeper_{kind}_{n[7:]}")
           for n in ("bar", "cover", "keeper_front", "keeper_rear")}
    for m in out.values():
        m.apply_translation([-x, 0, 0])
    return out


def sweep(kind, d, parts, lo, hi):
    """Turn the STL spool with a knot in its pocket past the fixed STLs. Overlap in mm3 at three horn heights."""
    floor = R.SPOOL_H - 1.4
    result, fixed = {}, list(parts.values())
    for knot in (1.4, 2.0, 2.2, 3.0):
        worst = 0.0
        cyl = tm.creation.cylinder(radius=d["pocket_d"] / 2 - 0.1, height=knot - 0.02, sections=32)
        cyl.apply_translation([d["pocket_r"], 0, floor + 0.01 + (knot - 0.02) / 2])
        for dz in (-R.HORN_TOP_TOL, 0, R.HORN_TOP_TOL):
            for w in np.linspace(lo, hi, 15):
                k = cyl.copy().apply_transform(tm.transformations.rotation_matrix(-radians(w), [0, 0, 1]))
                s = d["mesh"].copy().apply_transform(tm.transformations.rotation_matrix(-radians(w + 45), [0, 0, 1]))
                for a in ((k, s) if knot == 1.4 else (k,)):
                    a.apply_translation([0, 0, R.Z_SPOOL + dz])
                    for f in fixed:
                        worst = max(worst, tm.boolean.intersection([a, f], engine="manifold").volume)
        result[f"{knot} mm"] = round(worst, 3)
    return result


def line_clearance(kind, d, parts, lo, hi):
    """Smallest gap between a 0.5 mm line on its real path and every fixed part, from drum to slider stop."""
    pitch = R.KINDS[kind]["pitch"]
    slider = installed("slider")
    slider.apply_translation([pitch, R.BAR_Y + R.BAR_T + R.GAP_MID, 0])
    y1 = R.BAR_Y + R.BAR_T + R.GAP_MID + 3.4
    a = -np.radians(np.arange(0, hi, 1.0))
    path = np.vstack([np.c_[pitch * np.cos(a), pitch * np.sin(a), 0 * a], np.c_[[(pitch, y, 0) for y in np.arange(0, y1, 0.25)]]])
    out = {}
    for n, m in {**parts, "slider": slider}.items():
        gaps = []
        for dz in (-R.HORN_TOP_TOL, 0, R.HORN_TOP_TOL):
            q = path + [0, 0, R.Z_LINE]
            q[: len(a), 2] += dz  # the wrap follows the drum, the exit is fixed by the slider
            gaps.append(tm.proximity.closest_point(m, q)[1].min() - R.LINE / 2)
        out[n] = round(float(min(gaps)), 2)
    return out


def slack_gaps(kind, d, parts):
    """Gap above and below the keeper that a slack line would have to squeeze through, against horn height."""
    out = {}
    k = R.KINDS[kind]
    front = parts["keeper_front"]
    for dz in (-R.HORN_TOP_TOL, 0.0, R.HORN_TOP_TOL):
        zs = R.Z_SPOOL + dz
        below = front.bounds[0, 2]
        under = tm.proximity.closest_point(front, [[-(k["keeper"] + 0.8) * cos(1.2), (k["keeper"] + 0.8) * sin(1.2), zs + R.FLANGE_T]])[1][0]
        cone = [[-(k["core"] + t) * cos(1.2), (k["core"] + t) * sin(1.2), zs + R.FLANGE_T + R.GROOVE + t] for t in np.linspace(0, R.CONE, 60)]
        out[f"{dz:+.1f}"] = {"below": round(float(under), 2), "above": round(float(tm.proximity.closest_point(front, cone)[1].min()), 2)}
        assert below < zs + R.FLANGE_T + R.GROOVE
    return out


def room(kind, half, need):
    """Range in degrees and mm, and what is left of it over `need` before and after the known losses."""
    k = R.KINDS[kind]
    deg = 2 * half * 360 / TURN
    small = k["core"] - CORE_TOL + LINE_RANGE[0] / 2
    large = k["core"] + CORE_TOL + LINE_RANGE[1] / 2
    lost = 2 * (TOOTH + READ[kind])  # an off-centre stroke costs its error at both ends
    usable = small * radians(deg - lost) - BED_IN
    return dict(half_steps=half, range_deg=round(deg, 1), line_mm=round(k["pitch"] * radians(deg), 2),
                line_mm_low_high=[round(small * radians(deg), 2), round(large * radians(deg), 2)],
                left_nominal_mm=round(k["pitch"] * radians(deg) - need, 2), left_after_losses_mm=round(usable - need, 2))


def need_mm(c):
    """Desk budget, with the finger's drawn stroke swapped for the longer taut one where that is known."""
    b = BUDGET["nominal"][c]
    return max(b["upper_mm"], b["upper_mm"] - b["geometric_mm"] + TAUT[c]["preset_stroke_mm"]["rounded"], MIDDLE_NEED if c == "middle_flex" else 0)


def main():
    out, ok = {"status": "Geometry of STL files and calculated budget. Nothing printed, turned or measured.",
               "wrap_angle": "deg of line on the drum from exit tangent to knot, clockwise from above"}, {}
    for kind in ("flex", "side"):
        d, parts = drum(kind), fixed_parts(kind)
        limits = {f"{t} mm line": {"any_riser_position": wind_limit(d, t, False), "taut": wind_limit(d, t, True)} for t in (0.4, 0.5, 0.6)}
        top = min(v["any_riser_position"] for v in limits.values())
        half_deg = HALF[kind] * 360 / TURN
        lo, hi = W0[kind] - half_deg, W0[kind] + half_deg
        err = TOOTH + READ[kind]
        turning = sweep(kind, d, parts, W_MIN, top)
        clear = line_clearance(kind, d, parts, W_MIN, top)
        slack = 2 * (R.KINDS[kind]["keeper"] - R.LINE / 2 - R.KINDS[kind]["pitch"]) / 2
        out[kind] = {
            "stl": {"core_radius": round(d["core"], 3), "line_radius": round(d["core"] + R.LINE / 2, 3), "notch_half_angle_deg": round(d["notch_deg"] / 2, 1),
                    "riser_hole_radius_from_axis": round(hypot(d["hole"].centroid.x, d["hole"].centroid.y), 2), "pocket_diameter": round(d["pocket_d"], 2)},
            "half_steps": HALF[kind], "wind_limit_deg": limits, "wrap_allowed_deg": [W_MIN, top], "middle_deg": W0[kind],
            "recommended_wrap_deg": [round(lo, 1), round(hi, 1)], "with_setting_error_deg": [round(lo - err, 1), round(hi + err, 1)],
            "knot_overlap_mm3_by_height": turning, "line_gap_to_fixed_parts_mm": clear,
            "slack_gap_mm_by_horn_height": slack_gaps(kind, d, parts),
            "slack_the_groove_holds_mm": [round(slack * radians(lo), 2), round(slack * radians(hi), 2)],
        }
        ok[f"{kind} range with setting error stays inside the allowed wrap"] = lo - err >= W_MIN and hi + err <= top
        ok[f"{kind} spool and a 2.0 mm knot clear every fixed part"] = turning["1.4 mm"] < 0.01 and turning["2.0 mm"] < 0.01
        ok[f"{kind} line clears every fixed part"] = min(clear.values()) > 0.2
    # the half range that would still fit, setting error included
    f = out["flex"]["wrap_allowed_deg"]
    err = TOOTH + READ["flex"]
    out["flex"]["largest_half_steps"] = int((min(W0["flex"] - f[0], f[1] - W0["flex"]) - err) * TURN / 360)

    need = need_mm("middle_flex")
    out["middle_flex"] = {"need_mm": need, "budget_file_mm": BUDGET["nominal"]["middle_flex"]["upper_mm"], "coupler_travel_mm": COUPLER,
                          "options": {f"+-{h}": {**room("flex", h, need), "coupler_left_at_large_radius_mm": round(COUPLER - room("flex", h, need)["line_mm_low_high"][1], 2)}
                                      for h in (1300, 1430, 1460)}}
    rows = out["channels"] = {}
    for c, port in PORTS.items():
        kind = c.split("_")[1]
        b, r = BUDGET["nominal"][c], R.KINDS[kind]["pitch"]
        need_c = need_mm(c)
        span = degrees(need_c / r)
        start = W0[kind] - span / 2
        straight = start + degrees((b["slack_mm"] + b["play_mm"]) / r)
        rows[c] = {"need_mm": round(need_c, 4), "need_deg": round(span, 1), "wrap_deg": [round(start, 1), round(start + span, 1)],
                   "expected_wrap_at_rest_deg": round(straight - degrees(MOTION[c][0] / r), 1),
                   "at_1300": room(kind, 1300, need_c), "at_recommended": room(kind, HALF[kind], need_c)}
        x = (-1 if kind == "flex" else 1) * R.MODULE_X + R.shafts(kind, R.N)[list(PORTS).index(c) % 5] + r
        ok[f"{c} leaves the drum in line with its port and release"] = bool(np.allclose([x, R.Z_LINE], [port["xyz"][0], port["xyz"][2]], atol=2e-3)
                                                                            and np.allclose(LAYOUT[c]["port_mm"], [x, R.Z_LINE], atol=2e-3) and port["direction"] == [0, 1, 0])
        ok[f"{c} window matches routed budget"] = (b["half_window_counts"] == HALF[kind] and
            abs(b["drum_capacity_mm"] - 4 * pi * HALF[kind] * r / TURN) < .0001)
        ok[f"{c} fits with losses"] = rows[c]["at_recommended"]["left_after_losses_mm"] > 1.0
    # need grows with tension: straight part of layout/budget.py, stretch and sheath squeeze both scale with it
    b = BUDGET["nominal"]["middle_flex"]
    per_n = (b["upper_mm"] - b["geometric_mm"] - b["slack_mm"] - b["play_mm"]) / b["desk_N"]
    fixed = need - per_n * b["desk_N"]
    out["middle_flex"]["at_highest_working_pull"] = {"pull_N": b["maximum_work_N"], "need_mm": round(fixed + per_n * b["maximum_work_N"], 2),
        "left_after_losses_mm": {f"+-{h}": room("flex", h, fixed + per_n * b["maximum_work_N"])["left_after_losses_mm"] for h in (1300, 1430, 1460)}}
    out["middle_flex"]["adverse_need_mm"] = BUDGET["adverse"]["middle_flex"]["upper_mm"]
    pick = out["middle_flex"]["options"][f"+-{HALF['flex']}"]
    ok["middle bend keeps more than 1.0 mm after losses"] = pick["left_after_losses_mm"] > 1.0
    ok[f"bend range moves at most {FULL_STROKE} mm on the largest drum"] = pick["line_mm_low_high"][1] <= FULL_STROKE
    # Reported, not a drum check: the release must be longer than the drum's full stroke.
    out["middle_flex"]["release_outlasts_full_drum_stroke"] = pick["coupler_left_at_large_radius_mm"] > 0
    ok = {k: bool(v) for k, v in ok.items()}
    out = {"all_checks_pass": all(ok.values()), **out, "checks": ok}
    (HERE / "report.json").write_text(json.dumps(out, indent=1) + "\n")
    for k, v in ok.items():
        print("ok  " if v else "FAIL", k)
    return not all(ok.values())


if __name__ == "__main__":
    sys.exit(main())
