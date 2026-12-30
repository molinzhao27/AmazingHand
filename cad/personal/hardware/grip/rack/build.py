"""Write stl/, step/, rack.json, ports.csv, drill.csv, base_drill.dxf, sled_drill.dxf.   python build.py   (two processes)"""

import csv
import json
import sys
from concurrent.futures import ProcessPoolExecutor

import cadquery as cq
import ezdxf

import rack as r

sys.path.append(str(r.HERE.parent / "short_lanes"))
import spread  # noqa: E402

BOM = [
    # item, qty, where, kit check. M3 kit = B0GV4K44W2 (shopping.csv: 40/40/40/30/30 of 6/8/10/16/20 mm, 250 nuts, 250 washers)
    # M2 kit = B082XRX17Z (shopping.csv: 30 of each length, 100 nuts)
    ("MG996R, positional 180 degrees, with its round horn and centre screw", 4, "long finger bends", "budget"),
    ("MG90S, positional 180 degrees, with its two-arm horn and centre screw", 6, "spreads, thumb bend, thumb opposition", "budget"),
    ("M3x8 button head", 32, "guards 20, link lids 12. Threads cut in the print. M3x10 also fits", "M3 kit has 40"),
    ("M3x10 button head", 16, "MG996R ears. Use the screws supplied with the servo if they hold in the coupon", "M3 kit has 40, the hand needs 8"),
    ("M3x12 button or cap head", 18, "link trays 6, port blocks 12. M3x16 and M3x20 also fit", "count of this length NOT confirmed"),
    ("M3x16 button head, head up to 1.65 high", 20, "drive feet, heads below the sled. M3x20 also fits", "M3 kit has 30"),
    ("M3x16 button head", 6, "rails, heads below the base", "M3 kit has 30"),
    ("M3x20 button head", 30, "beams 24, heads below the base. Line hoods 6. M3x16 also fits the beams without the top washer", "M3 kit has 30, no spare"),
    ("M3x30 button or cap head", 20, "equalizers to beams, also hold their lids. Same screws as in the equalizer list", "count of this length NOT confirmed"),
    ("M3 nut, 5.5 across flats", 94, "feet 20, trays 12, ports 12, equalizers 20, beams 24, rails 6", "M3 kit has 250"),
    ("M3 washer, 7.0 OD x 0.5", 90, "feet 20, ears 16, beams 48, rails 6", "M3 kit has 250"),
    ("M2x6 socket head", 20, "two-arm horns to small drums 12, spring covers 8. Low heads only if the horn sits below 14.4 mm", "M2 kit, 30 if it has this length"),
    ("M2x8 socket head with washer", 12, "MG90S ears with up to 1 mm of shim, M2x10 above that. Use supplied screws if they hold", "M2 kit, 30 if it has this length"),
    ("M2x10 socket head", 28, "round horns 16, link posts 12", "M2 kit, 30 if it has this length"),
    ("M2x12 socket head", 4, "glides to base", "M2 kit, 30 if it has this length"),
    (spread.SPRING["part"] + " compression spring", 4, "spread lanes, see ../short_lanes", "leespring.com"),
    ("M2 nut", 20, "round horns 16, glides 4", "M2 kit has 100"),
    ("M2x5 cup set screw", 6, "keep a slack sheath in its port, snug only", "M2 set screw kit has 20, the hand needs 4"),
    ("Plywood 400 x 711.1 x 12 for rack and power board, part of ../bench_fit", 1, "base", "offcut"),
    ("Flat plywood 376 x 109.5 x 6", 1, "sled", "offcut"),
    ("0.5 mm braid", "10 lines", "drum to link tray or equalizer", "budget"),
    ("Break loop thread", "samples", "UNSELECTED, six short lines only. Must be tested first", "allowance"),
    ("Equalizer unit, three standard and one mirrored", 4, "../equalizer, not included here", "other folder"),
    ("Clamp, opening at least 83 mm plus desktop thickness", 2, "base to desk", "tools"),
    ("8 mm drill bit", 1, "34 counterbores under the base", "tools"),
]


def export(name):
    s = r.PARTS[name][0]()
    p = r.printed(name, s)
    cq.exporters.export(p, str(r.HERE / f"stl/{name}.stl"), tolerance=0.02, angularTolerance=0.15)
    cq.exporters.export(p, str(r.HERE / f"step/{name}.step"))
    v, b = p.val(), p.val().BoundingBox()
    assert v.isValid() and len(p.solids().vals()) == 1, name
    return name, dict(size_mm=[round(q, 2) for q in (b.xlen, b.ylen, b.zlen)], cm3=round(v.Volume() / 1000, 3))


COLOR = dict(drive=(.30, .34, .40), guard=(.87, .89, .91), drum=(.95, .60, .16), servo=(.13, .13, .15), wood=(.80, .67, .48),
             rail=(.20, .50, .82), beam=(.45, .50, .56), tray=(.87, .89, .91), shuttle=(.86, .20, .20), port=(.20, .60, .45), eq=(.62, .52, .78))


def placed(state=0.0, phi=0.0):
    """Every solid in the rack frame: (name, part, colour, on the sled, solid)."""
    out = []

    def add(name, part, color, on, solid, x=0, y=0, z=0, rot=0):
        loc = cq.Location(cq.Vector(x, y + (state if on else 0), z), cq.Vector(0, 0, 1), rot)
        out.append((name, part, color, on, solid, loc))

    made = {n: r.PARTS[n][0]() for n in ("large_cradle", "small_cradle", "large_guard", "small_guard", "large_drum", "small_drum", "link_base",
                                         "link_lid", "link_shuttle", "port_single", "eq_spacer", *r.BEAM_D, "glide", "rail_left",
                                         "rail_right", "pull_pin")}
    dummies = {k: (r.servo(k), r.horn(k)) for k in r.DRUM}
    for q in r.LANES:
        k, (sx, sy), n = q["kind"], r.shaft(q), q["lane"]
        z = r.SLED_TOP
        add(f"cradle_{n}", f"{k}_cradle", "drive", True, made[f"{k}_cradle"], sx, sy, z)
        add(f"guard_{n}", f"{k}_guard", "guard", True, made[f"{k}_guard"], sx, sy, z)
        add(f"drum_{n}", f"{k}_drum", "drum", True, made[f"{k}_drum"], sx, sy, z + r.DRUM[k]["face"], r.drum_angle(phi))
        add(f"servo_{n}", None, "servo", True, dummies[k][0], sx, sy, z)
        add(f"horn_{n}", None, "servo", True, dummies[k][1], sx, sy, z, r.drum_angle(phi))
        if q["channel"] in r.LONG:
            cx, m = r.eq_place(q)
            b = r.EQ_BODY
            made.setdefault(m, r.box(*sorted((m * b["x"][0], m * b["x"][1])), *b["y"], *b["z"]))
            add(f"equalizer_{n}", None, "eq", False, made[m], cx, r.EQ_Y0, r.DECK_Z + r.EQ_LIFT)
            sp = made["eq_spacer"] if m > 0 else made.setdefault("flip", made["eq_spacer"].mirror("YZ"))
            for y in r.EQ_ROWS:
                add(f"eq_spacer_{n}_{y:.0f}", "eq_spacer", "port", False, sp, cx, y, r.DECK_Z)
            continue  # its break pins are inside, the drum line runs bare
        if q["channel"] in spread.SPREADS:
            for part, s in made.setdefault("spread", spread.unit(hardware=False)).items():
                add(f"{'shuttle_' if part in ('spread_shuttle', 'spread_cartridge', 'spread_puller', 'preload_ring') else ''}{part}_{n}", None, "shuttle" if part in ("spread_shuttle", "spread_cartridge") else "tray", False, s, q["x"], r.LINK_Y0, r.DECK_Z)
            add(f"port_{n}", "port_single", "port", False, made["port_single"], q["x"], r.C_Y, r.DECK_Z)
            continue
        add(f"line_hood_{n}", None, "guard", False, made.setdefault("hood", spread.hood()), q["x"], r.LINK_Y0, r.DECK_Z)
        add(f"tray_{n}", "link_base", "tray", False, made["link_base"], q["x"], r.LINK_Y0, r.DECK_Z)
        add(f"tray_lid_{n}", "link_lid", "guard", False, made["link_lid"], q["x"], r.LINK_Y0 + r.TRAY[0], r.DECK_Z + 16.2)
        yh = r.LINK_Y0 + r.TRAY_IN[1] - 3
        add(f"shuttle_hand_{n}", "link_shuttle", "shuttle", False, made["link_shuttle"], q["x"], yh, r.DECK_Z, 180)
        yd = yh - 2 * r.SHUTTLE["l"] - (r.LINK_CC - 2 * r.SHUTTLE["pin"])
        add(f"shuttle_drive_{n}", "link_shuttle", "shuttle", False, made["link_shuttle"], q["x"], yd, r.DECK_Z)
        add(f"port_{n}", "port_single", "port", False, made["port_single"], q["x"], r.C_Y, r.DECK_Z)
    for name, rows in r.STATIONS:
        for sx in (-1, 1):
            add(f"{name}_{sx}", name, "beam", False, made[name], sx * 2.5 * r.PITCH, sum(rows) / len(rows), 0)
    for n in ("rail_left", "rail_right"):
        add(n, n, "rail", False, made[n])
    for i, (x, y) in enumerate(r.GLIDES):
        add(f"glide_{i}", "glide", "rail", False, made["glide"], x, y)
    add("pull_pin", "pull_pin", "shuttle", True, made["pull_pin"], *r.PIN_XY, -r.BASE_T)
    add("sled", None, "wood", True, r.sled())
    base = r.box(*r.BASE_XY, -r.BASE_T, 0)
    for _, x, y, d in r.base_holes():
        base = base.cut(r.cyl(x, y, -r.BASE_T - 1, 1, d / 2))
        if d < 5:
            base = base.cut(r.cyl(x, y, -r.BASE_T - 1, -r.BASE_T + r.CBORE[1], r.CBORE[0] / 2))
    add("base", None, "wood", False, base)
    return out


def dxf(path, outline, holes):
    doc = ezdxf.new(setup=True)
    doc.units = ezdxf.units.MM
    m = doc.modelspace()
    x0, x1, y0, y1 = outline
    m.add_lwpolyline([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], close=True)
    for label, x, y, d in holes:
        m.add_circle((x, y), d / 2)
        m.add_text(label, height=2.5).set_placement((x + 4, y))
    doc.saveas(path)


def main():
    for d in ("stl", "step"):
        (r.HERE / d).mkdir(exist_ok=True)
    with ProcessPoolExecutor(2) as pool:
        sizes = dict(pool.map(export, r.PARTS))

    a = cq.Assembly(name="bottle_grip_rack")
    for name, _, color, _, solid, loc in placed():  # repeated parts share one shape
        a.add(solid, name=name, loc=loc, color=cq.Color(*COLOR[color]))
    a.export(str(r.HERE / "step/assembly.step"))

    base = r.base_holes()
    sled = [(p, x, y, r.PIN_HOLE if use == "pin" else r.M3) for p, x, y, use in r.sled_holes()]
    sled_out, base_out = (-r.SLED_X, r.SLED_X, *r.SLED_Y), r.BASE_XY
    with (r.HERE / "drill.csv").open("w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["board", "use", "rack_x_mm", "rack_y_mm", "from_left_edge_mm", "from_motor_edge_mm", "diameter_mm", "counterbore_below"])
        for board, out, rows in (("base", base_out, base), ("sled", sled_out, sled)):
            for use, x, y, d in rows:
                w.writerow([board, use] + [round(v, 2) for v in (x, y, x - out[0], y - out[2], d)] + [f"{r.CBORE[0]:g} x {r.CBORE[1]:g} deep" if board == "base" and d < 5 else ""])
    dxf(r.HERE / "base_drill.dxf", base_out, base)
    dxf(r.HERE / "sled_drill.dxf", sled_out, sled)
    with (r.HERE / "ports.csv").open("w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["line", "lane", "seated_in", "x_mm", "z_mm", "sheath_end_y_mm", "front_face_y_mm", "wrist_x_mm", "wrist_z_mm", "wrist_stop_y_hand_mm"])
        for p in r.ports():
            w.writerow([p["name"], p["lane"], p["owner"]] + [round(v, 2) for v in (p["x"], p["z"], p["seat_y"], p["front_y"], *p["wrist"], p["stop"])])
    with (r.HERE / "bom.csv").open("w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["item", "qty", "use", "source"])
        w.writerows(BOM)

    lanes = []
    for q in r.LANES:
        k, (sx, sy), d = q["kind"], r.shaft(q), r.DRUM[q["kind"]]
        row = dict(lane=q["lane"], channel=q["channel"], servo={"large": "MG996R", "small": "MG90S"}[k], drum_radius_mm=d["r"],
                   shaft_xy=[sx, round(sy, 2)], drum_line_tangent_xyz=[sx + d["r"], round(sy, 2), r.LINE_Z], line_direction=[0, 1, 0],
                   guard_exit_y=round(sy + r.GUARD[k]["y"][1], 2), pull_rotation_from_above="clockwise")
        if q["channel"] in r.LONG:
            cx, m = r.eq_place(q)
            row["equalizer"] = dict(origin_xyz=[round(cx, 2), r.EQ_Y0, r.DECK_Z + r.EQ_LIFT], mirrored=m < 0)
        lanes.append(row)
    doc = dict(
        units="mm", status="CAD and calculation only. Nothing printed, assembled, loaded or powered.",
        frame="X across the lanes as in shopping/budget/motion.csv, +Y to the wrist, Z up from the top of the base board. Y = 0 is the front of the large drives in RUN",
        heights=dict(line_z=r.LINE_Z, unit_mounting_face_z=round(r.DECK_Z, 2), line_above_mounting_face=r.UNIT_H, equalizer_spacer=round(r.EQ_LIFT, 2),
                     sled_top_z=r.SLED_TOP),
        lanes=lanes,
        release_bay=dict(lanes=[1, 2, 3, 4, 9, 10], y=[r.LINK_Y0, r.LINK_Y0 + r.BAY_L], width_max=35.0, holes_from_lane_and_bay_start=r.BAY_HOLES,
                         accepts=["link_base (replaceable loop)", "../../release (adjustable magnet), same holes and line height"],
                         tray_stroke=r.STROKE, loop_post_centres=r.LINK_CC),
        equalizer_bay=dict(lanes=[5, 6, 7, 8], rear_face_y=r.EQ_Y0, screw_rows_y=r.EQ_ROWS, release="inside the equalizer, no link in the drum line", clear_behind=r.EQ_BODY["keep_free_behind_rear_face"],
                           interface="equalizer_interface.json, copy of ../equalizer/interface.json"),
        spread_preload=dict(lanes=[2, 3, 9, 10], designed=True, source="../short_lanes", preload_N=spread.PRELOAD, rate_N_per_mm=spread.SPRING["rate"], take_up_limit_mm=spread.TAKE_UP),
        power_board=dict({k: list(v) for k, v in r.POWER.items()}, note="reserved space, mounting holes belong to ../power", sled_rear_edge_y_run=r.SLED_Y[0]),
        beam_slots=dict(rows_y=[*r.A_ROWS, *r.B_ROWS, *r.C_ROWS], screw_centres_from_lane_x=[[-r.SLOT_X[1], -r.SLOT_X[0]], list(r.SLOT_X)], width=r.M3),
        ports=[{k: (list(v) if isinstance(v, tuple) else round(v, 2) if isinstance(v, float) else v) for k, v in p.items()} for p in r.ports()],
        wrist=dict(palm_face_y=r.WRIST_Y, hand_axis_z=r.LINE_Z, note="Raise the base on 71 mm blocks as in ../bench_fit. The hand axis is 143 mm above the desk."),
        sled=dict(size=[2 * r.SLED_X, r.SLED_Y[1] - r.SLED_Y[0], r.SLED_T], y_run=list(r.SLED_Y), slack_travel=r.SLACK, pin_xy_run=list(r.PIN_XY)),
        drums={k: dict(line_radius=d["r"], floor_radius=d["floor"], flange_radius=d["flange"], horn_screw_radii=r.SLOT[k], dead_wrap_deg=r.PRE_DEG) for k, d in r.DRUM.items()},
        servo_assumed=r.SERVO, horn_face_above_ear_underside_accepted=r.HORN_RANGE, shims=r.SHIMS,
        parts={n: dict(quantity=r.PARTS[n][2], print=r.PARTS[n][3], **sizes[n]) for n in r.PARTS},
    )
    (r.HERE / "rack.json").write_text(json.dumps(doc, indent=1) + "\n")
    total = sum(p["cm3"] * p["quantity"] for p in doc["parts"].values())
    print(f"{len(sizes)} parts, {total:.0f} cm3 solid, at most {total * 1.27:.0f} g PETG")


if __name__ == "__main__":
    main()
