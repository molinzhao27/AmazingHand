"""Checks for the bench fitting. Reads the real palm and hand surfaces, changes nothing outside this folder.

Run:  python check_bench.py            geometry, about 10 s, writes nothing
      python check_bench.py --slice    also slices every part for the Kobra X and writes check_report.json, about 30 s
Slicing needs Anycubic Slicer Next. No G-code is kept. Exit code 1 if a check fails.
"""

import argparse
import json
import re
import sys
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh as tm

if __package__:
    from . import bench as b
else:
    import bench as b

PERSONAL = b.HERE.parents[1]
sys.path[:0] = [str(PERSONAL), str(PERSONAL / "digits"), str(PERSONAL / "printing")]
report, failed = {}, []
TURNS = (0, 90, 180, 270)  # hand turned on the stand; 0 is palm down
EPS = 1e-3


def record(name, ok, **values):
    report[name] = {"pass": bool(ok), **values}
    if not ok:
        failed.append(name)
    print("ok  " if ok else "FAIL", name, values, flush=True)


def hit(shape, others):
    """Largest overlap in mm3 with any of the other shapes."""
    worst = 0.0
    for o in others:
        p, q = shape.BoundingBox(), o.BoundingBox()
        if all(getattr(p, k + "min") < getattr(q, k + "max") and getattr(q, k + "min") < getattr(p, k + "max") for k in "xyz"):
            worst = max(worst, shape.intersect(o).Volume())
    return worst


def screw_y(x, z, seat, length, way):
    """Button head screw along Y. The head sits at y = seat and the tip points along way."""
    return b.rod(3.0, x, z, seat, seat + way * length).fuse(b.rod(b.HEAD_D, x, z, seat, seat - way * b.HEAD_H))


def bend(x, z, direction, radius=40.0):
    """Quarter turn of a 2 mm sheath that starts at the rear face."""
    dx, dz = direction
    wire = cq.Wire.assembleEdges([cq.Edge.makeCircle(1.0, b.V(x, b.REAR, z), b.V(0, 1, 0))])
    centre = b.V(x + dx * radius, b.REAR, z + dz * radius)
    # Turn about an axis square to both -Y and the bend direction.
    axis = b.V(0, -1, 0).cross(b.V(dx, 0, dz))
    return cq.Solid.revolve(wire, [], 90, centre, centre + axis)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--slice", action="store_true")
    args = ap.parse_args()
    from palm import rod as segment

    made = b.build()
    adapter, cap_r, upright, base = (made[k] for k in ("sheath_adapter", "sheath_cap", "stand_upright", "stand_base"))
    caps = [cap_r, b.turned(cap_r, 180)]
    fitting, stand = [adapter, *caps], [upright, base]
    hardware = PERSONAL / "hardware/assembly"
    palm = cq.importers.importStep(str(hardware/"hand_10.step")).solids().vals()[0]
    layout = json.loads((hardware/"hand_10.json").read_text())
    ports, bolts, rear_bolts = b.ports(), b.four(*b.PALM_BOLT), b.four(b.STAND_BOLT, b.STAND_BOLT)

    # ---- Parts against each other and the real palm
    contact = palm.moved(cq.Location((0, -0.05, 0))).intersect(adapter).Volume() / 0.05
    record("fitting_against_real_palm", max(hit(s, [palm]) for s in fitting) < EPS and contact > 1000, contact_mm2=round(contact))
    pairs = {"cap/adapter": hit(cap_r, [adapter]), "fitting/stand": max(hit(b.turned(s, t), stand) for s in fitting for t in TURNS),
             "upright/base": hit(upright, [base])}
    record("parts_do_not_overlap", max(pairs.values()) < EPS, overlap_mm3={k: round(v, 5) for k, v in pairs.items()})

    # ---- Palm screws: into the real pilots, with room left at the tip, reachable with everything fitted
    palm_screws = [screw_y(x, z, -b.WEB, 10, 1) for x, z in bolts]
    bite = [s.intersect(palm).Volume() for s in palm_screws]
    pocket = max(hit(b.rod(2.6, x, z, 0.01, b.PALM_PILOT_DEPTH - 0.01), [palm]) for x, z in bolts)
    ring = 7.0 * np.pi / 4 * (3.0**2 - b.PILOT**2)
    record("palm_screws_fit", hit(palm_screws[0], [adapter]) < EPS and pocket < EPS and np.allclose(bite, ring, rtol=0.02),
           into_palm_mm=10 - b.WEB, spare_pilot_mm=round(b.PALM_PILOT_DEPTH - 10 + b.WEB, 2))
    sheaths = [b.rod(b.SHEATH_OD, x, z, b.STOP_Y, -120) for x, z in ports]
    drivers = [b.rod(b.HEAD_D, x, z, -b.WEB - 0.01, -170) for x, z in bolts]
    worst = {t: max(hit(b.turned(d, t), [*(b.turned(s, t) for s in (*fitting, *sheaths)), *stand]) for d in drivers) for t in TURNS}
    record("palm_screw_driver_on_the_stand", max(worst.values()) < EPS, straight_path_d=b.HEAD_D, overlap_mm3_by_turn=worst)

    # ---- Ten lines and sheaths
    line = [b.rod(b.LINE, x, z, -120, 11.39) for x, z in ports]
    record("ten_lines_pass_adapter_and_heel", max(hit(s, [palm, *fitting, *stand]) for s in line) < EPS, count=len(line))
    runs = layout["approach"]["guides"]
    expected = sorted(tuple(row["path_mm"][0][::2]) for row in runs.values())
    if expected != sorted(tuple(p) for p in ports):
        raise ValueError("Wrist ports do not match the hand")
    gaps = {}
    for name,row in runs.items():
        _,start,end = row["path_mm"]
        gaps[name] = round(segment(start,end,b.LINE).distance(palm),4)
    record("ten_runs_clear_to_the_knuckles", min(gaps.values()) > 0.09, radial_gap_mm=gaps)
    worst = {t: max(hit(b.turned(s, t), [b.turned(adapter, t), *stand]) for s in sheaths) for t in TURNS}
    pushed = [b.rod(b.SHEATH_OD, x, z, b.STOP_Y + 1, -5).intersect(adapter).Volume() for x, z in ports]
    record("ten_sheaths_reach_their_stops", max(worst.values()) < EPS, overlap_mm3_by_turn=worst)
    full = np.pi / 4 * (b.SHEATH_OD**2 - b.STOP_D**2)
    record("ten_positive_stops", min(pushed) > max(1.5, 0.98 * full), stop_y=b.STOP_Y, ledge_thickness_mm=-b.STOP_Y,
           bearing_mm2=round(min(pushed), 2), pressure_mpa_at_15_and_40_n=[round(f / max(min(pushed), 1e-9), 1) for f in (15, 40)])
    off = (b.SEAT_D - b.SHEATH_OD) / 2
    # Two tolerances stacked: the sheath against one wall of the seat. The line must still miss the edge.
    record("bore_meets_line_hole", off + b.LINE / 2 < b.STOP_D / 2 and b.SHEATH_OD / 2 - off - b.STOP_D / 2 > 0.2,
           sheath_off_centre=off, least_ledge_width=round(b.SHEATH_OD / 2 - off - b.STOP_D / 2, 2))

    # ---- Clamp: gap between the two groove floors on the lane
    gaps = []
    for x, z in ports[5:]:
        probe = b.rod_x(0.1, 21.5, 30, b.CAP_BOLT_Y, z)
        free = 8.5 - (probe.intersect(adapter).Volume() + probe.intersect(cap_r).Volume()) / (np.pi * 0.05**2)
        gaps.append(round(free, 3))
    record("clamp_squeeze", np.allclose(gaps, b.SHEATH_OD - b.SQUEEZE, atol=0.02), gap_mm=gaps,
           bore_left_mm=b.SHEATH_ID - b.SQUEEZE, line_mm=b.LINE)
    bad, reach = 0.0, b.PORT_X + b.CAP_EAR
    for z in (-b.CAP_BOLT_Z, b.CAP_BOLT_Z):
        head = b.rod_x(b.HEAD_D, reach + 0.01, reach + b.HEAD_H, b.CAP_BOLT_Y, z)
        tool = b.rod_x(b.HEAD_D, reach + 0.01, reach + 60, b.CAP_BOLT_Y, z)
        shank = b.rod_x(2.6, reach, reach - 10, b.CAP_BOLT_Y, z)
        bad = max(bad, hit(shank, fitting + sheaths), hit(head, fitting))
        bad = max(bad, *(hit(b.turned(s, t), stand) for s in (tool, b.turned(tool, 180)) for t in TURNS), hit(tool, [*fitting, palm]))
        bad = max(bad, *(hit(shank, [d]) for d in drivers))
    record("cap_screws_and_driver", bad < EPS, thread_in_adapter_mm=10 - b.CAP_EAR, overlap_mm3=round(bad, 5))

    # ---- Stand screws
    seat = b.REAR - b.UP_T + b.SINK
    bad, depth = 0.0, {}
    for length in (16, 20, 25):
        depth[f"M3x{length}"] = round(length - (b.REAR - seat), 1)
        for x, z in rear_bolts:
            bad = max(bad, hit(b.rod(2.6, x, z, seat, seat + length), [*fitting, upright]))
    for x, z in rear_bolts:
        bad = max(bad, hit(b.rod(b.HEAD_D, x, z, seat - 0.01, -170), [upright, base, *sheaths]))
    record("stand_screws_and_driver", bad < EPS and max(depth.values()) < b.STAND_PILOT, thread_in_adapter_mm=depth)
    f, r = b.REAR + b.FIT + b.SOCKET_WALL, b.REAR - b.UP_T - b.FIT - b.SOCKET_WALL
    bad = 0.0
    for x in (-b.BASE_BOLT[0], b.BASE_BOLT[0]):
        z = b.BASE_BOLT[1] - b.AXIS_H
        nut = cq.Workplane("XZ", origin=(x, r + b.NUT_DEEP, z)).polygon(6, 5.5 / np.cos(np.pi / 6)).circle(1.6).extrude(2.4).val()
        nut = nut.rotate(b.V(x, 0, z), b.V(x, 1, z), 90)
        tool = b.rod(b.HEAD_D, x, z, f + 0.01, 230)
        bad = max(bad, hit(screw_y(x, z, f, 25, -1), stand), hit(nut, [base]), hit(tool, [*stand, palm]))
    past = 25 - (f - r - b.NUT_DEEP) - 2.4
    record("base_screws_nuts_and_driver", bad < EPS and past > 0.5, thread_past_nut_mm=round(past, 2), overlap_mm3=round(bad, 5))

    # ---- Sheaths may leave in any direction at 40 mm radius without touching the stand
    ways = [(1, 0), (-1, 0), (0, 1), (0, -1)]
    near = {t: 99.0 for t in (0, 90)}
    for x, z in ports:
        for w in ways:
            s = bend(x, z, w)
            for t in near:
                near[t] = min(near[t], *(b.turned(s, t).distance(o) for o in stand))
    record("sheath_bends_40mm_clear_of_stand", min(near.values()) > 1.0, least_gap_mm={k: round(v, 2) for k, v in near.items()})
    lift = max(hit(b.box(x - 1, x + 1, -60, b.REAR - 0.01, z - 1, z + 60), [upright]) for x, z in ports)
    record("sheaths_lift_out_of_the_stand", lift < EPS, turns="palm down or up; at 90 degrees five sheaths stay between the arms")

    # ---- Bus lead
    w, h = b.WINDOW
    lead = b.box(-w / 2 + 0.05, w / 2 - 0.05, -60, 11, -h / 2 + 0.05, h / 2 - 0.05)
    record("bus_window_clear", max(hit(b.turned(lead, t), [*(b.turned(s, t) for s in (palm, adapter)), *stand]) for t in TURNS) < EPS, size_mm=[w, h])

    # ---- Hand surface above the base in every turn
    room = {}
    for pose in ("rest", "curl", "spread"):
        v = tm.load(PERSONAL / f"models/{pose}.stl").vertices
        for t in TURNS:
            low = (v @ b.about_y(t)[:3, :3].T)[:, 2].min()
            room[f"{pose}_{t}"] = round(float(low + b.AXIS_H), 1)
    record("hand_clears_base", min(room.values()) > 20, room_above_plate_mm=room, straight_fingers_down_mm=round(b.AXIS_H - (198 - 86), 1))

    # ---- Webs left between holes, from their centres
    d = lambda p, q: float(np.hypot(p[0] - q[0], p[1] - q[1]))  # noqa: E731
    P, S, L = b.PALM_BOLT, (b.STAND_BOLT,) * 2, (b.PORT_X, b.PORT_Z[-1])
    webs = {
        "between_sheath_seats": 3.6 - b.SEAT_D,
        "sheath_to_tool_bore": min(d((b.PORT_X, z), P) for z in b.PORT_Z) - (b.SEAT_D + b.TOOL_D) / 2,
        "sheath_to_outline": b.HEEL_R - d(L, (b.HEEL_X / 2 - b.HEEL_R, b.HEEL_Z / 2 - b.HEEL_R)) - b.SEAT_D / 2,
        "sheath_to_side": b.HEEL_X / 2 - b.PORT_X - b.SEAT_D / 2,
        "stand_pilot_to_tool_bore": d(S, P) - (b.PILOT + b.TOOL_D) / 2,
        "stand_pilot_to_window": d(S, (b.WINDOW[0] / 2, b.WINDOW[1] / 2)) - b.PILOT / 2,
        "stand_pilot_to_face": b.HEEL_Z / 2 - b.STAND_BOLT - b.PILOT / 2,
        "cap_pilot_to_tool_bore": b.CAP_BOLT_Z - P[1] - (b.PILOT + b.TOOL_D) / 2,
        "cap_pilot_to_face": b.CLAMP_Z - b.CAP_BOLT_Z - b.PILOT / 2,
        "upright_arm_to_tool_path": (P[0] - P[1] - b.ARM_C) / np.sqrt(2) - b.TOOL_D / 2,
    }
    solid = {k: v for k, v in webs.items() if k != "upright_arm_to_tool_path"}
    record("walls_at_least_two_lines", min(solid.values()) > 0.84 and webs["upright_arm_to_tool_path"] > 0, mm={k: round(float(v), 2) for k, v in webs.items()})

    # ---- Rough numbers for the stand, not a load rating
    arm = 2 * b.ARM_C / np.sqrt(2)
    z_mod = 2 * arm * b.UP_T**2 / 6
    push, lever = 10.0, 200.0 - b.REAR
    hand_g, hand_y = 200.0, 90.0  # assumed, generous
    half = {n: s.Volume() / 1000 * b.PETG / 2 for n, s in made.items() if n.startswith("stand")}
    front = b.BASE_Y[1]
    hold = sum(half[n] * (front - made[n].Center().y) for n in half)
    record("stand_numbers", push * lever / z_mod < 15 and hold > 1.5 * hand_g * (hand_y - front),
           arm_bending_mpa_for_10_n_at_fingertip=round(float(push * lever / z_mod), 1),
           unclamped_tip_margin=round(hold / (hand_g * (hand_y - front)), 2), assumed_hand_g=hand_g)

    # ---- Files
    manifest = json.loads((b.HERE / "manifest.json").read_text())
    for name, p in manifest["parts"].items():
        mesh = tm.load(b.HERE / p["stl"])
        ok = mesh.is_watertight and mesh.body_count == 1 and abs(mesh.bounds[0][2]) < 1e-3 and mesh.extents.max() < 250
        ok &= abs(mesh.volume / made[name].Volume() - 1) < 0.005
        for m, turn in zip(p["T_hand_from_stl"], b.PARTS[name][2]):
            v = mesh.copy().apply_transform(np.array(m)).bounds
            q = b.turned(made[name], turn).BoundingBox(0.001)
            ok &= np.allclose(v, [[q.xmin, q.ymin, q.zmin], [q.xmax, q.ymax, q.zmax]], atol=0.05)
        record(f"file_{name}", ok, size_mm=mesh.extents.round(2).tolist())
    step = cq.importers.importStep(str(b.HERE / "step/hand_bench.step"))
    expect = sum(s.Volume() for n, s in made.items() if n != "port_coupon") + cap_r.Volume()
    record("file_step", step.solids().size() == 5 and abs(sum(s.Volume() for s in step.solids().vals()) / expect - 1) < 1e-4, solids=step.solids().size())

    if args.slice:
        import check_slicing as cs

        stl = lambda n: b.HERE / f"stl/{n}.stl"  # noqa: E731
        sheets = {"coupon": ["port_coupon", "sheath_cap"], "adapter": ["sheath_adapter"], "one_cap": ["sheath_cap"],
                  "upright": ["stand_upright"], "base": ["stand_base"]}
        with tempfile.TemporaryDirectory(prefix="bench_") as tmp, ProcessPoolExecutor(3) as pool:
            runs = {n: pool.submit(cs.job, n, [stl(k) for k in names], False, Path(tmp), False) for n, names in sheets.items()}
            for n, run in runs.items():
                out = run.result()
                worst = [o for v in out["overhangs_reaching_2mm_or_starting_in_air"].values() for o in v]
                record(f"slice_{n}", all(out["checks"].values()), time=out["time"], grams=out["grams_total"], brim_g=out["grams_brim"],
                       failed=[k for k, v in out["checks"].items() if not v], warnings=out["slicer_warnings"],
                       bridges=[{k: o[k] for k in ("z_mm", "area_mm2", "reach_mm", "starts_in_air")} for o in worst])
        report["slice_settings"] = "Kobra X 0.4 nozzle, Anycubic PETG, 0.16 mm, 4 walls, 40 % infill, 3 mm brim, no supports"
        text = json.dumps(report, indent=1)
        text = re.sub(r"\[\s+([-\d.,\s]+?)\s+\]", lambda m: "[" + " ".join(m[1].split()) + "]", text)
        (b.HERE / "check_report.json").write_text(text + "\n")
    print("FAILED: " + ", ".join(failed) if failed else "all checks passed")
    return bool(failed)


if __name__ == "__main__":
    raise SystemExit(main())
