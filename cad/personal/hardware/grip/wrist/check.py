"""Checks for the fourteen-tube wrist. Unpowered, calculation and CAD only.

    python check.py            geometry and loaded tubes, under a minute
    python check.py --slice    also slices each new part for the Kobra X, writes report.json
Exit code 1 if a check fails. Reads the real palm and bench parts, changes nothing outside this folder.
"""

import argparse
import contextlib
import io
import json
import sys
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh as tm

import parts as p  # sets the import path
import route as r
from hardware.bench import bench as b
from hardware.bench import check_bench as cb

HW = p.HERE.parents[1]
sys.path[:0] = [str(HW.parent / "printing")]
report, failed = {}, []
TRIP = 12.0  # upper end of the pin and release settings, N


def record(name, ok, **values):
    report[name] = {"pass": bool(ok), **json.loads(json.dumps(values, default=float))}
    if not ok:
        failed.append(name)
    print("ok  " if ok else "FAIL", name, values, flush=True)


def old_checks_with_new_upright():
    """The whole hardware/bench check, with only the upright exchanged, in a scratch folder."""
    keep = b.HERE, b.upright, b.PARTS, sys.argv
    slotted = p.upright()
    with tempfile.TemporaryDirectory() as tmp:
        b.HERE, b.PARTS, sys.argv = Path(tmp), dict(b.PARTS), ["check_bench.py"]
        b.PARTS["stand_upright"] = (lambda: slotted, *b.PARTS["stand_upright"][1:])
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                b.main()
                cb.main()
        finally:
            b.HERE, b.upright, b.PARTS, sys.argv = keep
    return {k: v["pass"] for k, v in cb.report.items()}


def screw(d, x, z, y0, y1):
    return b.rod(d, x, z, y0, y1)


def geometry(c, made, holes):
    old = old_checks_with_new_upright()
    record("all_bench_checks_with_slotted_upright", all(old.values()) and len(old) >= 20, count=len(old), failed=[k for k, v in old.items() if not v])
    ports = json.loads((HW / "assembly/hand_10.json").read_text())["wrist_ports_xz_mm"]
    same = {k: tuple(c["lines"][k]["wrist_xz"]) == tuple(v) and c["lines"][k]["stop_y"] == b.STOP_Y for k, v in ports.items()}
    record("ten_existing_ports_kept", all(same.values()) and len(same) == 10)

    tubes = {n: p.tube_solid(c, n) for n in c["lines"]}
    window = p.wrist_names(c)
    drawn = max(abs(tubes[n].Volume() / (np.pi * r.cut(c, n)) - 1) for n in tubes)
    record("drawn_tubes_match_cut_lengths", drawn < 1e-3, largest_error=round(drawn, 6))
    palm = cq.importers.importStep(str(HW / "assembly/hand_10.step")).solids().vals()[0]
    fixed = {"adapter": b.adapter(), "base": b.base(), "palm": palm, **made}
    # The assist seats inside the palm belong to hardware/assist, so stop those tubes at the wrist face here.
    test = {n: p.tube_solid(c, n, last=-0.01) if n in window else t for n, t in tubes.items()}
    bad = {f"{n}/{k}": round(v, 4) for n, t in test.items() for k, s in fixed.items() if (v := cb.hit(t, [s])) > 1e-3}
    record("fourteen_tubes_clear_of_every_part", not bad, overlap_mm3=bad)
    gap = {k: round(min(p.tube_solid(c, n, last=-0.01).distance(fixed[k]) for n in window), 3) for k in ("adapter", "upright_slotted", "wrist_comb")}
    record("assist_tubes_pass_the_window", gap["adapter"] > 0.8 and gap["upright_slotted"] > 0.8, least_gap_mm=gap)
    pairs = [(m, n) for i, m in enumerate(fixed) for n in list(fixed)[i + 1:]]
    clash = {f"{m}/{n}": round(v, 4) for m, n in pairs if (v := cb.hit(fixed[m], [fixed[n]])) > 1e-3}
    ymax = max(s.BoundingBox().ymax for s in made.values())
    record("parts_do_not_overlap", not clash and ymax <= b.REAR + 1e-6, overlap_mm3=clash, new_parts_end_at_y=round(ymax, 3))

    dk = p.deck(c, holes)
    board = b.box(dk["x0"], dk["x1"], dk["y0"], dk["y1"], dk["top"] - p.BOARD_T, dk["top"])
    low = {n: round(t.distance(board), 2) for n, t in tubes.items()}
    record("deck_clear", min(low.values()) > 0.5 and board.distance(b.base()) > 5 and board.distance(made["upright_slotted"]) > 20,
           least_tube_gap_mm=min(low.values()), to_base_mm=round(board.distance(b.base()), 1), to_upright_mm=round(board.distance(made["upright_slotted"]), 1))
    heads, tools = [], []
    for hs in holes.values():
        for x, y in hs:
            top = dk["top"] + p.FOOT_T
            heads.append(cq.Solid.makeCylinder(4.5, 3.2, b.V(x, y, top + 0.01)))  # washer and button head
            tools.append(cq.Solid.makeCylinder(2.5, 80, b.V(x, y, top + 0.01)))
    all_solids = [*tubes.values(), *made.values()]
    near = min(h.distance(t) for h in heads for t in tubes.values())
    record("deck_screws_and_driver", max(cb.hit(h, all_solids) for h in heads + tools) < 1e-3, count=len(heads), head_to_tube_mm=round(near, 2))

    seat, comb_y = b.REAR - b.UP_T + b.SINK, b.REAR - b.UP_T - p.WRIST_T
    s = [screw(3.0, x, -b.STAND_BOLT, comb_y, comb_y + 25) for x in (-10, 10)]
    head = [screw(b.HEAD_D, x, -b.STAND_BOLT, comb_y - 0.01, comb_y - b.HEAD_H) for x in (-10, 10)]
    bite = comb_y + 25 - b.REAR
    hit = max(cb.hit(x, [made["wrist_comb"], made["upright_slotted"], *test.values()]) for x in s + head)
    record("comb_screws", hit < 1e-3 and 6 <= bite <= b.STAND_PILOT - 0.5, M3x25_thread_in_adapter_mm=round(bite, 1), upper_M3x20_thread_mm=round(seat + 20 - b.REAR, 1))
    room = {}
    for label, (x, z), y in (("palm_screws", b.PALM_BOLT, -b.WEB), ("stand_screws", (b.STAND_BOLT,) * 2, seat)):
        for zz in (-z, z):
            ways = [screw(b.HEAD_D, sx * x, zz, y - 0.02, -330) for sx in (-1, 1)]
            stop = [w.intersect(o).BoundingBox().ymax for w in ways for o in (board, *made.values(), *test.values()) if cb.hit(w, [o]) > 1e-3
                    and w.intersect(o).BoundingBox().ymax < comb_y - 0.1]
            room[f"{label}_z{zz:+g}"] = round(comb_y - max(stop), 0) if stop else "open"
    need = 25 + b.HEAD_H + 16  # an M3x25 taken out whole, then the short arm of a 2 mm hex key
    record("tool_room_behind_the_stand", all(v == "open" or v >= need for v in room.values()), mm=room, needed_mm=round(need, 1))

    lift = b.box(-p.SLOT + 0.1, p.SLOT - 0.1, -60, b.REAR - 0.01, 0, 60)
    shift = max(abs(c["lines"][n]["wrist_xz"][0]) for n in window) + r.OD / 2 - p.SLOT
    record("assist_tubes_lift_out", cb.hit(lift, [made["upright_slotted"]]) < 1e-3 and shift < 2.5, sideways_nudge_mm=round(shift, 2),
           old_upright_blocks_mm3=round(cb.hit(lift, [b.upright()]), 0))
    side = b.CORE - b.WINDOW[0] / 2
    push = 10.0 * (200 - b.REAR) / (2 * b.STAND_BOLT) / 2
    stress = push * (b.CORE - 1) / (side * b.UP_T**2 / 6)
    record("open_top_strength", stress < 15, bending_mpa_for_10_n_at_fingertip=round(stress, 1), note="simple beam number, not a load rating")

    ends = []
    for n, t in tubes.items():
        x, z = r.ends(c, n)[0]
        side_part = made["breakout_left" if x < c["rack"]["x_offset"] else "breakout_right"]
        face = r.stations(c)["rack"] - c["rack"]["socket_depth"]
        pushed = b.rod(r.OD, x, z, face - 1, face - 0.1).intersect(side_part).Volume() / 0.9
        ends.append((pushed, cb.hit(b.rod(r.LINE, x, z, face - 60, face + 5), [side_part])))
    record("breakout_seats", min(e[0] for e in ends) > 1.9 and max(e[1] for e in ends) < 1e-3, count=len(ends),
           bearing_mm2=round(min(e[0] for e in ends), 2), pressure_mpa_at_12_n=round(TRIP / min(e[0] for e in ends), 1))
    return tubes


def loaded_tube(job):
    """One tube with a taut line inside, held only by its seats and combs. Uses hardware/sheaths/rod.py."""
    from hardware.sheaths import rod
    c, name, loads, E = job
    q = r.path(c, name)
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(q, axis=0), axis=1))]
    t = np.linspace(0, s[-1], round(s[-1] / 2.5) + 1)
    x = np.column_stack([np.interp(t, s, q[:, k]) for k in range(3)])
    y = r.stations(c)
    seat = (x[:, 1] <= y["rack"]) | (x[:, 1] >= (0 if name in p.wrist_names(c) else b.REAR))
    held = [(y[k], c["combs"]["bore"]) for k in c["combs"]["at"]]
    if name in p.wrist_names(c):
        held.append((b.REAR - b.UP_T - p.WRIST_T / 2, c["combs"]["wrist_bore"]))
    model = rod.Tube(x, seat, [(int(abs(x[:, 1] - a).argmin()), (d - r.OD) / 2) for a, d in held], E)
    out, base = {}, None
    for T in (0.2, *loads):
        ok = model.solve(T)
        tube, line = model.shape()
        base = rod.length(line) if base is None else base
        out[T] = dict(solved=ok, tube=tube, moved=float(np.linalg.norm((tube - x)[:, [0, 2]], axis=1).max()),
                      lost=base - rod.length(line), turn=rod.turn(line))
    return name, out


def fine(q):
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(q, axis=0), axis=1))]
    t = np.arange(0, s[-1], 0.25)
    return np.column_stack([np.interp(t, s, q[:, k]) for k in range(3)])


def tubes_under_load(c):
    jobs = [(c, n, (r.LOAD[r.kind(n)], TRIP), 600.0) for n in c["lines"]]
    with ProcessPoolExecutor(6) as pool:
        runs = dict(pool.map(loaded_tube, jobs, timeout=900))
    for label, i in (("slack", 0), ("working_pull", 1), ("all_at_12_n", 2)):
        rows = {n: list(v.values())[i] for n, v in runs.items()}
        near = r.gaps(c, {n: fine(v["tube"]) for n, v in rows.items()})
        window = max(abs(v["tube"][(v["tube"][:, 1] > -32) & (v["tube"][:, 1] < 0)][:, 0]).max() for n, v in rows.items() if n in p.wrist_names(c))
        deck_gap = min(float((v["tube"][v["tube"][:, 1] < r.stations(c)[list(c["combs"]["at"])[-1]] + 5][:, 2]).min()) for v in rows.values()) - 1 - r.deck_z(c)
        record(f"tube_model_{label}", all(v["solved"] for v in rows.values()) and near[0][0] > 0.3 and window + 1 < 8.2 and deck_gap > 0,
               closest=near[:3], furthest_off_curve_mm={n: round(v["moved"], 2) for n, v in rows.items()},
               line_turn_deg={n: round(v["turn"], 1) for n, v in rows.items()}, lost_travel_mm={n: round(v["lost"], 2) for n, v in rows.items()},
               to_window_wall_mm=round(float(8.2 - 1 - window), 2), to_deck_mm=round(deck_gap, 2))


def options(c):
    """What the same fourteen tubes do in other set-ups. Information, not a pass mark except for the first."""
    near, cross = r.gaps(c), r.crossings(c)
    record("drawn_fan", near[0][0] > 1.0 and min(x["free_height_mm"] for x in cross) > 2.5 and min(v["min_radius_mm"] for v in r.table(c).values()) > 40,
           closest=near[:3], crossings=cross, total_tube_mm=round(sum(v["tube_mm"] for v in r.table(c).values())))
    seen = {}
    for label, edit in (("rack_30_mm_to_the_thumb_side", {"rack.x_offset": -30.0}),
                        ("rack_flat_on_the_desk", {"rack.line_below_hand_axis": b.AXIS_H + b.BASE_T - c["rack"]["mount_below_line"]}),
                        ("hand_little_side_down", {"turn_deg": 90})):
        k = r.changed(c, **edit)
        t = r.table(k)
        seen[label] = dict(least_gap_mm=r.gaps(k)[0][0], collides=r.gaps(k)[0][0] < 0, wrap_deg={n: round(v["wrap_deg"], 1) for n, v in t.items()})
    report["other_set_ups"] = seen
    print("     ", {k: (v["least_gap_mm"], max(v["wrap_deg"].values())) for k, v in seen.items()})


def files(c, made):
    info = json.loads((p.HERE / "interface.json").read_text())
    for name, s in made.items():
        mesh = tm.load(p.HERE / f"stl/{name}.stl")
        back = mesh.copy().apply_transform(np.array(info["parts"][name]["T_hand_from_stl"])).bounds
        q = s.BoundingBox(0.001)
        ok = mesh.is_watertight and mesh.body_count == 1 and abs(mesh.volume / s.Volume() - 1) < 0.005 and mesh.extents[:2].max() + 6 < 260
        ok &= np.allclose(back, [[q.xmin, q.ymin, q.zmin], [q.xmax, q.ymax, q.zmax]], atol=0.05)
        record(f"file_{name}", ok, size_mm=mesh.extents.round(1).tolist())
    solids = cq.importers.importStep(str(p.HERE / "step/wrist_14.step")).solids().size()
    record("file_step", solids == len(made) + 4 + 1 + 14, solids=solids)


def slices(made):
    import check_slicing as cs
    with tempfile.TemporaryDirectory(prefix="wrist_") as tmp, ProcessPoolExecutor(3) as pool:
        runs = {n: pool.submit(cs.job, n, [p.HERE / f"stl/{n}.stl"], False, Path(tmp), False) for n in made}
        for n, run in runs.items():
            out = run.result(timeout=900)
            (p.HERE / "plates").mkdir(exist_ok=True)
            (p.HERE / f"plates/{n}.3mf").write_bytes((Path(tmp) / n / "clean.3mf").read_bytes())
            over = [o for v in out["overhangs_reaching_2mm_or_starting_in_air"].values() for o in v]
            record(f"slice_{n}", all(out["checks"].values()), time=out["time"], grams=out["grams_total"], warnings=out["slicer_warnings"],
                   failed=[k for k, v in out["checks"].items() if not v],
                   bridges=[{k: o[k] for k in ("z_mm", "area_mm2", "reach_mm", "starts_in_air")} for o in over])


def group(name):
    """The groups share nothing, so they run side by side."""
    c = r.load()
    made, holes = p.build(c)
    {"fan": lambda: options(c), "cad": lambda: geometry(c, made, holes), "tubes": lambda: tubes_under_load(c),
     "files": lambda: files(c, made), "slices": lambda: slices(made)}[name]()
    return report, failed


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--slice", action="store_true")
    names = ["fan", "cad", "tubes", "files"] + ["slices"] * ap.parse_args().slice
    with ProcessPoolExecutor(len(names)) as pool:
        for rep, bad in pool.map(group, names, timeout=900):
            report.update(rep), failed.extend(bad)
    if "slices" in names:
        report["slice_settings"] = "Kobra X 0.4 nozzle, Anycubic PETG, 0.16 mm, 4 walls, 40 % infill, 3 mm brim, no supports"
        report["all_pass"] = not failed
        (p.HERE / "report.json").write_text(p.tidy(report))
    print("FAILED: " + ", ".join(failed) if failed else "all checks passed")
    return bool(failed)


if __name__ == "__main__":
    raise SystemExit(main())
