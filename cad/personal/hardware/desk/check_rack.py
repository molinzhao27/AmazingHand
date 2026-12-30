"""Checks for the desk rack. Run after rack.py:  python check_rack.py [SERVO.step ...]     writes report.json

The optional arguments are the published servo models linked in README.md; the frame is then checked against each real case.
Nominal CAD only: no printed tolerance, creep, wear or servo dynamics.
"""

import json
import sys
from concurrent.futures import ProcessPoolExecutor
from itertools import combinations
from math import degrees, exp, hypot, pi, radians
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh as tm

import rack as R

HERE = R.HERE
TINY = 0.01  # mm3 counted as touching
NEED_MM = 31.4  # longest flexor stroke with line losses: 26.6 mm taut, rounded lips, from wear/trial.json
STALL_NMM = 16.5 * 98.0665  # 6 V, Feetech sheet
RATED_NMM = 4.0 * 98.0665
STUDY = json.loads((HERE.parent / "selection/results.json").read_text())["flexors"]


def vol(a, b, off=(0, 0, 0)):
    """Overlap volume, with a cheap bounding box test first."""
    a, b = (w.val() if isinstance(w, cq.Workplane) else w for w in (a, b))
    a = a.translate(cq.Vector(*off)) if any(off) else a
    p, q = a.BoundingBox(), b.BoundingBox()
    if any(getattr(p, k + "max") <= getattr(q, k + "min") or getattr(q, k + "max") <= getattr(p, k + "min") for k in "xyz"):
        return 0.0
    return a.intersect(b).Volume()


def gap(a, b):
    return round(a.val().distance(b.val()), 3)


def single(kind):
    """One-servo module moved so that the shaft, not the channel centre, is at x = 0."""
    return {n: R.at(w, -R.KINDS[kind]["shift"]) for n, w, _ in R.module_parts(kind, n=1)}


FIXED = ("frame", "bar", "cover", "keeper_front", "keeper_rear")


def static(kind):
    """Every pair of solids in a full five-channel module."""
    parts = [(n, w) for n, w, _ in R.module_parts(kind)]
    skip = lambda a, b: {a.split("_", 1)[-1], b.split("_", 1)[-1]} == {"servo", "horn_screws"}  # screw in the shaft
    hits = {f"{a} / {b}": round(v, 3) for (a, x), (b, y) in combinations(parts, 2)
            if not skip(a, b) and (v := vol(x, y)) > TINY}
    return {"pairs": len(parts) * (len(parts) - 1) // 2, "overlaps_mm3": hits, "ok": not hits}


def turning(kind):
    """Full-turn envelope of spool, horn and screws against everything fixed, with the horn off nominal."""
    k = R.KINDS[kind]
    z1 = R.FLANGE_T + R.GROOVE
    env = R.turned([(0, 0), (R.FLANGE_R, 0), (R.FLANGE_R, R.FLANGE_T), (k["core"], R.FLANGE_T), (k["core"], z1),
                    (k["top"], z1 + R.CONE), (k["top"], R.SPOOL_H), (0, R.SPOOL_H)])
    env = env.union(R.turned([(0, -R.HORN_T - 0.5), (R.HORN_D / 2, -R.HORN_T - 0.5), (R.HORN_D / 2, 0.01), (0, 0.01)]))
    env = env.translate((0, 0, R.Z_SPOOL))
    fixed = {n: w for n, w in single(kind).items() if n in FIXED}
    body = R.servo().cut(R.rod(0, 0, 7, R.Z_RAISED - 1.4, R.Z_RAISED + 9))
    fixed["servo_case"] = body
    t = R.HORN_TOP_TOL
    offs = [(0, 0, 0), (0, 0, t), (0, 0, -t), (0.25, 0, t), (-0.25, 0, -t), (0, 0.25, -t), (0, -0.25, t)]
    hits = {f"{n} at {o}": round(v, 3) for o in offs for n, w in fixed.items() if (v := vol(env, w, o)) > TINY}
    return {"offsets_mm": offs, "overlaps_mm3": hits, "nearest_mm": {n: gap(env, w) for n, w in fixed.items()}, "ok": not hits}


def travel(kind):
    """Slider and jack screw through the adjustment, and the line's straight run to the slider."""
    x = R.KINDS[kind]["pitch"]
    fixed = {n: w for n, w in single(kind).items() if n in FIXED}
    hits = {}
    for g in (R.GAP_MIN, 3.5, R.GAP_MID, 7.0, R.GAP_MAX):
        y = R.BAR_Y + R.BAR_T + g
        sl = R.slider().translate((x, y, 0))
        jk = R.jack().translate((x - R.SCREW_X, y + R.SL_L + 10 - g, R.Z_LINE))
        for n, w in fixed.items():
            for m, s in (("slider", sl), ("jack", jk)):
                if (v := vol(s, w)) > TINY:
                    hits[f"{m} / {n} at gap {g}"] = round(v, 3)
    line = R.rod_y(x, R.Z_LINE, R.LINE, 0, R.BAR_Y + R.BAR_T + R.GAP_MAX)
    clear = {n: gap(line, w) for n, w in fixed.items()}
    return {"overlaps_mm3": hits, "line_clearance_mm": clear, "ok": not hits and min(clear.values()) > 0.4}


def access(kind):
    """Sweeps of tools and of parts coming out."""
    p = single(kind)
    nm, sh, k = kind + "1", R.KINDS[kind]["shift"], R.KINDS[kind]
    x, zt = R.KINDS[kind]["pitch"], R.Z_SPOOL
    out = {}

    def test(name, moves, against):
        out[name] = round(sum(vol(s, w, o) for s, offs in moves for o in offs for w in against), 3)

    still = [(0, 0, 0)]
    test("M2 case screws, Ø5 driver from above, keepers and cover off",
         [(R.rod(a, b, 5, R.Z0, 150), still) for a, b in R.S_HOLES], [p["bar"], p[nm + "_spool"]])
    if kind == "flex":
        test("horn screw, Ø6 driver through spool and cover", [(R.rod(0, 0, 6, zt + 3, 150), still)], [p[nm + "_spool"], p["cover"]])
        test("four set screws, Ø2 key from under the horn", [(R.rod(a, b, 2, zt - 40, zt), still) for a, b in ((7, 0), (0, 7), (-7, 0), (0, -7))],
             [p[nm + "_horn"], p[nm + "_spool"]])
    else:
        test("four M3 heads, Ø5.8 way past the drum", [(R.rod(a, b, 5.8, zt + 3.1, 150), still) for a, b in ((7, 0), (0, 7), (-7, 0), (0, -7))],
             [p[nm + "_spool"]])
    y = R.BAR_Y + R.BAR_T + R.GAP_MID
    head = y + R.SL_L + 10 - R.GAP_MID + 3
    test("jack screw, Ø5.5 driver from the front", [(R.rod_y(x - R.SCREW_X, R.Z_LINE, 5.5, head, head + 100), still)],
         [p["bar"], p["cover"], p["frame"], p[nm + "_slider"], p[nm + "_sheath"]])
    test("bar bolts, Ø5.5 driver, cover off", [(R.rod(b - sh, R.BAR_BOLT_Y, 5.5, R.Z0 + 8, 150), still) for b in R.bar_bolts(1)],
         [p["bar"], p[nm + "_slider"]])
    drop = [(0, 0, -d) for d in (1, 3, 5, 8, 11, 15, 20, 30, 40, 55)]
    test("servo with horn and spool drops out below, keepers off", [(p[nm + s], drop) for s in ("_servo", "_horn", "_spool")], [p["frame"]])
    test("slider lifts out with line and sheath, cover off",
         [(p[nm + s], [(0, 0, d) for d in (1, 3, 6, 9, 12, 20)]) for s in ("_slider", "_jack")], [p["bar"], p["keeper_front"]])
    out_y = (k["top"] ** 2 - k["keeper"] ** 2) ** 0.5 + 0.3  # until the ring's ends pass the upper rim
    back = [(0, -d * out_y, 0) for d in (0.2, 0.4, 0.6, 0.8, 1)] + [(0, -out_y, d) for d in (2, 5, 8, 12)]
    test("rear keeper slides back and lifts, bar left on", [(p["keeper_rear"], back)], [p[nm + "_spool"], p["bar"]])
    line = R.rod_y(x, R.Z_LINE, 0.6, k["top"], R.BAR_Y + R.BAR_T)
    test("0.6 mm line drops into the keeper slot and the bar from above, cover off",
         [(line, [(0, 0, d) for d in np.arange(0, 9, 0.5)])], [p["keeper_front"], p["bar"]])
    test("front keeper slides forward and lifts, bar off", [(p["keeper_front"], [(-a, -b, c) for a, b, c in back])], [p[nm + "_spool"]])
    test("foot screws, Ø9 driver", [(R.rod(o + s * 6.5 - sh, b, 9, 4.1, 150), still) for s, o, _ in R.walls(kind, 1) for b in (-27, 27)], [p["frame"], p["bar"], p["cover"]])
    top = R.Z_RAISED - R.S_REAR
    test("servo plugs, 20 x 6 mm by plug height", [(R.box(-10, 10, -17, -11, top - R.PLUG, top), still)], [p["frame"]])
    return {"blocked_mm3": out, "wire_bend_left_under_plug_mm": top - R.PLUG, "ok": max(out.values()) <= TINY}


def tray_check():
    """Rack-level parts: tray and adapter against both frames, and the feet against each other."""
    tray = R.tray()
    a, b = R.frame("flex").translate((-R.MODULE_X, 0, 0)), R.frame("side").translate((R.MODULE_X, 0, 0))
    v = [vol(tray, a), vol(tray, b), vol(R.adapter(), a), vol(R.adapter(), b), vol(R.adapter(), tray), vol(a, b)]
    bolt = max(vol(R.tray_bolts(), w) for w in (tray, a, b, R.adapter(), *(x.translate((m * R.MODULE_X, 0, 0)) for m, k in ((-1, "flex"), (1, "side"))
                                                                          for n, x, _ in R.module_parts(k) if n.endswith("_servo"))))
    return {"overlaps_mm3": [round(x, 3) for x in v], "tray_bolt_overlap_mm3": round(bolt, 3), "ok": max(*v, bolt) <= TINY}


def real_case(path):
    """A published servo model in the bay: Waveshare ST3215.step or SO-ARM100 STS3215_03a.step, told apart by solid count."""
    solids = cq.importers.importStep(path).solids().vals()
    if len(solids) > 1:  # shaft at x = -25.5 along +y, raised face at y = 6.4
        at = cq.Plane(origin=(0, -25.5, R.Z_RAISED - 6.4), xDir=(0, -1, 0), normal=(-1, 0, 0)).location
    else:  # shaft at x = 12.5 along +z, raised face at z = 15.9
        at = cq.Plane(origin=(0, -12.5, R.Z_RAISED - 15.9), xDir=(0, 1, 0), normal=(0, 0, 1)).location
    p = single("flex")
    hits, box = {}, None
    for i, s in enumerate(solids):
        g = s.moved(at)
        b = g.BoundingBox()
        box = b if box is None else box.add(b)
        for n in ("frame", "keeper_front", "keeper_rear", "bar", "cover"):
            if (v := vol(g, p[n])) > TINY:
                hits[f"solid {i} / {n}"] = round(v, 2)
    return {"solids": len(solids), "box_mm": [round(v, 2) for v in (box.xmin, box.xmax, box.ymin, box.ymax, box.zmin, box.zmax)],
            "overlaps_mm3": hits, "ok": not hits}


def files(third):
    """STEP read back against the generator, STL against STEP."""
    rows, ok = {}, True
    for stem, (make, turn, _) in list({**R.PRINTS, **R.CELL}.items())[third::3]:
        src = make().val()
        back = cq.importers.importStep(str(HERE / "step" / f"{stem}.step"))
        m = tm.load_mesh(HERE / "stl" / f"{stem}.stl")
        v, w = src.Volume(), back.val().Volume()
        good = (len(back.solids().vals()) == 1 and back.val().isValid() and abs(v - w) < 1e-4 * v and m.is_volume
                and abs(m.volume - v) < 0.01 * v and abs(m.bounds[0, 2]) < 1e-3 and max(m.extents) < 250)
        ok &= bool(good)
        rows[stem] = {"size_mm": m.extents.round(2).tolist(), "cm3": round(v / 1000, 2), "ok": bool(good)}
    return {"parts": rows, "ok": ok}


def assembly_files():
    """STEP assembly, GLB and JSON against each other."""
    data = json.loads((HERE / "rack.json").read_text())
    asm = cq.importers.importStep(str(HERE / "rack.step"))
    glb = tm.load_scene(HERE / "rack.glb", process=False)
    names = {n for n, _, _ in R.rack_parts()}
    b = asm.val().BoundingBox()
    want = np.array(data["bounds_mm"])
    checks = {
        "step_solids_at_least_one_per_part": len(asm.solids().vals()) >= len(names),
        "step_matches_bounds": bool(np.allclose([[b.xmin, b.ymin, b.zmin], [b.xmax, b.ymax, b.zmax]], want, atol=0.15)),
        "glb_metres_matches_bounds": bool(np.allclose(glb.bounds * 1000, want, atol=0.05)),
        "glb_has_every_named_part": names == set(glb.geometry),
        "ten_ports": list(data["ports"]) == R.PORTS and all(abs(np.linalg.norm(p["direction"]) - 1) < 1e-9 for p in data["ports"].values()),
        "ports_sit_on_sheaths": all(np.allclose((glb.geometry[n + "_sheath"].bounds.mean(0) * 1000)[[0, 2]], [p["xyz"][0], p["xyz"][2]], atol=0.05)
                                    and abs(glb.geometry[n + "_sheath"].bounds[1, 1] * 1000 - p["xyz"][1]) < 0.05 for n, p in data["ports"].items()),
        "counts_match_stl": all((HERE / "stl" / f"{s}.stl").exists() for s in {**data["counts"], **data["first_fit_counts"]}),
    }
    return {**checks, "solids": len(asm.solids().vals()), "named_parts": len(names), "ok": all(checks.values())}


def travel_table():
    """Turns, resolution and pull. Travel need comes from selection/results.json."""
    out, ok = {"flexors": {}}, True
    f, s = R.KINDS["flex"]["pitch"], R.KINDS["side"]["pitch"]
    for n, r in STUDY.items():
        out["flexors"][n] = {"need_mm": r["line_mm"], "turn_deg": round(degrees(r["line_mm"] / f), 1)}
    full = degrees(NEED_MM / f)
    out["flexor_need_mm"], out["flexor_need_deg"] = NEED_MM, round(full, 1)
    out["flexor_one_wrap_limit_deg"], out["dead_wrap_when_paid_out_deg"] = 340, round(340 - full, 1)
    out["side"] = {f"{mm} mm": {"turn_deg": round(degrees(mm / s), 1), "dead_wrap_deg": round(340 - degrees(mm / s), 1)} for mm in (2, 5, 10)}
    out["mm_per_count"] = {"flex": round(2 * pi * f / 4096, 4), "side": round(2 * pi * s / 4096, 4)}
    out["backlash_0.5deg_mm"] = {"flex": round(radians(0.5) * f, 3), "side": round(radians(0.5) * s, 3)}
    out["pull_N"] = {k: {"rated": round(RATED_NMM / r, 0), "stall": round(STALL_NMM / r, 0)} for k, r in (("flex", f), ("side", s))}
    out["torque_limit_percent_of_6V_stall"] = {f"{n} N": {"flex": round(100 * n * f / STALL_NMM, 1), "side": round(100 * n * s / STALL_NMM, 1)} for n in (15, 25, 40)}
    ok = full + 60 < 340 and all(v["turn_deg"] < 280 for v in out["flexors"].values()) and out["side"]["10 mm"]["turn_deg"] < 280
    return {**out, "ok": ok}


def capture():
    """Openings a slack 0.5 mm line would have to pass, over the horn height tolerance."""
    out, ok = {}, True
    for kind, k in R.KINDS.items():
        radial = k["keeper"] - k["core"]
        low = 0.5  # keeper underside to the lower flange, by construction
        up = (0.9 + 1.3 - 1.5) / 2 ** 0.5
        t = R.HORN_TOP_TOL
        out[kind] = {"core_to_keeper_mm": round(radial, 2), "two_lines_mm": 2 * R.LINE,
                     "below_keeper_mm": [round(low - t, 2), low, round(low + t, 2)],
                     "above_keeper_mm": [round(up - t / 2 ** 0.5, 2), round(up, 2), round(up + t / 2 ** 0.5, 2)],
                     "flange_overlap_mm": {"below": round(R.FLANGE_R - k["keeper"], 2), "above_at_lobes": round(k["top"] - k["keeper"], 2)}}
        ok &= radial < 2 * R.LINE and min(low - t, up - t) > 0.1 and k["top"] - k["keeper"] > 1.5
    # meshes must agree with the numbers above
    for kind in R.KINDS:
        p = single(kind)
        d = [gap(p[kind + "1_spool"], p[n]) for n in ("keeper_front", "keeper_rear")]
        out[kind]["measured_nearest_mm"] = d
        ok &= all(abs(v - out[kind]["above_keeper_mm"][1]) < 0.03 for v in d)
    out["note"] = "The single line slot in the front keeper is the only full-height opening. Set HORN_TOP from the first horn."
    return {**out, "ok": bool(ok)}


def strength():
    """Hand calculations at a line pull T. PETG across layers taken as 20 MPa, along them 40 MPa (I, not measured)."""
    rows = {}
    for T in (25, 40, 70):
        rc, lever = R.KINDS["side"]["core"], R.GROOVE / 2
        tau = 2 * T * R.KINDS["side"]["pitch"] / (pi * rc ** 3)
        sig = 4 * T * lever / (pi * rc ** 3)
        arm = 3.95  # jack tip to the pocket side, bar rear wall as a cantilever
        wall = 6 * T * arm / (R.BAR_H * R.BAR_T ** 2)
        neck_w, m = 2 * (R.PITCH / 2 - 10.6), T * (R.Z_LINE - R.Z0 + R.DECK / 2)
        rib = 2.4 * (R.DECK + 12) ** 2 / 6 + (neck_w - 2.4) * R.DECK ** 2 / 6
        rows[f"{T} N"] = {
            "small_drum_core_MPa": round(hypot(sig, 1.732 * tau), 1), "bar_rear_wall_MPa": round(wall, 1),
            "deck_beside_horn_MPa": round(m / rib, 1),
            "horn_screw_shear_N": round(T * R.KINDS["flex"]["pitch"] / 4 / 7, 1),
            "liner_end_MPa": round(T / (pi * (1.0 ** 2 - (R.LINE_BORE / 2) ** 2)), 1),
            "anchor_share_after_100deg": round(exp(-0.15 * radians(100)), 2)}
    s = rows["40 N"]
    return {"at_line_pull": rows, "note": "Bare PTFE creeps at roughly 10 MPa, so the liner end limits steady pull to about 20 N "
            "without a metal ferrule. Stall would pull "
            + " and ".join(f"{STALL_NMM / R.KINDS[k]['pitch']:.0f} N on a {w}" for k, w in (("flex", "flexor"), ("side", "small drum"))) + ": the torque limit is mandatory.",
            "ok": s["small_drum_core_MPa"] < 10 and s["bar_rear_wall_MPa"] < 13 and s["deck_beside_horn_MPa"] < 13}


def main():
    jobs = {f"{f.__name__}_{k}": (f, k) for k in R.KINDS for f in (static, turning, travel, access)}
    jobs |= {f.__name__: (f,) for f in (tray_check, assembly_files, travel_table, capture, strength)}
    jobs |= {f"files_{i + 1}": (files, i) for i in range(3)}
    jobs |= {f"case_{Path(f).stem}": (real_case, f) for f in sys.argv[1:]}
    with ProcessPoolExecutor(6) as pool:
        runs = {n: pool.submit(*j) for n, j in jobs.items()}
        out = {n: r.result() for n, r in runs.items()}
    ok = all(v["ok"] for v in out.values())
    report = {"status": "CAD checks only, nothing printed or powered", "all_checks_pass": ok, **out}
    (HERE / "report.json").write_text(json.dumps(report, indent=1) + "\n")
    for n, v in out.items():
        print("ok  " if v["ok"] else "FAIL", n, "" if v["ok"] else json.dumps(v)[:900])
    return not ok


if __name__ == "__main__":
    sys.exit(main())
