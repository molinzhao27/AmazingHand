"""Check the two trials against the finished palm, then slice their plates. Run from cad/personal:

    python -m hardware.trials.check           # CAD only, under 1 min, writes nothing
    python -m hardware.trials.check --slice   # adds the Kobra X slicer, writes report.json and plates/*.3mf

Slicing uses printing/check_slicing.py job(): network denied, G-code only in a temporary folder.
"""

import json
import sys
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh as tm

from hardware.bridge import closest
from hardware.frames import ASM, JOINT_LIMITS, LINKS, Kinematics, rotation, write
from hardware.knuckles import module as km
from hardware.thumb.module import build as thumb_module
from hardware.trials import trials as t
from palm import box, rod
from printing import check_slicing as slicer
from rig import HERE

LINE = 0.5
KEY = 2.0  # straight path for a 0.9 mm hex key and for the 2 mm dowel
CLAMP_X = 14.0  # width each side of the knuckle that a small clamp needs


def solids():
    asm = cq.Assembly.importStep(str(ASM / "hand_10.step"))
    return {c.name: c.obj.moved(c.loc).Solids()[0] for c in asm.children}


def vol(a, b):
    return a.intersect(b).Volume()


def worst(points, solid):
    return round(min(rod(a, b, LINE).distance(solid) for a, b in zip(points, points[1:])), 3)


def moved(shape, m):
    return shape.moved(km._loc(m))


def index_checks(s, foot, whole):
    out, ok = {}, {}
    k = km.build("index")
    crop = t.knuckle_crop(whole)
    # Check the entire fixed knuckle survives cutting the neighbouring
    # rail. Comparing the finished part with the same crop cannot catch it.
    lost = k["fixed"].cut(foot).Volume()
    out["whole_clevis_missing_mm3"] = round(lost, 5)
    ok["whole_clevis_present"] = lost < .01
    above = box(0, t.CUT + t.COLLAR + 50, 0, 300, 100, 300)
    a, b = foot.intersect(above), crop.intersect(above)
    out["joint_differs_from_palm_mm3"] = round(a.cut(b).Volume() + b.cut(a).Volume(), 4)
    ok["joint_is_the_palms_own"] = out["joint_differs_from_palm_mm3"] < 0.01
    out["palm_material_missing_mm3"] = round(crop.cut(foot).Volume(), 4)  # foot bores must not nick the strut
    ok["strut_is_whole"] = out["palm_material_missing_mm3"] < 0.01

    runs = t.approaches()
    air = {}
    for name in ("flex", "side"):
        p = runs["index_" + name][1:]
        air[name] = {"in_palm": worst(p, whole), "in_trial": worst(np.array([p[0], p[1]]), foot)}
    air["return_tail"] = {"in_trial": worst(t.foot_lines(k)["return"], foot)}
    out["line_surface_to_petg_mm"] = air
    ok["same_line_clearance_as_palm"] = all(abs(air[n]["in_palm"] - air[n]["in_trial"]) < 0.01 for n in ("flex", "side"))
    ok["foot_and_tail_clear"] = air["return_tail"]["in_trial"] > 0.2

    h = Kinematics()
    top = foot.intersect(box(0, t.CUT - 50 + 0.02, 0, 300, 100, 300))  # foot, without the clevis it bears on
    grip, near = 0.0, 999.0
    limits = [np.array([h.specs['index'].seat_deg, 0., 0.]), h.rest["index"][1:], JOINT_LIMITS["index"]]
    for q in np.linspace(*k["limits"], 6):
        swing = h.side("index", q)
        grip = max(grip, vol(moved(s["index_base"], swing), foot))
        for bend in limits:
            pose = dict(h.rest) | {"index": np.r_[q, bend]}
            m = h.transforms(pose)
            for i, part in zip(LINKS["index"], ("proximal", "middle", "distal")):
                body = moved(s["index_" + part], m[i])
                grip = max(grip, vol(body, foot))
                near = min(near, body.distance(top))
    out["overlap_through_swing_and_full_curl_mm3"] = round(grip, 4)
    out["curled_finger_to_foot_mm"] = round(near, 1)
    ok["finger_free"] = grip < 0.01 and near > 3

    frame, g = k["frame"], km.Geometry("index", km.dimensions()["index"])
    at = lambda u, v, z: frame[:3, :3] @ [g.s * u, v - g.P, z] + frame[:3, 3]
    paths = {"dowel": (0, 0, g.z2, 40, KEY - 0.1), "play_screw": (0, km.PLAY_V, g.top(km.PLAY_V) + 0.4, 40, KEY),
             "return_clamp": (-g.k.arm, km.CLAMP_V, 4.0, 40, KEY), "drift": (0, 0, g.zl0 - 30, g.zl0 + 0.3, 0.9)}
    hits = {n: round(vol(rod(at(u, v, z0), at(u, v, z1), d), foot), 4) for n, (u, v, z0, z1, d) in paths.items()}
    out["tool_path_overlap_mm3"] = hits
    ok["dowel_and_keys_reach"] = max(hits.values()) < 0.01

    body = crop.BoundingBox()
    out["clamp_land_each_side_mm"] = [round(body.xmin - t.FOOT_X[0], 1), round(t.FOOT_X[1] - body.xmax, 1)]
    ok["room_for_two_clamps"] = min(out["clamp_land_each_side_mm"]) > CLAMP_X
    exits = {n: t.CUT - t.FOOT_T for n in t.foot_lines(k)}
    z = {n: float(a[2] + (b - a)[2] * (y - a[1]) / (b - a)[1]) for (n, (a, b)), y in zip(t.foot_lines(k).items(), exits.values())}
    out["line_exit_past_desk_edge_mm"] = {n: round(t.EDGE_Z - v, 2) for n, v in z.items()}
    ok["lines_clear_the_desk"] = min(out["line_exit_past_desk_edge_mm"].values()) > 2.0

    # Plain bending of solid sections under a palmward pull at a straight fingertip.
    mesh = tm.load(HERE / "hardware/trials/stl/index_knuckle_foot.stl")
    mesh.apply_transform(json.loads((t.DEST / "manifest.json").read_text())["new_parts"]["index_knuckle_foot"]["print_to_hand"])
    tip = h.points(dict(h.rest) | {"index": np.r_[0, 0, 0, 0]})["index"][-1][1]
    stress = {}
    for y in (60.5, 62.0, 65.2, 67.0):
        cut = mesh.section([0, 1, 0], [0, y, 0])
        flat = cut.to_2D(to_2D=np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, y], [0, 0, 0, 1.0]]))[0]
        poly = max(flat.polygons_full, key=lambda p: p.area)
        c = np.array(poly.centroid.coords[0])
        x = np.array(poly.exterior.coords) - c
        cross = x[:-1, 0] * x[1:, 1] - x[1:, 0] * x[:-1, 1]
        inertia = abs((cross * (x[:-1, 1] ** 2 + x[:-1, 1] * x[1:, 1] + x[1:, 1] ** 2)).sum()) / 12
        stress[f"y{y:g}"] = round(5.0 * (tip - y) * np.abs(x[:, 1]).max() / inertia, 1)
    out["bending_mpa_at_5N_fingertip"] = stress
    return out, ok


def thumb_checks(s, heel, whole):
    out, ok = {}, {}
    out["outside_palm_mm3"] = round(heel.cut(whole).Volume(), 4)
    ok["heel_is_the_palms_own"] = out["outside_palm_mm3"] < 0.01
    module = thumb_module("thumb")
    out["fork_missing_mm3"] = round(module["fixed"].cut(heel).Volume() - module["fixed"].cut(whole).Volume(), 4)
    ok["fork_is_whole"] = abs(out["fork_missing_mm3"]) < 0.01
    runs = t.approaches()
    ports = {n: p for n, p in runs.items() if p[0, 0] < 0}
    air = {}
    for n, p in ports.items():
        d = p[2] - p[1]
        short = [p[0], p[1], p[1] + d * min(1, (t.HEEL_Y - p[1, 1]) / d[1])]
        air[n] = worst(short, heel)
    out["line_surface_to_petg_mm"] = air
    ok["five_lines_clear"] = min(air.values()) > 0.5
    a, b = (runs[n] for n in ("index_side", "thumb_flex"))
    pairs = [closest(a[i], a[i + 1], b[j], b[j + 1]) for i in range(2) for j in range(2)]
    out["index_side_to_thumb_flex_mm"] = round(min(pairs) - LINE, 2)
    hit, side = 0.0, 99.0
    line = rod(*runs["index_side"][1:], LINE)
    for q in np.linspace(*module["limits"], 7):
        c = moved(s["thumb_carrier"], rotation(module["pivot"], module["axis"], q))
        hit, side = max(hit, vol(c, heel)), min(side, c.distance(line))
    out["carrier_overlap_0_to_36_deg_mm3"], out["carrier_to_index_side_line_mm"] = round(hit, 4), round(side, 2)
    ok["carrier_swings_free"] = hit < 0.01 and side > 1
    return out, ok


def trial_solids():
    built = cq.importers.importStep(str(t.DEST / "trials.step")).solids().vals()
    if len(built) != 2 or not all(b.isValid() for b in built):
        raise ValueError("trials.step does not hold two valid solids")
    return sorted(built, key=lambda b: -b.Center().y)


def cad_check(which):
    s, (foot, heel) = solids(), trial_solids()
    return index_checks(s, foot, s["palm_10"]) if which == "index" else thumb_checks(s, heel, s["palm_10"])


def files_ok(manifest):
    """STLs match the manifest, stand on the bed, and carry the palm's print rotation."""
    ok, palm = {}, np.array(json.loads((ASM / "hand_10.json").read_text())["parts"]["palm_10"]["print_to_hand"])
    for n, p in {**manifest["new_parts"], **manifest["reused_parts"]}.items():
        m = tm.load(HERE / p["stl"])
        ok[n] = bool(m.is_volume and m.body_count == 1 and abs(m.bounds[0, 2]) < 0.005 and t.digest(HERE / p["stl"]) == p["sha256_16"])
        if "print_to_hand" in p:
            ok[n] &= bool(np.allclose(np.array(p["print_to_hand"])[:3, :3], palm[:3, :3]))
    return ok


def jobs(manifest):
    parts = {**manifest["new_parts"], **manifest["reused_parts"]}
    group = lambda g: [HERE / p["stl"] for p in parts.values() if p["plate"] == g]
    return {"trial_knuckle": (group("knuckle"), False), "trial_finger": (group("finger"), False),
            "trial_thumb_heel": (group("thumb_heel"), True), "trial_thumb_carrier": (group("thumb_carrier"), False)}


def plate(name, files, supports):
    with tempfile.TemporaryDirectory(prefix="trial_") as tmp:
        r = slicer.job(name, files, supports, Path(tmp), False)
        folder = Path(tmp) / name
        if supports:  # no support may stand in the five ports
            part = json.loads((t.DEST / "manifest.json").read_text())["new_parts"]["thumb_heel"]
            m = np.linalg.inv(np.array(part["print_to_hand"]))
            m[:3, 3] += tm.load(folder / "in/thumb_heel.stl").bounds[0] - tm.load(HERE / part["stl"]).bounds[0]
            code, = (folder / "again").glob("plate_*.gcode")
            pts = np.vstack([p for z, p in slicer.read_gcode(code.read_text(errors="ignore"))[1].items() if z <= 11.4])
            gap = {n: round(float(np.linalg.norm(pts - tm.transform_points(p[:1], m)[0, :2], axis=1).min()), 2)
                   for n, p in t.approaches().items() if p[0, 0] < 0}
            r["support_to_port_axis_mm"], r["checks"]["ports_have_no_support"] = gap, min(gap.values()) > 2.05
        if all(r["checks"].values()):
            (t.DEST / "plates").mkdir(exist_ok=True)
            (t.DEST / "plates" / f"{name}.3mf").write_bytes((folder / "clean.3mf").read_bytes())
        r.pop("settings_in_gcode")
        return r


def main():
    manifest = json.loads((t.DEST / "manifest.json").read_text())
    slicing = "--slice" in sys.argv
    with ProcessPoolExecutor(6) as pool:  # CAD checks and plates do not depend on each other
        cad = {"index_knuckle": pool.submit(cad_check, "index"), "thumb_heel": pool.submit(cad_check, "thumb")}
        runs = {n: pool.submit(plate, n, *spec) for n, spec in jobs(manifest).items()} if slicing else {}
        result = {"files": ({}, files_ok(manifest)), **{n: c.result() for n, c in cad.items()}}
        plates = {n: c.result() for n, c in runs.items()}
    report = {"status": "CAD and slicer only, nothing printed or pulled",
              **{n: {"checks": ok, **data} for n, (data, ok) in result.items()}}
    good = all(all(ok.values()) for _, ok in result.values())
    if slicing:
        report["plates"] = plates
        good &= all(all(p["checks"].values()) for p in report["plates"].values())
        report["all_checks_pass"] = good
        write(t.DEST / "report.json", report)
    print(json.dumps(report, indent=1, default=str))
    print("ALL CHECKS PASS" if good else "CHECKS FAILED")
    return not good


if __name__ == "__main__":
    raise SystemExit(main())
