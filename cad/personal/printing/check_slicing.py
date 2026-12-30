"""Slice the personal hand for a Kobra X (0.4 mm nozzle) with the real Anycubic Slicer Next CLI and check the result.

Run from anywhere:  .venv/bin/python cad/personal/printing/check_slicing.py [--save-3mf]

Writes report.json. G-code exists only in a temporary folder that is deleted. The slicer runs in macOS sandbox-exec
with networking denied and an empty data folder, so it cannot reach a printer or read saved accounts.
--save-3mf keeps arranged projects without G-code in plates/ (ignored by git). Needs trimesh, shapely, networkx.
"""

import argparse
import ast
import getpass
import hashlib
import json
import math
import re
import socket
import subprocess
import tempfile
import zipfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import trimesh
from shapely import MultiPoint, Point, Polygon
from shapely.ops import unary_union

HERE = Path(__file__).resolve().parent
PERSONAL = HERE.parent
APP = Path("/Applications/AnycubicSlicerNext.app/Contents")
PROF = APP / "Resources/profiles/Anycubic"
TAIL = "@Anycubic Kobra X 0.4 nozzle"
MACHINE = PROF / "machine/Anycubic Kobra X 0.4 nozzle.json"
PROCESS = PROF / f"process/0.16mm Standard {TAIL}.json"
FILAMENT = PROF / f"filament/Anycubic PETG {TAIL}.json"
TIMEOUT, BED, GAP, LAYER, FIRST = 240, 260.0, 8.0, 0.16, 0.2
SETTINGS = {"layer_height": "0.16", "wall_loops": "4", "sparse_infill_density": "40%", "brim_type": "outer_only",
            "brim_width": "3", "enable_prime_tower": "0", "support_on_build_plate_only": "1"}

ASM = PERSONAL / "assembly/stl"
FINGERS = [ASM / f"{d}_{s}.stl" for d in ("index", "middle", "ring", "little", "thumb")
           for s in ("base", "proximal", "middle", "distal") if (d, s) != ("thumb", "middle")]
COUPON = PERSONAL / "digits/bench/pin_fit_coupon.stl"
JOBS = {  # name: (files, supports)
    "coupon": ([COUPON], False),
    "bench_index_coupon": ([f for f in FINGERS if f.stem.startswith("index")] + [COUPON], False),
    "fingers_19": (FINGERS, False),
    "open_palm": ([ASM / "open_palm.stl"], True),
    "wrist_A_B": ([PERSONAL / f"wrist/stl/{n}.stl" for n in ("A_talon_base", "B_palm_plate")], False),
}
HAND = ("open_palm", "fingers_19", "wrist_A_B")


def layout(files, folder, width=170):
    """Shelf-pack the parts, unrotated, round the bed centre with room for separate brims."""
    parts = sorted(((f, trimesh.load(f)) for f in files), key=lambda p: -p[1].extents[1])
    spots, x, y, row = [], 0.0, 0.0, 0.0
    for f, m in parts:
        w, d = m.extents[:2]
        if x and x + w > width:
            x, y, row = 0.0, y + row + GAP, 0.0
        spots.append((x, y))
        x, row = x + w + GAP, max(row, d)
    far = np.max([np.add(s, m.extents[:2]) for s, (_, m) in zip(spots, parts)], axis=0)
    if far.max() + GAP > BED:
        if width < BED - GAP:
            return layout(files, folder, BED - GAP)
        raise ValueError(f"Plate is too large for the Kobra X with a brim: {far}")
    out = {}
    for s, (f, m) in zip(spots, parts):
        m.apply_translation([*(np.array(s) + BED / 2 - far / 2 - m.bounds[0, :2]), -m.bounds[0, 2]])
        m.export(folder / f.name)
        out[f.stem] = m
    return out


def run_slicer(folder, args):
    """One bounded CLI call: no network, throwaway settings folder."""
    (folder / "data").mkdir(exist_ok=True)
    cmd = ["sandbox-exec", "-p", "(version 1)(allow default)(deny network*)", str(APP / "MacOS/AnycubicSlicerNext"),
           "--debug", "1", "--datadir", str(folder / "data"), "--slice", "0", "--outputdir", str(folder), *args]
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=TIMEOUT)
    codes = list(folder.glob("plate_*.gcode"))
    if r.returncode or len(codes) != 1:
        raise RuntimeError(f"slicer exit {r.returncode}, {len(codes)} plates\n{(r.stdout + r.stderr)[-1500:]}")
    return codes[0].read_text(errors="ignore")


def value(txt, key):
    return re.findall(rf"^; {re.escape(key)} = (.*)$", txt, re.M)[-1].strip()


def read_gcode(txt):
    """Filament length by feature, printed extents, support points by height, and each object's outline."""
    if not re.search(r"^M83", txt, re.M):
        raise RuntimeError("expected relative extrusion")
    length, support, xy = {}, {}, []
    kind, x, y, z = "Custom", 0.0, 0.0, 0.0
    for line in txt.splitlines():
        if line.startswith(";TYPE:"):
            kind = line[6:]
        elif line[:3] in ("G0 ", "G1 "):
            w = {k: float(v) for k, v in re.findall(r"([XYZE])(-?\d*\.?\d+)", line.split(";")[0])}
            old, x, y, z = (x, y), w.get("X", x), w.get("Y", y), w.get("Z", z)
            if w.get("E", 0) > 0 and ("X" in w or "Y" in w) and kind != "Custom":
                length[kind] = length.get(kind, 0) + w["E"]
                xy += [old, (x, y)]
                if kind.startswith("Support"):
                    n = max(1, math.ceil(math.dist(old, (x, y))))
                    support.setdefault(round(z, 3), []).extend(np.linspace(old, (x, y), n + 1).tolist())
    objects = {n: Polygon(json.loads(p)) for n, p in re.findall(r"^EXCLUDE_OBJECT_DEFINE NAME=(\S+) .*POLYGON=(\S+)", txt, re.M)}
    return length, {z: np.array(p) for z, p in support.items()}, np.array(xy), objects


def overhangs(mesh, support):
    """Areas that start in mid air or reach > 2 mm past the layer below, and how much of each has support under it."""
    zs = np.r_[FIRST / 2, np.arange(FIRST + LAYER / 2, mesh.bounds[1, 2], LAYER)]
    prev, found = None, []
    for z, s in zip(zs, mesh.section_multiplane([0, 0, 0], [0, 0, 1], zs)):
        if s is None:
            continue
        now = unary_union([p.buffer(0) for p in s.polygons_full])
        if prev is not None:
            new = now.difference(prev.buffer(0.2))
            for g in getattr(new, "geoms", [new]):
                if g.is_empty or g.area < 0.02:
                    continue
                island = not any(p.intersects(prev) for p in getattr(now, "geoms", [now]) if p.intersects(g))
                reach = max(prev.distance(Point(c)) for c in g.segmentize(0.3).exterior.coords)
                if not island and reach < 2:
                    continue
                pts = [ps[((ps > np.subtract(g.bounds[:2], 1)) & (ps < np.add(g.bounds[2:], 1))).all(1)]
                       for h, ps in support.items() if z - 0.8 <= h <= z]
                pts = np.unique(np.vstack(pts).round(1), axis=0) if pts else []
                held = g.intersection(MultiPoint(pts).buffer(1.0)).area / g.area if len(pts) else 0.0
                found.append({"z_mm": round(float(z), 2), "area_mm2": round(g.area, 2), "reach_mm": round(reach, 1),
                              "starts_in_air": island, "supported_share": round(held, 2)})
        prev = now
    return found


def palm_shift(mesh):
    """How far layout() moved the palm. It prints turned 90 deg about x: hand z is -y here and hand y is up."""
    return mesh.bounds[0, :2] - trimesh.load(ASM / "open_palm.stl").bounds[0, :2]


def add_blocker(src, dst, mesh):
    """Put support blockers in a palm project, over the spare wrist holes at hand z 3.6 and 7.2.

    Beams close three of these holes at 12.4 mm. The slicer props up those 2.6 mm ceilings from inside the holes.
    The blockers reach past the ceilings and stay clear of the holes in use. The STL and its mesh are not touched.
    """
    boxes = []
    for x in (-24, 24):
        b = trimesh.creation.box([4, 7.2, 15])
        b.apply_translation([*(palm_shift(mesh) + (x, -5.4)), 7.5])
        boxes.append(b)
    box = trimesh.util.concatenate(boxes)
    add_support_region(src, dst, box)


def add_support_region(src, dst, box):
    """Insert one support-blocker mesh in the plate coordinate system."""
    points = "".join('<vertex x="%.4f" y="%.4f" z="%.4f"/>' % tuple(v) for v in box.vertices)
    faces = "".join('<triangle v1="%d" v2="%d" v3="%d"/>' % tuple(f) for f in box.faces)
    with zipfile.ZipFile(src) as a:
        data = {n: a.read(n).decode() for n in a.namelist() if ".gcode" not in n and not n.endswith("model_settings.config.rels")}
    model, = (n for n in data if n.startswith("3D/Objects/"))
    for name, before, new in (
        (model, " </resources>", f'<object id="3" type="model"><mesh><vertices>{points}</vertices><triangles>{faces}</triangles></mesh></object>'),
        ("3D/3dmodel.model", "   </components>", f'<component p:path="/{model}" objectid="3" transform="1 0 0 0 1 0 0 0 1 0 0 0"/>'),
        ("Metadata/model_settings.config", "  </object>", '<part id="3" subtype="support_blocker"><metadata key="name" value="spare line holes"/>'
                                                          '<metadata key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/></part>')):
        if data[name].count(before) != 1:
            raise RuntimeError(f"unexpected project layout in {name}")
        data[name] = data[name].replace(before, new + "\n" + before)
    with zipfile.ZipFile(dst, "w", zipfile.ZIP_DEFLATED) as b:
        for n, text in data.items():
            b.writestr(n, text)


def line_holes(mesh, support):
    """All ten wrist line holes of the palm: which are in use, and how high support stands in each (None: clear)."""
    src = (PERSONAL / "palm.py").read_text()
    used = {(x, z) for x, z in ast.literal_eval(re.search(r"^LANES = (\{.*?^\})", src, re.S | re.M)[1]).values()}
    thick = float(re.search(r"^PLATE = ([\d.]+)", src, re.M)[1])   # above the heel, support stands in the open
    pts = np.vstack([np.c_[p, np.full(len(p), z)] for z, p in support.items() if z <= thick])
    shift, out = palm_shift(mesh), []
    for x in (-24, 24):
        for z in (-7.2, -3.6, 0, 3.6, 7.2):
            inside = pts[np.hypot(*(pts[:, :2] - shift - (x, -z)).T) < 1.3]
            out.append({"hand_x_z_mm": [x, z], "in_use": (x, z) in used,
                        "support_up_to_mm": float(inside[:, 2].max()) if len(inside) else None})
    return out


def clean_3mf(src, dst):
    """Copy a project without its G-code, then look for anything personal."""
    with zipfile.ZipFile(src) as a, zipfile.ZipFile(dst, "w", zipfile.ZIP_DEFLATED) as b:
        for n in a.namelist():
            if ".gcode" in n or n.endswith("model_settings.config.rels"):
                continue
            data = a.read(n)
            if n.endswith("model_settings.config"):
                data = re.sub(rb'\s*<metadata key="gcode_file"[^>]*/>', b"", data)
            b.writestr(n, data)
    with zipfile.ZipFile(dst) as a:
        names, text = a.namelist(), "\n".join(a.read(n).decode(errors="ignore") for n in a.namelist())
        cfg = json.loads(a.read("Metadata/project_settings.config"))
    whole = [rf"(?<!\w){re.escape(w)}(?!\w)" for w in (getpass.getuser(), socket.gethostname().split(".")[0])]
    remote = [k for k, v in cfg.items() if re.search(r"^print_?host$|apikey|api_key|password|printhost_(user|port|cafile)|webui", k)
              and any(v if isinstance(v, list) else [v])]
    hits = [w for w in (*whole, "/Users/", "/var/folders", "/private/") if re.search(w, text, re.I)]
    mail = re.findall(r"[\w.+-]+@[\w-]+\.(?:com|net|org|edu|io)\b", text)
    return {"gcode_inside": any("gcode" in n for n in names), "personal_text_hits": len(hits) + len(mail),
            "printer_connection_fields_set": remote, "printer_preset": cfg["printer_settings_id"],
            "filament_type": cfg["filament_type"]}


def job(name, files, supports, root, save, *, blocker=None):
    folder = root / name
    (folder / "in").mkdir(parents=True)
    meshes = layout(files, folder / "in")
    proc = json.loads(PROCESS.read_text()) | SETTINGS | {"enable_support": str(int(supports))}
    (folder / "process.json").write_text(json.dumps(proc))
    txt = run_slicer(folder, ["--load-settings", f"{MACHINE};{folder / 'process.json'}", "--load-filaments", str(FILAMENT),
                              "--load-filament-ids", ",".join("1" * len(files)), "--arrange", "0",
                              "--export-3mf", f"{name}.3mf", *(str(folder / "in" / f"{n}.stl") for n in meshes)])
    plain = None
    if blocker is not None:
        blocker(folder / f"{name}.3mf", folder / "blocked.3mf", meshes)
        (folder / "plate_1.gcode").unlink()
        txt = run_slicer(folder, ["--export-3mf", f"{name}.3mf", str(folder / "blocked.3mf")])
    if "open_palm" in meshes:   # slice again with the blocker, and keep the plain slice to compare
        plain = overhangs(meshes["open_palm"], read_gcode(txt)[1])
        add_blocker(folder / f"{name}.3mf", folder / "blocked.3mf", meshes["open_palm"])
        (folder / "plate_1.gcode").unlink()
        txt = run_slicer(folder, ["--export-3mf", f"{name}.3mf", str(folder / "blocked.3mf")])
    length, support, xy, objects = read_gcode(txt)
    used = {k: value(txt, k) for k in (*SETTINGS, "enable_support", "filament_type", "printer_settings_id",
                                       "nozzle_temperature", "textured_plate_temp", "curr_bed_type",
                                       "support_type", "support_threshold_angle")}
    grams = float(value(txt, "filament used [g]"))
    per_mm = math.pi * 1.75 ** 2 / 4 / 1000 * 1.23
    outlines = list(objects.values())
    gap = min((a.distance(b) for i, a in enumerate(outlines) for b in outlines[:i]), default=None)
    with zipfile.ZipFile(folder / f"{name}.3mf") as z:
        warnings = re.findall(r'<warning msg="([^"]+)"', z.read("Metadata/slice_info.config").decode())
    air = {n: o for n, m in meshes.items() if (o := overhangs(m, support))}
    # The slicer emits an XY convex hull. Compare like shapes, including
    # orientation. An L-shaped rail's centroid is 10.7 mm off its box centre.
    where = []
    for n, mesh in meshes.items():
        hull = MultiPoint(mesh.vertices[:, :2]).convex_hull
        where.append(min((o.hausdorff_distance(hull) for k, o in objects.items()
                          if k.startswith(n + ".stl")), default=999))
    support_g = sum(v for k, v in length.items() if k.startswith("Support")) * per_mm
    checks = {
        "part_count": len(objects) == len(files) == len(meshes),
        "petg_only": used["filament_type"] == "PETG" and not re.search(r"^T[1-9]", txt, re.M),
        "settings_applied": all(used[k] == v for k, v in SETTINGS.items()) and used["enable_support"] == str(int(supports)),
        "kobra_x_0.4": used["printer_settings_id"] == MACHINE.stem,
        "brim_printed": length.get("Brim", 0) > 0,
        "supports_as_planned": (support_g > 0) == supports,
        "on_bed": bool(xy.min() >= 0 and xy.max() <= BED),
        "placed_as_laid_out": max(where) < 6,
        "brims_separate": gap is None or gap > 2 * 3.1,
        "no_unsupported_start_in_air": all(o["supported_share"] > 0 for v in air.values() for o in v if o["starts_in_air"]),
    }
    out = {"parts": sorted(meshes), "time": value(txt, "estimated printing time (normal mode)"), "grams_total": grams,
           "grams_support": round(support_g, 2), "grams_brim": round(length.get("Brim", 0) * per_mm, 2),
           "printed_xy_mm": [xy.min(0).round(1).tolist(), xy.max(0).round(1).tolist()],
           "smallest_part_gap_mm": gap and round(gap, 1), "slicer_warnings": warnings, "settings_in_gcode": used,
           "overhangs_reaching_2mm_or_starting_in_air": air, "checks": checks}
    if plain is not None:
        holes = out["line_holes"] = line_holes(meshes["open_palm"], support)
        loss = [(a["supported_share"] - b["supported_share"], a["starts_in_air"]) for a, b in zip(plain, air["open_palm"], strict=True)]
        out["support_share_lost_to_blocker"] = {"starting_in_air": round(max(v for v, start in loss if start), 2),
                                                "any_overhang": round(max(v for v, _ in loss), 2)}
        checks["five_used_line_holes_clear"] = [h["support_up_to_mm"] for h in holes if h["in_use"]] == [None] * 5
        checks["all_ten_line_holes_clear"] = [h["support_up_to_mm"] for h in holes] == [None] * 10
        checks["blocker_keeps_other_supports"] = all(v <= (0.02 if start else 0.15) for v, start in loss)
    clean = folder / "clean.3mf"
    out["project_3mf"] = clean_3mf(folder / f"{name}.3mf", clean)
    again = folder / "again"
    again.mkdir()
    txt = run_slicer(again, [str(clean)])
    out["project_3mf"]["resliced"] = {"time": value(txt, "estimated printing time (normal mode)"),
                                      "grams_total": float(value(txt, "filament used [g]"))}
    p = out["project_3mf"]
    if plain is not None:   # the saved project must carry the blocker too
        checks["project_3mf_keeps_line_holes_clear"] = line_holes(meshes["open_palm"], read_gcode(txt)[1]) == holes
    checks["project_3mf_clean"] = not (p["gcode_inside"] or p["personal_text_hits"] or p["printer_connection_fields_set"])
    checks["project_3mf_reslices_the_same"] = abs(p["resliced"]["grams_total"] - grams) < 0.02 * grams
    if save:
        (HERE / "plates").mkdir(exist_ok=True)
        (HERE / "plates" / f"{name}.3mf").write_bytes(clean.read_bytes())
    return out


def seconds(t):
    return sum(int(n) * {"d": 86400, "h": 3600, "m": 60, "s": 1}[u] for n, u in re.findall(r"(\d+)([dhms])", t))


def inputs():
    files = sorted({f for fs, _ in JOBS.values() for f in fs})
    rel = [str(f.relative_to(PERSONAL)) for f in files]
    git = lambda *a: subprocess.run(["git", "-C", str(PERSONAL), *a], capture_output=True, text=True, check=True).stdout.strip()
    expected = json.loads((PERSONAL / "assembly/hardware.json").read_text())["print_extents_mm"]
    hand = {f.stem: trimesh.load(f) for f in ASM.glob("*.stl")}
    checks = {
        "assembly_has_the_20_expected_parts": set(hand) == set(expected) == {f.stem for f in FINGERS} | {"open_palm"} and len(hand) == 20,
        "sizes_match_hardware_json": all(np.allclose(hand[n].extents, e, atol=0.02) for n, e in expected.items()),
        "ring_shortening_is_3mm": json.loads((PERSONAL / "profile.json").read_text())["variants"]["slim"]["ring_shortening_mm"] == 3.0,
        "all_watertight": all(trimesh.load(f).is_watertight for f in files),
        "stl_files_committed_unchanged": len(git("ls-files", *rel).splitlines()) == len(files) and not git("status", "--porcelain", "--", *rel),
    }
    return {"commit": git("log", "-1", "--format=%h", "--", *rel), "checks": checks,
            "sha256_16": {r: hashlib.sha256(f.read_bytes()).hexdigest()[:16] for r, f in zip(rel, files)}}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--save-3mf", action="store_true", help="keep arranged projects without G-code in plates/")
    save = ap.parse_args().save_3mf
    source = inputs()
    with tempfile.TemporaryDirectory(prefix="kobra_x_") as tmp, ProcessPoolExecutor(3) as pool:
        runs = {n: pool.submit(job, n, *spec, Path(tmp), save) for n, spec in JOBS.items()}
        plates = {n: r.result() for n, r in runs.items()}
    total = sum(seconds(plates[n]["time"]) for n in HAND)
    version = re.search(r"<key>CFBundleShortVersionString</key>\s*<string>([^<]+)", (APP / "Info.plist").read_text())
    ok = all(all(x["checks"].values()) for x in (source, *plates.values()))
    report = {"status": "sliced only, nothing printed", "all_checks_pass": ok,
              "slicer": f"AnycubicSlicerNext {version and version.group(1)}",
              "presets": {p.stem: json.loads(p.read_text())["version"] for p in (MACHINE, PROCESS, FILAMENT)},
              "whole_hand": {"plates": list(HAND), "parts": sum(len(plates[n]["parts"]) for n in HAND),
                             "time": f"{total // 3600}h {total % 3600 // 60}m",
                             "grams_total": round(sum(plates[n]["grams_total"] for n in HAND), 2)},
              "inputs": source, "plates": plates}
    (HERE / "report.json").write_text(json.dumps(report, indent=1) + "\n")
    print(json.dumps(report["whole_hand"]), "ALL CHECKS PASS" if ok else "CHECKS FAILED")
    for n, p in plates.items():
        print(f"{n}: {len(p['parts'])} parts, {p['time']}, {p['grams_total']} g, support {p['grams_support']} g,",
              "failed: " + (", ".join(k for k, v in p["checks"].items() if not v) or "none"))
    return not ok


if __name__ == "__main__":
    raise SystemExit(main())
