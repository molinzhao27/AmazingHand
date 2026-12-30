"""Slice the desk rack for the Kobra X (0.4 mm nozzle, PETG) and check the sliced lines against the parts.

    python plates.py                 all plates: plates/*.3mf, report.json, plates.png
    python plates.py 01 02           only these plates: writes their .3mf, leaves report.json alone

Reads ../rack/stl and ../rack/rack.json and changes neither. Uses the presets, network-off sandbox and temporary folders
of cad/personal/printing/check_slicing.py. One slicer call at a time, each stopped after 240 s. G-code is thrown away.
"""

import hashlib
import importlib.util
import json
import re
import sys
import tempfile
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import shapely
import trimesh
from shapely import LineString, Point, Polygon
from shapely.ops import linemerge, unary_union

HERE = Path(__file__).resolve().parent
RACK = HERE.parent / "rack"
spec = importlib.util.spec_from_file_location("check_slicing", HERE.parents[2] / "printing/check_slicing.py")
cs = importlib.util.module_from_spec(spec)
spec.loader.exec_module(cs)

# ---- settings on top of the hand's own (0.16 mm, 4 walls, 40 % infill, 3 mm brim)
BASE = cs.SETTINGS | {"enable_support": "0", "counterbore_hole_bridging": "partiallybridge"}
STYLE = {
    "brim": BASE,
    "round": BASE | {"brim_type": "no_brim"},  # a brim would leave a burr on the drum rim, which runs 0.45 mm from the guard
    "thin": BASE | {"brim_type": "no_brim", "elefant_foot_compensation": "0", "initial_layer_line_width": "0.42"},  # else the 0.45 mm shim wall is lost
}
LS, SS = [f"shim_large_{t}" for t in ("0p5", "1p0", "1p5")], [f"shim_small_{t}" for t in ("0p5", "1p0", "1p5")]
PLATES = {  # name: (style, times to print, rows of parts from front to back)
    "01_hole_coupon": ("brim", 1, [["fit_coupon"]]),
    "02_horn_coupon": ("round", 1, [["large_drum", "small_drum", "centre_plug_large", "centre_plug_small"]]),
    "03_shims_spacers": ("thin", 1, [[s] * 8 for s in LS] + [[s] * 12 for s in SS] + [["eq_spacer"] * 4] * 3),
    "04_first_drives": ("brim", 1, [["large_cradle", "large_guard", "small_cradle", "small_guard"],
                                    ["link_base", "link_lid", "link_shuttle", "link_shuttle", "port_single", "gauge_eye"]]),
    "05_large_drives": ("brim", 1, [["large_cradle"] * 3, ["large_guard"] * 3]),
    "06_small_drives": ("brim", 1, [["small_cradle"] * 5, ["small_guard"] * 5]),
    "07_drums": ("round", 1, [["large_drum"] * 3, ["small_drum"] * 5]),
    "08_beams": ("brim", 2, [["beam_a"], ["beam_b"], ["beam_c"]]),
    "09_links": ("brim", 1, [["link_base"] * 5 + ["link_shuttle"] * 4, ["link_lid"] * 5 + ["link_shuttle"] * 4]),
    "10_rails_ports": ("brim", 1, [["rail_left", "rail_right", "pull_pin", "glide", "glide"], ["port_single"] * 5 + ["link_shuttle"] * 2]),
}
SKIN = {"large_guard": 4.0, "small_guard": 4.0}  # thickness under the screw heads, GUARD_GRIP in rack.py
GAP = 9.0
CLOSED_WALL_OK = {"port_single"}  # 0.4 mm wall beside each screw head pocket, too thin for one line. Harmless


def skinned(stem):
    """The part as printed. Guards get a 0.16 mm skin across each screw hole, where the wide head pocket ends.

    The guard prints roof down, so the 3.4 mm hole starts in mid air above a 6.2 mm pocket. With the skin that layer is
    a plain bridge. It covers one layer whatever the height, and a 3.4 mm drill or the screw opens it.
    """
    m = trimesh.load(RACK / f"stl/{stem}.stl")
    if stem in SKIN:
        seat = m.bounds[1, 2] - SKIN[stem]
        hole = [Polygon(r) for p in m.section_multiplane([0, 0, 0], [0, 0, 1], [seat + 1])[0].polygons_full for r in p.interiors]
        hole = [h for h in hole if abs(shapely.maximum_inscribed_circle(h, 0.02).length * 2 - 3.4) < 0.1]
        if len(hole) != 2:
            raise RuntimeError(f"{stem}: expected two screw holes, found {len(hole)}")
        plugs = []
        for h in hole:
            c = trimesh.creation.cylinder(1.9, 0.16, sections=48)
            c.apply_translation([*h.centroid.coords[0], seat + 0.08])
            plugs.append(c)
        m = trimesh.boolean.union([m, *plugs], engine="manifold")
    if not m.is_watertight:
        raise RuntimeError(f"{stem} is not watertight")
    return m


def place(rows, folder):
    """Write the turned-as-supplied parts in rows round the bed centre. Returns [(stem, file, mesh)]."""
    parts, y = [], 0.0
    for row in rows:
        x, deep = 0.0, 0.0
        for stem in row:
            m = skinned(stem)
            m.apply_translation([x - m.bounds[0, 0], y - m.bounds[0, 1], -m.bounds[0, 2]])
            parts.append((stem, m))
            x, deep = x + m.extents[0] + GAP, max(deep, m.extents[1])
        y += deep + GAP
    far = np.max([m.bounds[1, :2] for _, m in parts], axis=0)
    if far.max() + 8 > cs.BED:
        raise ValueError(f"plate too large: {far.round(1)}")
    out = []
    for i, (stem, m) in enumerate(parts):
        m.apply_translation([*(cs.BED / 2 - far / 2), 0])
        out.append((stem, folder / f"{i:02d}_{stem}.stl", m))
        m.export(out[-1][1])
    return out


def slice_plate(name, root):
    """The two slicer calls of one plate: from the STLs, then again from the cleaned project."""
    style, _, rows = PLATES[name]
    folder = root / name
    (folder / "in").mkdir(parents=True)
    parts = place(rows, folder / "in")
    (folder / "process.json").write_text(json.dumps(json.loads(cs.PROCESS.read_text()) | STYLE[style]))
    txt = cs.run_slicer(folder, ["--load-settings", f"{cs.MACHINE};{folder / 'process.json'}", "--load-filaments", str(cs.FILAMENT),
                                 "--load-filament-ids", ",".join("1" * len(parts)), "--arrange", "0",
                                 "--export-3mf", f"{name}.3mf", *(str(f) for _, f, _ in parts)])
    clean = folder / "clean.3mf"
    project = cs.clean_3mf(folder / f"{name}.3mf", clean)
    (folder / "again").mkdir()
    again = cs.run_slicer(folder / "again", [str(clean)])
    return parts, txt, project, again


# ---------------------------------------------------------------- what the nozzle draws, against the part
def paths(txt, only):
    """{z: [(points, width, feature)]} of one object, without brim."""
    out, obj, kind, w, x, y, z, cur = {}, None, "", 0.42, 0.0, 0.0, 0.0, None
    for line in txt.splitlines():
        if line.startswith(";TYPE:"):
            kind, cur = line[6:], None
        elif line.startswith(";WIDTH:"):
            w = float(line[7:])
        elif line.startswith("EXCLUDE_OBJECT_START"):
            obj, cur = re.search(r"NAME=(\S+?)\.stl", line)[1] == only, None
        elif line.startswith("EXCLUDE_OBJECT_END"):
            obj = None
        elif line[:3] in ("G0 ", "G1 "):
            q = {k: float(v) for k, v in re.findall(r"([XYZE])(-?\d*\.?\d+)", line.split(";")[0])}
            old, x, y, z = (x, y), q.get("X", x), q.get("Y", y), q.get("Z", z)
            if not ("X" in q or "Y" in q):
                continue
            if q.get("E", 0) > 0 and obj and kind not in ("Brim", "Custom"):
                if cur is None:
                    cur = ([old], w, kind)
                    out.setdefault(round(z, 3), []).append(cur)
                cur[0].append((x, y))
            else:
                cur = None
    return out


def geoms(g):
    return [q for q in getattr(g, "geoms", [g]) if not q.is_empty]


def compare(file, code):
    """One part: closed loops drawn over nothing, bridges, detached pieces, walls left out, and how open the holes are."""
    mesh, layers = trimesh.load(file), paths(Path(code).read_text(errors="ignore"), Path(file).stem)
    zs = sorted(layers)
    mids = [(a + b) / 2 for a, b in zip([0, *zs], zs)]
    org, below = mesh.bounds[0, :2], None
    loops, bridge, loose, lost, holes, gone = [], 0.0, [], 0.0, {}, Polygon()
    for z, section in zip(zs, mesh.section_multiplane([0, 0, 0], [0, 0, 1], mids)):
        lines = [(LineString(c), w, k) for c, w, k in layers[z]]
        drawn = unary_union([ln.buffer(w / 2, quad_segs=3) for ln, w, _ in lines])
        if below is not None:
            shapely.prepare(below)
            for ln, w, k in lines:
                if below.covers(ln):
                    continue
                air = ln.difference(below)
                air = linemerge(air) if air.geom_type == "MultiLineString" else air
                closed = Point(ln.coords[0]).distance(Point(ln.coords[-1])) < 0.5
                if closed and ln.length > 2 and air.length > 0.97 * ln.length and "wall" in k.lower():
                    loops.append([z, round(ln.length, 1), *np.subtract(ln.centroid.coords[0], org).round(1).tolist()])
                if k in ("Bridge", "Overhang wall"):
                    bridge = max([bridge, *(float(np.hypot(*np.subtract(r.bounds[2:], r.bounds[:2]))) for r in geoms(air))])
        below = drawn.buffer(0.12)
        if section is None:
            continue
        model = unary_union([p.buffer(0) for p in section.polygons_full])
        if len(geoms(drawn.buffer(0.02))) > len(geoms(model)):
            loose.append(z)
        rim = model.difference(model.buffer(-0.5)).difference(drawn.buffer(0.05)).buffer(-0.04)
        lost += sum(g.area for g in geoms(rim.intersection(gone)) if g.area > 0.12) * cs.LAYER  # missing on two layers running
        gone = rim
        for p in geoms(model):
            for ring in map(Polygon, p.interiors):
                size = shapely.maximum_inscribed_circle(ring, 0.02).length * 2
                if ring.area < 60 and size > 0.8:
                    free = ring.difference(drawn)
                    key = (*np.subtract(ring.centroid.coords[0], org).round().astype(int).tolist(), round(size, 1))
                    holes.setdefault(key, []).append(size - (0 if free.is_empty else shapely.maximum_inscribed_circle(free, 0.02).length * 2))
    tight = max((float(np.median(v)) for v in holes.values()), default=0.0)
    return {"loops_in_air_z_len_x_y": loops, "longest_bridge_mm": round(bridge, 1), "layers_with_loose_pieces": loose,
            "wall_left_out_mm3": round(lost, 2), "round_holes_checked": len(holes), "tightest_hole_smaller_by_mm": round(tight, 2)}


def report_plate(name, parts, txt, project, again, found):
    style, copies, _ = PLATES[name]
    length, support, xy, objects = cs.read_gcode(txt)
    used = {k: cs.value(txt, k) for k in STYLE[style]}
    outlines = list(objects.values())
    gap = min((a.distance(b) for i, a in enumerate(outlines) for b in outlines[:i]), default=None)
    grams, again_g = (float(cs.value(t, "filament used [g]")) for t in (txt, again))
    checks = {
        "every_part_sliced_once": sorted(re.match(r"(.+?)\.stl", o)[1] for o in objects) == sorted(f.stem for _, f, _ in parts),
        "kobra_x_petg": cs.value(txt, "printer_settings_id") == cs.MACHINE.stem and cs.value(txt, "filament_type") == "PETG"
                        and not re.search(r"^T[1-9]", txt, re.M),
        "settings_applied": used == STYLE[style],
        "settings_kept_in_project": {k: cs.value(again, k) for k in STYLE[style]} == STYLE[style] and abs(again_g - grams) < 0.02 * grams,
        "no_supports": not support,
        "on_bed": bool(xy.min() >= 0 and xy.max() <= cs.BED),
        "brim_as_planned": (length.get("Brim", 0) > 0) == (style == "brim"),
        "brims_apart": gap is None or gap > 6.2,
        "project_has_no_gcode_or_personal_text": not (project["gcode_inside"] or project["personal_text_hits"] or project["printer_connection_fields_set"]),
        "no_loop_starts_in_air": not any(f["loops_in_air_z_len_x_y"] for f in found.values()),
        "no_loose_pieces": not any(f["layers_with_loose_pieces"] for f in found.values()),
        "no_wall_left_out": not any(f["wall_left_out_mm3"] for s, f in found.items() if s not in CLOSED_WALL_OK),
        "holes_open": all(f["tightest_hole_smaller_by_mm"] <= 0.1 for f in found.values()),
    }
    return {"style": style, "times_to_print": copies, "parts": dict(Counter(s for s, _, _ in parts)),
            "time_each": cs.value(txt, "estimated printing time (normal mode)"), "grams_each": grams,
            "size_mm": (xy.max(0) - xy.min(0)).round(0).tolist(), "smallest_gap_mm": gap and round(gap, 1), "checks": checks, "part_checks": found}


def total(rows, key):
    t = sum(cs.seconds(r["time_each"]) * r[key] for r in rows)
    return {"time": f"{t // 3600} h {t % 3600 // 60} min", "grams": round(sum(r["grams_each"] * r[key] for r in rows), 1)}


def picture(placed):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(2, 5, figsize=(20, 8.6))
    for ax, (name, parts) in zip(axes.flat, placed.items()):
        for stem, _, m in parts:
            hull = trimesh.path.polygons.projected(m, [0, 0, 1])
            for g in geoms(hull):
                ax.fill(*g.exterior.xy, fc="#5b8dc9", ec="#1f3f66", lw=0.6)
        ax.set(xlim=(0, cs.BED), ylim=(0, cs.BED), aspect="equal", xticks=[], yticks=[])
        ax.set_title(f"{name}  x{PLATES[name][1]}", fontsize=13)
    fig.tight_layout()
    fig.savefig(HERE / "plates.png", dpi=60)


def main():
    names = [n for n in PLATES if not sys.argv[1:] or n[:2] in sys.argv[1:]]
    (HERE / "plates").mkdir(exist_ok=True)
    rows, placed = {}, {}
    with tempfile.TemporaryDirectory(prefix="rack_print_") as tmp, ProcessPoolExecutor(6) as pool:
        work = {}
        for name in names:  # one slicer at a time. The comparison runs beside it and starts no slicer
            parts, *rest = slice_plate(name, Path(tmp))
            work[name] = rest, {s: pool.submit(compare, f, Path(tmp) / name / "plate_1.gcode")
                                for s, f in {s: f for s, f, _ in reversed(parts)}.items()}
            placed[name] = parts
        for name, (rest, jobs) in work.items():
            rows[name] = report_plate(name, placed[name], *rest, {s: j.result() for s, j in jobs.items()})
            if all(rows[name]["checks"].values()):
                (HERE / f"plates/{name}.3mf").write_bytes((Path(tmp) / name / "clean.3mf").read_bytes())
    for n, r in rows.items():
        print(n, f"x{r['times_to_print']}", r["time_each"], r["grams_each"], "g", r["size_mm"],
              [k for k, v in r["checks"].items() if not v] or "ok")
        for s, f in r["part_checks"].items():
            if len(names) < len(PLATES) or not all(r["checks"].values()):
                print("    ", s, f)
    good = all(all(r["checks"].values()) for r in rows.values())
    if len(names) == len(PLATES):
        want = {n: p["quantity"] for n, p in json.loads((RACK / "rack.json").read_text())["parts"].items()}
        made = Counter()
        for r in rows.values():
            made.update({s: k * r["times_to_print"] for s, k in r["parts"].items()})
        counts = {"plates_make_exactly_the_quantities_in_rack_json": dict(made) == want}
        good = good and all(counts.values())
        files = sorted((RACK / "stl").glob("*.stl"))
        version = re.search(r"<key>CFBundleShortVersionString</key>\s*<string>([^<]+)", (cs.APP / "Info.plist").read_text())
        out = {"status": "sliced only, nothing printed", "all_checks_pass": good, "slicer": f"AnycubicSlicerNext {version and version[1]}",
               "presets": [p.stem for p in (cs.MACHINE, cs.PROCESS, cs.FILAMENT)], "styles": STYLE, "counts": counts,
               "everything": total(rows.values(), "times_to_print"),
               "stl_sha256_16": {f.stem: hashlib.sha256(f.read_bytes()).hexdigest()[:16] for f in files}, "plates": rows}
        (HERE / "report.json").write_text(json.dumps(out, indent=1) + "\n")
        picture(placed)
        print(out["everything"], counts, "ALL CHECKS PASS" if good else "CHECKS FAILED")
    return not good


if __name__ == "__main__":
    sys.exit(main())
