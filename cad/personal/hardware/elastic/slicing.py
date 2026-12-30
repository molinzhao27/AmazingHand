"""Slice TPU strands with the real Anycubic Slicer Next and measure the section it lays down, from the G-code.

    python slicing.py sweep      # constant widths 0.5 to 1.4 mm, both wall generators -> slicing.json
    python slicing.py plates     # coupon and strand plates -> plates/*.3mf (no G-code inside) and slicing.json

Reuses ../../printing/check_slicing.py for the sandboxed call (no network, no printer). The measured section is the
filament the G-code asks for, not what a printer delivers.
"""

import json
import math
import re
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
from printing import check_slicing as kobra  # noqa: E402

PROCESS = kobra.PROF / f"process/0.20mm Standard {kobra.TAIL}.json"
FILAMENT = kobra.PROF / f"filament/Anycubic TPU 95A {kobra.TAIL}.json"  # the external-spool preset, not "TPU for ACE"
SETTINGS = {
    "layer_height": "0.2", "initial_layer_print_height": "0.2", "wall_loops": "2", "wall_generator": "arachne",
    "sparse_infill_density": "100%", "enable_support": "0", "enable_prime_tower": "0", "brim_type": "outer_only",
    "brim_width": "3", "brim_object_gap": "0.1", "elefant_foot_compensation": "0", "seam_position": "back",
    # slow and equal, so bead width does not change with speed
    "initial_layer_speed": "15", "outer_wall_speed": "20", "inner_wall_speed": "20", "gap_infill_speed": "20",
    "small_perimeter_speed": "20", "internal_solid_infill_speed": "20", "top_surface_speed": "20", "sparse_infill_speed": "20",
}
AREA = math.pi * 1.75**2 / 4  # filament


def beads(txt):
    """Every extruded straight move of the parts: x0 y0 x1 y1 z, mm3, feature."""
    out, kind, x, y, z = [], "Custom", 0.0, 0.0, 0.0
    for line in txt.splitlines():
        if line.startswith(";TYPE:"):
            kind = line[6:]
        elif re.match(r"G[0123] ", line):
            w = {k: float(v) for k, v in re.findall(r"([XYZEIJ])(-?\d*\.?\d+)", line.split(";")[0])}
            a, x, y, z = (x, y), w.get("X", x), w.get("Y", y), w.get("Z", z)
            if w.get("E", 0) > 0 and ("X" in w or "Y" in w) and kind not in ("Custom", "Brim", "Skirt"):
                out.append((*a, x, y, z, w["E"] * AREA, kind))
    return out


def section(moves, box, step=0.5):
    """Extruded mm2 at stations along Y inside box (x0, x1, y0, y1), and beads per layer."""
    x0, x1, y0, y1 = box
    edges = np.arange(y0, y1 + 1e-9, step)
    vol, n = np.zeros(len(edges) - 1), np.zeros(len(edges) - 1)
    layers = {round(m[4], 2) for m in moves}
    for ax, ay, bx, by, _, v, _ in moves:
        if not (x0 <= (ax + bx) / 2 <= x1) or abs(by - ay) < 1e-6:
            continue
        lo, hi = sorted((ay, by))
        part = np.clip(np.minimum(edges[1:], hi) - np.maximum(edges[:-1], lo), 0, None) / (hi - lo)
        vol += v * part
        n += part * (hi - lo) / step
    return (edges[:-1] + edges[1:]) / 2, vol / step, n / len(layers)


def slice_files(files, folder, settings=None, project=None):
    """Lay out, slice, return G-code text and the placed meshes."""
    (folder / "in").mkdir(parents=True)
    meshes = kobra.layout(files, folder / "in")
    proc = json.loads(PROCESS.read_text()) | SETTINGS | (settings or {})
    (folder / "process.json").write_text(json.dumps(proc))
    extra = ["--export-3mf", project] if project else []
    txt = kobra.run_slicer(folder, ["--load-settings", f"{kobra.MACHINE};{folder / 'process.json'}", "--load-filaments", str(FILAMENT),
                                    "--load-filament-ids", ",".join("1" * len(files)), "--arrange", "0", *extra,
                                    *(str(folder / "in" / f"{n}.stl") for n in meshes)])
    return txt, meshes


def sweep():
    widths = np.round(np.arange(0.5, 1.41, 0.05), 2)
    out = {}
    with tempfile.TemporaryDirectory(prefix="strand_") as tmp:
        tmp = Path(tmp)
        files = []
        for w in widths:
            m = trimesh.creation.box([w, 60, 0.8])
            f = tmp / f"w{round(w * 100):03d}.stl"
            m.export(f)
            files.append(f)
        for gen in ("arachne", "classic"):
            rows = []
            for i, (w, f) in enumerate(zip(widths, files)):
                row = dict(width=float(w), cad_mm2=round(float(w) * 0.8, 3), laid_mm2=None, beads=None)
                rows.append(row)
                try:
                    txt, meshes = slice_files([f], tmp / f"{gen}{i}", {"wall_generator": gen})
                except RuntimeError:  # too thin for this wall generator: the slicer gives up on the plate
                    continue
                b = meshes[f.stem].bounds
                _, a, n = section(beads(txt), (b[0, 0] - 1, b[1, 0] + 1, b[0, 1] + 10, b[1, 1] - 10))
                row.update(laid_mm2=round(float(a.mean()), 3), beads=round(float(n.mean()), 2))
            out[gen] = rows
            used = {k: kobra.value(txt, k) for k in SETTINGS if re.search(rf"^; {k} = ", txt, re.M)}
            out[gen + "_settings_not_taken"] = {k: (v, used.get(k)) for k, v in SETTINGS.items() if used.get(k) != v and k != "wall_generator"}
    return out


COUPONS = [(3, 0.70), (3, 1.10), (4, 0.70), (4, 0.90), (4, 0.90), (4, 1.10), (5, 0.90), (5, 1.10)]  # layers, width
GAUGE = 110.0  # head to head; draw two marks 100 mm apart


def coupon_files(folder, sections=COUPONS):
    import cadquery as cq
    import strand as S

    files = {}
    for i, (n, w) in enumerate(sections):
        f = folder / f"coupon{i + 1}_{n}layers_{round(w * 100)}.stl"
        cq.exporters.export(cq.Workplane(obj=S.solid([(0.0, w, n), (GAUGE, w, n)], second_head=True)), str(f), tolerance=0.01)
        files[f] = [(0.0, w, n), (GAUGE, w, n)]
    return files


def hook():
    """PETG grip for a strand head: slot for the strand, pocket for the head, hole for an S hook. Two per test."""
    import cadquery as cq

    b = cq.Workplane("XY").box(16, 24, 6, centered=(True, False, False)).edges("|Z").chamfer(2)
    b = b.cut(cq.Workplane("XY").box(1.7, 12, 6, centered=(True, False, False)).translate((0, -1, 2)))
    b = b.cut(cq.Workplane("XY").box(3.6, 3.2, 6, centered=(True, False, False)).translate((0, 6, 1.6)))
    return b.cut(cq.Workplane("XY").center(0, 17).circle(2.5).extrude(6))


def plate(name, files, folder):
    """Slice a plate, compare the laid section with the plan along every strand, keep the project without its G-code."""
    import strand as S

    txt, meshes = slice_files(list(files), folder / name, project=f"{name}.3mf")
    moves, rows = beads(txt), {}
    for f, prof in files.items():
        b = meshes[f.stem].bounds
        y0 = b[0, 1] + S.HEAD[1]
        y, a, n = section(moves, (b[0, 0] - 0.5, b[1, 0] + 0.5, y0, y0 + prof[-1][0]))
        y -= y0
        ys, plan = np.array([p[0] for p in prof]), np.array([S.area(p[1], p[2]) for p in prof])
        want = np.interp(y, ys, plan)
        flat = np.array([all(abs(plan[i] - plan[i + 1]) < 1e-9 for i in range(len(ys) - 1) if ys[i] < v + 2 and ys[i + 1] > v - 2) for v in y])
        flat &= (y > 2) & (y < ys[-1] - 2)
        rows[f.stem] = dict(length_mm=round(float(ys[-1]), 1), constant_sections=dict(
            stations=int(flat.sum()), worst_error_pct=round(100 * float(abs(a / want - 1)[flat].max()), 1)),
            transitions_worst_mm2=round(float(abs(a - want)[~flat & (y > 2) & (y < ys[-1] - 2)].max(initial=0)), 3),
            weakest_vs_thinner_side=round(float(min(v / min(plan[i] for i in range(len(ys)) if abs(ys[i] - u) < 4.5) for u, v in
                                                    zip(y[~flat], a[~flat]) if 2 < u < ys[-1] - 2 and any(abs(ys - u) < 4.5))), 2) if (~flat & (y > 2) & (y < ys[-1] - 2)).any() else None,
            thinnest_laid_mm2=round(float(a[(y > 1) & (y < ys[-1] - 1)].min()), 3))
    clean = folder / f"{name}_clean.3mf"
    info = kobra.clean_3mf(folder / name / f"{name}.3mf", clean)
    ok = not (info["gcode_inside"] or info["personal_text_hits"] or info["printer_connection_fields_set"])
    not_taken = {k: v for k, v in SETTINGS.items() if re.search(rf"^; {k} = ", txt, re.M) and kobra.value(txt, k) != v}
    if ok:
        (HERE / "plates").mkdir(exist_ok=True)
        (HERE / "plates" / f"{name}.3mf").write_bytes(clean.read_bytes())
    return dict(time=kobra.value(txt, "estimated printing time (normal mode)"), grams=float(kobra.value(txt, "filament used [g]")),
                filament=kobra.value(txt, "filament_settings_id"), nozzle_c=kobra.value(txt, "nozzle_temperature"),
                max_flow_mm3_s=kobra.value(txt, "filament_max_volumetric_speed"), settings_not_taken=not_taken, project_clean=ok, strands=rows)


def plates():
    """The coupon plate, and every strand found in out/."""
    import strand as S

    with tempfile.TemporaryDirectory(prefix="strand_") as tmp:
        tmp = Path(tmp)
        jobs = {"coupons": coupon_files(tmp)}
        for j in sorted((HERE / "out").glob("*.json")):
            r = json.loads(j.read_text())["spans"]
            if r[0]["width_mm"]:
                jobs[j.stem] = {j.with_suffix(".stl"): S.profile([q["mark_gap_mm"] for q in r], [(q["layers"], q["width_mm"]) for q in r])[0]}
        pair = [tmp / "hook_a.stl", tmp / "hook_b.stl"]
        for f in pair:
            f.write_bytes((HERE / "hook.stl").read_bytes())
        with ThreadPoolExecutor(3) as pool:
            petg = pool.submit(kobra.job, "hooks_petg", pair, False, tmp, False)
            runs = {n: pool.submit(plate, n, f, tmp) for n, f in jobs.items()}
            out, p = {n: r.result() for n, r in runs.items()}, petg.result()
        if p["checks"]["project_3mf_clean"]:
            (HERE / "plates/hooks_petg.3mf").write_bytes((tmp / "hooks_petg/clean.3mf").read_bytes())
        out["hooks_petg"] = dict(time=p["time"], grams=p["grams_total"], settings_not_taken={}, project_clean=p["checks"]["project_3mf_clean"],
                                 failed_checks=[k for k, v in p["checks"].items() if not v], strands={})
        return out


def main(what):
    path = HERE / "slicing.json"
    rep = json.loads(path.read_text()) if path.exists() else {"status": "sliced only, nothing printed"}
    if what == "sweep":
        rep["sweep"] = sweep()
        for g in ("arachne", "classic"):
            print(g, "mm wide -> laid mm2:", {r["width"]: r["laid_mm2"] for r in rep["sweep"][g]})
    else:
        import cadquery as cq

        cq.exporters.export(hook(), str(HERE / "hook.stl"))
        rep["plates"] = plates()
        for n, r in rep["plates"].items():
            print(n, r["time"], r["grams"], "g", "settings not taken:", r["settings_not_taken"], "clean:", r["project_clean"])
            for s, q in r["strands"].items():
                print("   ", s, q)
    path.write_text(json.dumps(rep, indent=1) + "\n")


if __name__ == "__main__":
    if sys.argv[1:] not in (["sweep"], ["plates"]):
        raise SystemExit(__doc__)
    main(sys.argv[1])
