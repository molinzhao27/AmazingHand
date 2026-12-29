# /// script
# requires-python = ">=3.12,<3.13"
# dependencies = ["cadquery==2.5.2", "trimesh==4.6.8", "numpy", "scipy", "networkx"]
# ///
"""Export the index bench prototype to bench/. Run: uv run --script build_bench.py [--slice]

STLs lie palmar side down on z = 0, ready to print. --slice also slices the plate without supports
in Anycubic Slicer Next (temp folder, nothing kept) as a printability check.
"""

import json
import re
import subprocess
import sys
import tempfile
from math import atan2, cos, degrees, radians
from pathlib import Path

import cadquery as cq
import trimesh
from cadquery import Vector

from digit import Dims, _box, _cyl_x, base_interface, build_digit, names, pose_digit, tendon_report
from render import render

OUT = Path(__file__).resolve().parent / "bench"
L, W, REST = [44, 25, 22], [18, 16, 15], [14, 27, 9]
COUPON = (1.9, 2.0, 2.1, 2.2, 2.3)


def on_bed(d, name, s):
    """Tilt out the palmar taper so the palmar face is flat on z = 0."""
    if name != "base":
        j = names(d.n).index(name)
        lo = s.intersect(_box(-1.2 * d.W[j], 1.2 * d.W[j], -30, 200, -30, 30)).Faces()
        flat = max((f for f in lo if f.normalAt().z < -0.99), key=lambda f: f.Area())
        n = flat.normalAt()
        s = s.rotate(Vector(), Vector(1, 0, 0), -degrees(atan2(n.y, -n.z)))
    b = s.BoundingBox()
    return s.translate(Vector(-(b.xmin + b.xmax) / 2, -(b.ymin + b.ymax) / 2, -b.zmin))


def coupon():
    """Same pin direction and wall as the ears; notches count the holes from the 1.9 mm end."""
    n = len(COUPON)
    s = _box(-2.5, 2.5, 0, 7 * n, 0, 10)
    for i, dia in enumerate(COUPON):
        y = 7 * i + 3.5
        s = s.cut(_cyl_x(y, dia / 2, -5, 5, z=5))
        s = s.cut(*[_box(-2.5 + k, -2 + k, y - 1.5, y + 1.5, 9.5, 11) for k in range(i + 1)])
    return s


def write_stl(s, path):
    """Binary STL with the kernel's zero-area triangles dropped; must be watertight."""
    cq.exporters.export(cq.Workplane(obj=s), str(path), tolerance=0.02, angularTolerance=0.1)
    m = trimesh.load(path)
    m.merge_vertices(digits_vertex=4)
    m.update_faces(m.nondegenerate_faces())
    m.export(path)
    m = trimesh.load(path)
    if not m.is_watertight:
        raise RuntimeError(f"{path.name} is not watertight")
    return m


def stats(m):
    nz, z = m.face_normals[:, 2], m.triangles_center[:, 2]
    return {"watertight": bool(m.is_watertight), "volume_cm3": round(m.volume / 1000, 2),
            "bed_contact_mm2": round(float(m.area_faces[(nz < -0.999) & (z < 0.02)].sum()), 1),
            "overhang_past_50deg_mm2": round(float(m.area_faces[(nz < -cos(radians(40))) & (z > 0.02)].sum()), 1)}


def slice_check(stls):
    app = Path("/Applications/AnycubicSlicerNext.app/Contents")
    prof, tail = app / "Resources/profiles/Anycubic", "@Anycubic Kobra X 0.4 nozzle"
    proc = json.loads((prof / "process" / f"0.16mm Standard {tail}.json").read_text())
    proc.update(name="digit", wall_loops="4", sparse_infill_density="40%", enable_support="0",
                brim_type="outer_only", brim_width="3", enable_prime_tower="0", elefant_foot_compensation="0.15")
    with tempfile.TemporaryDirectory() as tmp:
        (Path(tmp) / "p.json").write_text(json.dumps(proc))
        r = subprocess.run([str(app / "MacOS/AnycubicSlicerNext"), "--debug", "1", "--slice", "0", "--load-settings",
                            f"{prof / 'machine' / 'Anycubic Kobra X 0.4 nozzle.json'};{tmp}/p.json",
                            "--load-filaments", str(prof / "filament" / f"Anycubic PLA {tail}.json"),
                            "--load-filament-ids", ",".join("1" * len(stls)), "--arrange", "1", "--outputdir", tmp,
                            *map(str, stls)], capture_output=True, text=True, timeout=180)
        code = sorted(Path(tmp).glob("plate_*.gcode"))
        if r.returncode or not code:
            return {"ok": False, "exit": r.returncode, "log": (r.stdout + r.stderr)[-600:]}
        txt = code[0].read_text(errors="ignore")
    grab = lambda p: (re.findall(p, txt) or ["?"])[-1].strip()
    return {"ok": True, "plates": len(code), "supports": "; support" in txt.lower().split("config_block_start")[0]
            and ";TYPE:Support" in txt, "time": grab(r"estimated printing time \(normal mode\) = ([^\n;=]+)"),
            "grams": grab(r"; filament used \[g\] = ([^\n]+)")}


def main():
    OUT.mkdir(exist_ok=True)
    d, parts = Dims(L, W), build_digit(L, W, REST)
    printed = {k: s for k, s in parts.items() if not k.startswith("pin")}
    report, stls = {"lengths": L, "widths": W, "rest": REST, "print": {}}, []
    for k, s in {**{k: on_bed(d, k, s) for k, s in printed.items()}, "pin_fit_coupon": coupon()}.items():
        f = OUT / f"index_{k}.stl" if k in printed else OUT / f"{k}.stl"
        report["print"][k] = stats(write_stl(s, f))
        stls.append(f)
    for label, ang in (("straight", [0, 0, 0]), ("rest", REST)):
        asm = cq.Assembly(name=f"index_{label}")
        for k, s in pose_digit(parts, L, ang).items():
            asm.add(s, name=k)
        asm.export(str(OUT / f"index_{label}.step"))
    back = cq.importers.importStep(str(OUT / "index_straight.step"))
    report["step_solids"] = back.solids().size()
    report["base_interface"] = base_interface(L, W)
    report["lines_at_2N_flexor"] = tendon_report(L, W, REST)
    if "--slice" in sys.argv:
        report["slice_no_supports"] = slice_check(stls)
    (OUT / "report.json").write_text(json.dumps(report, indent=1) + "\n")
    print(json.dumps(report, indent=1))

    half = {k: s if k.startswith("pin") else s.intersect(_box(-30, 0, -40, 200, -30, 30)) for k, s in parts.items()}
    bed, y = {}, 0
    for k, s in printed.items():
        s = on_bed(d, k, s)
        bed[k] = s.translate(Vector(y, 0, 0))
        y += 24
    mid = (0, 36, 0)
    render([((0, .5, .5, 1), pose_digit(parts, L, REST), (.75, -.45, .5), (0, 0, 1), (0, 32, -12), 36),
            ((.5, .5, 1, 1), half, (1, 0, 0), (0, 0, 1), mid, 27),
            ((0, 0, .5, .5), bed, (.35, -.75, .6), (0, 0, 1), (36, 0, 5), 32),
            ((.5, 0, 1, .5), pose_digit(half, L, d.flex_max), (1, 0, 0), (0, 0, 1), (0, 0, -22), 34)],
           OUT / "preview.png")


if __name__ == "__main__":
    main()
