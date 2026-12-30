"""Write the assist-line parts, their merge list and the machine-readable paths.

From cad/personal:  python -m hardware.assist.build [--cache FOLDER]

--cache is the out/hardware folder of a finished hand build. It is only read. Without it the
folder comes from HAND_CACHE, this checkout, or the main checkout of this worktree.
"""

import argparse
import json
import os
import subprocess
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh as tm

from check_assembly import solid
from digits import digit
from hardware.build import step_palm
from hardware.frames import ASM, BUILD, write
from hardware.parts import COLORS, Part
from hardware.poses import presets

from . import cad
from .geometry import HEEL, PORTS, STOP_Y, Assist

HERE = Path(__file__).resolve().parent
FORCE = 7.0  # N, requested per branch


def cache_folder(given=None):
    options = [given or os.environ.get("HAND_CACHE"), BUILD]
    git = subprocess.run(["git", "rev-parse", "--path-format=absolute", "--git-common-dir"],
                         cwd=HERE, capture_output=True, text=True)
    if git.returncode == 0:
        options.append(Path(git.stdout.strip()).parent / "cad/personal/out/hardware")
    for f in options:
        if f and (Path(f) / "parts/palm_10.brep").exists():
            return Path(f)
    raise SystemExit("No hand build found. Run python -m hardware.build, or give --cache.")


def hand_meshes(folder):
    """The unchanged hand, checked against the committed manifest."""
    info = json.loads((ASM / "hand_10.json").read_text())["parts"]
    for name, m in info.items():
        with np.load(folder / "meshes" / (name + ".npz")) as f:
            mesh = tm.Trimesh(f["v"], f["f"], process=False)
        if (abs(mesh.volume - m["volume_mm3"]) > max(0.5, 0.012 * m["volume_mm3"])
                or np.linalg.norm(mesh.center_mass - m["center_mm"]) > 0.05):
            raise ValueError(f"{name} in {folder} is not the committed part")
        yield name, m["group"], m["bone"], mesh


def merged(folder):
    """The hand with changes.json applied, using only the files a consumer would use."""
    changes = json.loads((HERE / "changes.json").read_text())
    parts = {n: [g, b, m] for n, g, b, m in hand_meshes(folder)}
    work = {}
    for op in ("replace", "add", "subtract", "union"):
        for name, c in changes.items():
            if c["op"] != op:
                continue
            m = tm.load_mesh(HERE / c["stl"])
            if op in ("replace", "add"):
                if (op == "replace") != (name in parts):
                    raise ValueError((name, op))
                parts[name] = [c["group"], c["bone"], m]
                continue
            t = c["target"]
            body = work.get(t) or solid(parts[t][2])
            work[t] = body - solid(m) if op == "subtract" else body + solid(m)
    for t, body in work.items():
        # Drop slivers from coincident faces; anything larger is a real loose piece.
        pieces = sorted(body.decompose(), key=lambda p: -p.volume())
        if any(p.volume() > 0.01 for p in pieces[1:]):
            raise ValueError((t, [p.volume() for p in pieces]))
        raw = pieces[0].to_mesh64()
        parts[t][2] = tm.Trimesh(np.asarray(raw.vert_properties)[:, :3], np.asarray(raw.tri_verts), process=False)
    return [(n, *v) for n, v in parts.items()]


def poses(a):
    target, _ = a.target()
    return {**presets(a.h), "grip_target": target}


def path_data(a):
    out = {}
    for label, pose in poses(a).items():
        state, pull = a.state(pose), a.pulls(pose)
        out[label] = {
            "angles_deg": pose,
            "lines": {k: {"points_mm": p.round(4), "pull_from_rest_mm": round(pull[k], 4),
                          **{i: round(v, 4) for i, v in state[k].items()}}
                      for k, p in a.routes(pose).items()},
        }
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--cache")
    folder = cache_folder(ap.parse_args().cache)
    for d in ("stl", "step"):
        (HERE / d).mkdir(exist_ok=True)
    a = Assist()
    made = cad.build(a)
    changes, assembly, volumes = {}, cq.Assembly(name="assist_lines"), []
    for name, (op, bone, target, group, shape) in made.items():
        m = Part(name, shape, group).mesh()
        if m.body_count != 1 or not m.is_volume:
            raise ValueError(name)
        path = HERE / "stl" / (name + ".stl")
        m.export(path)
        back = tm.load_mesh(path)
        if not back.is_volume or back.body_count != 1 or abs(back.volume - m.volume) > 0.02:
            raise ValueError(f"{name} changed in its STL")
        c = changes[name] = {"bone": bone, "op": op, "stl": f"stl/{name}.stl"}
        if target:
            c["target"] = target
        c["group"] = group
        c["volume_mm3"] = round(shape.Volume(1e-7), 3)
        if op != "subtract":
            s = digit.step_link(shape) if op == "replace" else shape
            assembly.add(s, name=name, color=cq.Color("#" + COLORS[group]))
            volumes.append(shape.Volume(1e-7))
        print(name, op, c["volume_mm3"], flush=True)
    palm = cq.Shape.importBrep(str(folder / "parts/palm_10.brep")).Solids()[0]
    palm = palm.cut(*[v[4] for v in made.values() if v[0] == "subtract"])
    palm = cad.one("palm", palm.fuse(*[v[4] for v in made.values() if v[0] == "union"]))
    step_palm(palm).exportStep(str(HERE / "step/palm_10_assist.step"))
    assembly.export(str(HERE / "step/assist_parts.step"))
    back = cq.importers.importStep(str(HERE / "step/assist_parts.step")).solids().vals()
    if len(back) != len(volumes) or any(abs(s.Volume(1e-7) - v) > 0.02 for s, v in zip(back, volumes)):
        raise ValueError("STEP parts differ from the design")
    again = cq.importers.importStep(str(HERE / "step/palm_10_assist.step")).solids().vals()
    print("palm STEP", len(again), again[0].Volume(1e-7), palm.Volume(1e-7))
    if len(again) != 1 or not again[0].isValid() or abs(again[0].Volume(1e-7) - palm.Volume(1e-7)) > 0.05:
        raise ValueError("Palm STEP differs from the design")
    write(HERE / "changes.json", changes)
    m = {n: v for n, *_, v in merged(folder)}["palm_10"]
    print("palm from meshes", round(m.volume, 1), "from CAD", round(palm.Volume(1e-7), 1), m.is_volume, m.body_count)
    if not m.is_volume or m.body_count != 1 or abs(m.volume - palm.Volume(1e-7)) > 60:
        raise ValueError("The merge list does not reproduce the CAD palm")
    m.export(HERE / "stl/palm_10_preview.stl")
    write(HERE / "paths.json", {
        "units": "mm, degrees, hand frame", "braid_mm": 0.5,
        "ports_xz": {f"{n}_assist": p for n, p in PORTS.items()},
        "sheath_stop_y": STOP_Y, "heel_exit_y": HEEL,
        "order": "sheath stop, heel, eyelet back, eyelet front, tongue and lip contact, knot",
        "pose_function": "hardware.assist.geometry.Assist().routes(pose)",
        "poses": path_data(a),
    })


if __name__ == "__main__":
    main()
