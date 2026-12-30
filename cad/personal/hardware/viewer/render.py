"""Studio photographs of the generated CAD, rendered by Blender Cycles on CPU.

blender -b -t 6 --python-exit-code 1 -P hardware/viewer/render.py -- pair
"""

import argparse
import json
import math
import sys
from pathlib import Path

import bpy as b
import numpy as np
from mathutils import Matrix, Vector

ROOT = Path(__file__).resolve().parents[2]
BUILD = ROOT / "out/hardware"
PACK = BUILD / "viewer"
sys.path.insert(0, str(ROOT / "textile"))
import render as textile

spec = json.loads((PACK / "hardware.json").read_text())


def mesh(name, vertices, faces, material, sharp=True):
    v = textile.world(vertices).astype("f4")
    f = faces.astype("i4")
    obj = b.data.meshes.new(name)
    obj.vertices.add(len(v))
    obj.vertices.foreach_set("co", v.ravel())
    obj.loops.add(f.size)
    obj.loops.foreach_set("vertex_index", f.ravel())
    obj.polygons.add(len(f))
    obj.polygons.foreach_set("loop_start", np.arange(0, f.size, 3, dtype="i4"))
    obj.update(calc_edges=True)
    obj.polygons.foreach_set("use_smooth", np.ones(len(f), bool))
    if sharp:
        obj.set_sharp_from_angle(angle=0.6)
    obj.materials.append(material)
    ob = b.data.objects.new(name, obj)
    b.context.collection.objects.link(ob)
    return ob


def cable(name, points, radius, material):
    curve = b.data.curves.new(name, "CURVE")
    curve.dimensions = "3D"
    curve.bevel_depth = radius
    curve.bevel_resolution = 3
    curve.use_fill_caps = True
    spline = curve.splines.new("POLY")
    spline.points.add(len(points) - 1)
    for p, q in zip(spline.points, textile.world(points)):
        p.co = (*q, 1)
    curve.materials.append(material)
    b.context.collection.objects.link(b.data.objects.new(name, curve))


def model(pose, angle, position, finish, materials):
    old = set(b.context.scene.objects)
    mats = np.array(spec["frames"][pose])
    for item in spec["parts"]:
        k, n, bone = item["kind"], item["name"], item["bone"]
        if k in ("stand", "liner") or (finish and k not in ("wrist", "head")):
            continue
        data = np.load(BUILD / "meshes" / f"{n}.npz")
        T = mats[bone]
        v = data["v"] @ T[:3, :3].T + T[:3, 3]
        ob = mesh(n, v, data["f"], materials[k])
        if k not in ("head", "pin", "steel"):
            bevel = ob.modifiers.new("Print edge", "BEVEL")
            bevel.width = 0.095
            bevel.segments = 2
            bevel.angle_limit = math.radians(32)
            bevel.harden_normals = True
    if not finish:
        for key, trace in spec["cables"][pose].items():
            cable(key, trace, 0.25, materials[key.split("_")[-1]])
    else:
        skin = np.load(BUILD / f"skin_{pose}.npz")
        values = np.load(PACK / "knit.npz")

        class Garment(dict):
            @property
            def files(self):
                return list(self)

        data = Garment(
            values,
            vertices=skin["v"].astype("f4"),
            film=skin["v"].astype("f4"),
            faces=skin["f"].astype("i4"),
        )
        textile.glove(data, PACK, 0, "knit")
        ob = b.data.objects["Glove"]
        sub = ob.modifiers.new("Fabric", "SUBSURF")
        sub.levels = sub.render_levels = 1
    objs = set(b.context.scene.objects) - old
    # Offset each station by its projected centre, keeping the same scale.
    R = Matrix.Rotation(-math.radians(angle), 4, "Z")
    vertices = np.load(BUILD / f"skin_{pose}.npz")["v"]
    x = (textile.world(vertices) @ np.array(R)[:3, :3].T)[:, 0]
    T = Matrix.Translation((position - 0.5 * (x.min() + x.max()), 0, 20)) @ R
    for ob in objs:
        ob.matrix_world = T
    return objs


def shot(args):
    b.ops.wm.read_factory_settings(use_empty=True)
    sc = b.context.scene
    sc.unit_settings.system, sc.unit_settings.scale_length = "METRIC", 0.001
    sc.render.engine = "CYCLES"
    sc.cycles.device = "CPU"
    sc.cycles.samples = args.samples
    sc.cycles.seed = 17
    sc.cycles.use_adaptive_sampling = True
    sc.cycles.use_denoising = True
    sc.cycles.denoiser = "OPENIMAGEDENOISE"
    sc.cycles.max_bounces = 5
    sc.render.threads_mode = "FIXED"
    sc.render.threads = 6
    sc.render.image_settings.file_format = "PNG"
    sc.view_settings.view_transform = "AgX"
    sc.view_settings.look = "AgX - Medium High Contrast"
    sc.view_settings.exposure = -0.45
    sc.world = b.data.worlds.new("Sky")
    sc.world.use_nodes = True
    bg = sc.world.node_tree.nodes["Background"]
    bg.inputs[0].default_value = (0.79, 0.88, 1, 1)
    bg.inputs[1].default_value = 0.34
    plain = textile.plain
    metal = plain("Stainless steel", (0.6, 0.64, 0.65), 0.26, Metallic=0.93)
    materials = dict(
        steel=metal,
        head=metal,
        pin=metal,
        link=plain("Warm white PETG", (0.81, 0.82, 0.785), 0.45),
        wrist=plain("Charcoal PETG", (0.045, 0.064, 0.071), 0.4),
        carrier=plain("Mineral green PETG", (0.15, 0.32, 0.305), 0.42),
        frame=plain("Dusk PETG", (0.068, 0.155, 0.156), 0.42),
        flex=plain("Flexor", (0.94, 0.32, 0.044), 0.42),
        side=plain("Splay", (0.045, 0.69, 0.68), 0.36),
    )
    layouts = {
        "pair": (
            1650,
            1260,
            310,
            100,
            4,
            [("rest", -164, -70, False), ("rest", -49, 70, True)],
        ),
        "open": (1400, 1600, 246, 107, 5, [("spread", -165, 0, False)]),
        "fist": (
            1800,
            970,
            335,
            78,
            6,
            [("fist", -121, -78, False), ("fist", -130, 78, True)],
        ),
        "study": (
            2320,
            1020,
            560,
            97,
            5,
            [
                ("rest", -139, -206, False),
                ("clear", -127, -69, False),
                ("folded", -127, 69, False),
                ("fist", -137, 206, False),
            ],
        ),
        "profile": (
            2100,
            1030,
            536,
            110,
            6,
            [
                ("spread", -168, -164, True),
                ("rest", -86, 0, True),
                ("fist", -132, 164, True),
            ],
        ),
        "guides": (1800, 1220, 132, 72, 4, [("spread", -162, 0, False)]),
    }
    w, h, scale, mid, elev, stations = layouts[args.shot]
    subjects = b.data.collections.new("Subjects")
    for params in stations:
        for ob in model(*params, materials):
            subjects.objects.link(ob)
    textile.sweep()
    b.data.objects["Sweep"].data.materials[0] = plain(
        "Backdrop", (0.106, 0.126, 0.135), 0.92, Specular_IOR_Level=0.1
    )
    aim = (0, 0, mid)
    textile.softbox("Key", aim, -47, 48, 450, (280, 400), 5050, (1, 0.957, 0.896))
    textile.softbox(
        "Left edge", aim, -142, 10, 410, (135, 350), 2450, (0.86, 0.94, 1), subjects
    )
    textile.softbox(
        "Right edge", aim, 111, 34, 485, (170, 460), 4300, (0.90, 0.968, 1), subjects
    )
    textile.softbox("Front fill", aim, 20, 25, 620, (440, 480), 1510)
    cam = b.data.objects.new("Camera", b.data.cameras.new("Camera"))
    sc.collection.objects.link(cam)
    sc.camera = cam
    cam.data.type = "ORTHO"
    cam.data.ortho_scale = scale
    cam.data.clip_end = 5000
    cam.location = textile.orbit(aim, 0, elev, 730)
    textile.aim(cam, aim)
    sc.render.resolution_x = w
    sc.render.resolution_y = h
    sc.render.resolution_percentage = args.percent
    args.out.mkdir(exist_ok=True, parents=True)
    sc.render.filepath = str(args.out / f"{args.shot}.png")
    b.ops.render.render(write_still=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("shot", nargs="?", default="pair")
    parser.add_argument("--out", type=Path, default=ROOT / "hardware/renders")
    parser.add_argument("--samples", type=int, default=42)
    parser.add_argument("--percent", type=int, default=100)
    shot(parser.parse_args(sys.argv[sys.argv.index("--") + 1 :]))
