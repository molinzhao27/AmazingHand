"""Cycles product renders of the fitted glove. Run by Blender, see build.sh.

blender -b -t 8 -P render.py -- [--views hero closeup macro palm] [--samples N] [--scale PCT]
"""

import argparse
import math
import sys
from pathlib import Path

import bpy
import numpy as np
from mathutils import Matrix, Vector

HERE = Path(__file__).resolve().parent

# Linear-light colours.
WHITE = (0.80, 0.81, 0.78)
WALE = 0.78


# ------------------------------------------------------------- node shorthand
class Nodes:
    def __init__(self, material):
        material.use_nodes = True
        self.tree = material.node_tree
        self.tree.nodes.clear()

    def new(self, kind, _out=0, _set=None, **inputs):
        node = self.tree.nodes.new(kind)
        for k, v in (_set or {}).items():
            setattr(node, k, v)
        for k, v in inputs.items():
            self.put(node, k, v)
        return node.outputs[_out]

    def put(self, node, key, value):
        key = key.replace("_", " ")
        socket = (
            node.inputs[int(key[1:])]
            if key[0] == "i" and key[1:].isdigit()
            else node.inputs[key]
        )
        if isinstance(value, bpy.types.NodeSocket):
            self.tree.links.new(value, socket)
        elif isinstance(value, tuple) and len(value) == 3 and socket.type == "RGBA":
            socket.default_value = (*value, 1)
        else:
            socket.default_value = value

    def attr(self, name, vector=False):
        return self.new(
            "ShaderNodeAttribute", 1 if vector else 2, {"attribute_name": name}
        )

    def math(self, op, a, b=0.0, c=0.0, clamp=False):
        return self.new(
            "ShaderNodeMath", 0, {"operation": op, "use_clamp": clamp}, i0=a, i1=b, i2=c
        )

    def ramp(self, x, lo, hi, a=0.0, b=1.0):
        return self.new("ShaderNodeMapRange", 0, {"interpolation_type": "SMOOTHSTEP"},
                        i0=x, i1=lo, i2=hi, i3=a, i4=b)  # fmt: skip

    def mix(self, f, a, b, mode="MIX"):
        node = self.tree.nodes.new("ShaderNodeMix")
        node.data_type, node.blend_type = "RGBA", mode
        for i, v in ((0, f), (6, a), (7, b)):
            self.put(node, f"i{i}", v)
        return node.outputs[2]

    def pick(self, f, a, b):
        """Vector choice, b where f is one."""
        node = self.tree.nodes.new("ShaderNodeMix")
        node.data_type = "VECTOR"
        for i, v in ((0, f), (4, a), (5, b)):
            self.put(node, f"i{i}", v)
        return node.outputs[1]


def glove_material(maps, finish):
    mat = bpy.data.materials.new("Glove")
    n = Nodes(mat)
    above = lambda a: n.math("GREATER_THAN", a, 0.0)  # noqa: E731
    if finish == "film":
        position = n.attr("rest_position", True)
        grain = n.new("ShaderNodeTexNoise", 0, Vector=position, Scale=13.0, Detail=2.0)
        bump = n.new("ShaderNodeBump", 0, Strength=0.40, Distance=0.032, Height=grain)
        coat = n.new(
            "ShaderNodeBsdfPrincipled",
            0,
            Base_Color=WHITE,
            Roughness=0.45,
            Specular_IOR_Level=0.43,
            Normal=bump,
            Subsurface_Weight=0.15,
            Subsurface_Scale=0.35,
        )
        out = n.tree.nodes.new("ShaderNodeOutputMaterial")
        n.tree.links.new(coat, out.inputs["Surface"])
        return mat
    thumb = above(n.attr("thumb"))
    cuff_d = n.attr("cuff")
    cuff = above(cuff_d)
    back = n.mix(thumb, above(n.attr("hand_back")), above(n.attr("thumb_back")))
    front = n.mix(thumb, above(n.attr("hand_front")), above(n.attr("thumb_front")))
    back, front = (n.math("MULTIPLY", q, 1.0) for q in (back, front))

    # Every panel is cut from the same cloth with its own grain.
    def panel_uv(name):
        side = n.pick(
            front, n.attr(f"uv_{name}_side", True), n.attr(f"uv_{name}_front", True)
        )
        return n.pick(back, side, n.attr(f"uv_{name}_back", True))

    uv = n.pick(thumb, panel_uv("hand"), panel_uv("thumb"))
    position = n.attr("rest_position", True)
    drift = n.new("ShaderNodeTexNoise", 1, Vector=position, Scale=0.11, Detail=1.0)
    drift = n.new("ShaderNodeVectorMath", 0, {"operation": "MULTIPLY_ADD"},
                  i0=drift, i1=(1.6, 1.6, 0.0), i2=uv)  # fmt: skip
    knit_uv = n.new("ShaderNodeVectorMath", 0, {"operation": "MULTIPLY"},
                    i0=drift, i1=(1 / (8 * WALE), 1 / (8 * WALE), 0.0))  # fmt: skip

    def tile(name):
        image = bpy.data.images.load(str(maps / name))
        image.colorspace_settings.name = "Non-Color"
        return n.new(
            "ShaderNodeTexImage",
            0,
            {"image": image, "interpolation": "Cubic"},
            Vector=knit_uv,
        )

    loops, tone = tile("knit_height.png"), tile("knit_tone.png")

    # Ribbed band: the ribs are modelled, the loops along them are fine.
    sep = n.new("ShaderNodeCombineXYZ", 0, X=n.math("MULTIPLY", n.attr("rib"), 0.25),
                Y=n.math("MULTIPLY", n.attr("height_y"), 1 / (8 * 0.86)))  # fmt: skip
    rib_tex = n.new("ShaderNodeTexImage", 0, {"image": bpy.data.images["knit_height.png"],
                                             "interpolation": "Cubic"}, Vector=sep)  # fmt: skip
    loops = n.mix(cuff, loops, rib_tex)

    # A single white yarn. Variation is only the shadows in its weave.
    value = n.ramp(loops, 0.05, 0.8, 0.70, 1.04)
    value = n.math("MULTIPLY", value, n.ramp(tone, 0.18, 0.78, 0.87, 1.05))
    cloth = n.new(
        "ShaderNodeVectorMath", 0, {"operation": "SCALE"}, Vector=WHITE, Scale=value
    )
    fine = n.new("ShaderNodeTexNoise", 0, Vector=position, Scale=14, Detail=2.0)
    relief = n.math("MULTIPLY_ADD", loops, 0.26, n.math("MULTIPLY", fine, 0.025))
    bump = n.new("ShaderNodeBump", 0, Strength=0.92, Distance=0.93, Height=relief)
    shader = n.new(
        "ShaderNodeBsdfPrincipled",
        0,
        Base_Color=cloth,
        Roughness=0.83,
        Normal=bump,
        Specular_IOR_Level=0.23,
        Sheen_Weight=0.25,
        Sheen_Roughness=0.44,
    )
    out = n.tree.nodes.new("ShaderNodeOutputMaterial")
    n.tree.links.new(shader, out.inputs["Surface"])
    return mat


def plain(name, colour, rough, **kw):
    mat = bpy.data.materials.new(name)
    n = Nodes(mat)
    out = n.tree.nodes.new("ShaderNodeOutputMaterial")
    n.tree.links.new(
        n.new("ShaderNodeBsdfPrincipled", 0, Base_Color=colour, Roughness=rough, **kw),
        out.inputs[0],
    )
    return mat


# ---------------------------------------------------------------------- scene
def world(p):
    """Hand frame (+Y distal, +Z dorsal) to an upright scene facing the dorsum."""
    p = np.asarray(p, float)
    return np.stack([p[..., 0], -p[..., 2], p[..., 1]], -1)


def glove(data, maps, floor, finish):
    v, f = (
        world(data["film" if finish == "film" else "vertices"]) - [0, 0, floor],
        data["faces"],
    )
    mesh = bpy.data.meshes.new("Glove")
    mesh.vertices.add(len(v))
    mesh.vertices.foreach_set("co", v.astype("f4").ravel())
    mesh.loops.add(f.size)
    mesh.loops.foreach_set("vertex_index", f.ravel())
    mesh.polygons.add(len(f))
    mesh.polygons.foreach_set("loop_start", np.arange(0, f.size, 3, dtype="i4"))
    mesh.update(calc_edges=True)
    mesh.validate()
    mesh.polygons.foreach_set("use_smooth", np.ones(len(f), bool))
    for k in ("thumb", "hand_back", "hand_front", "thumb_back", "thumb_front",
              "cuff", "rib", "height_y"):  # fmt: skip
        mesh.attributes.new(k, "FLOAT", "POINT").data.foreach_set("value", data[k])
    for k in data.files:
        if k.startswith("uv_"):
            q = np.c_[data[k], np.zeros(len(v))].astype("f4")
            mesh.attributes.new(k, "FLOAT_VECTOR", "POINT").data.foreach_set(
                "vector", q.ravel()
            )
    mesh.attributes.new("rest_position", "FLOAT_VECTOR", "POINT").data.foreach_set(
        "vector", data["vertices"].ravel())  # fmt: skip
    mesh.materials.append(glove_material(maps, finish))
    ob = bpy.data.objects.new("Glove", mesh)
    bpy.context.collection.objects.link(ob)


def sweep():
    """Seamless studio paper."""
    r, front, back, half = 260, -1500, 420, 1600
    line = [(front, 0)]
    line += [
        (back + r * math.sin(a), r - r * math.cos(a))
        for a in np.linspace(0, math.pi / 2, 48)
    ]
    line += [(back + r, 1700)]
    verts = [(x, y, z) for y, z in line for x in (-half, half)]
    faces = [(2 * i, 2 * i + 1, 2 * i + 3, 2 * i + 2) for i in range(len(line) - 1)]
    mesh = bpy.data.meshes.new("Sweep")
    mesh.from_pydata(verts, [], faces)
    mesh.polygons.foreach_set("use_smooth", [True] * len(faces))
    mesh.materials.append(
        plain("Paper", (0.185, 0.207, 0.216), 0.9, Specular_IOR_Level=0.1)
    )
    bpy.context.collection.objects.link(bpy.data.objects.new("Sweep", mesh))


def aim(ob, at, up=(0, 0, 1)):
    z = (ob.location - Vector(at)).normalized()
    x = Vector(up).cross(z).normalized()
    ob.rotation_euler = Matrix((x, z.cross(x), z)).transposed().to_euler()


def orbit(at, azimuth, elevation, distance):
    """Azimuth 0 looks at the back of the hand, negative is the thumb side."""
    a, e = math.radians(azimuth), math.radians(elevation)
    return Vector(at) + distance * Vector(
        (math.sin(a) * math.cos(e), -math.cos(a) * math.cos(e), math.sin(e))
    )


def softbox(
    name, at, azimuth, elevation, distance, size, watts, colour=(1, 1, 1), only=None
):
    light = bpy.data.lights.new(name, "AREA")
    light.shape, light.size, light.size_y = "RECTANGLE", *size
    light.energy, light.color = watts * 1e3, colour
    ob = bpy.data.objects.new(name, light)
    ob.location = orbit(at, azimuth, elevation, distance)
    aim(ob, at)
    bpy.context.collection.objects.link(ob)
    if only:  # accent light that leaves the backdrop alone
        ob.light_linking.receiver_collection = only


def views(data, floor):
    marks = world(data["landmarks"]) - [0, 0, floor]
    v = world(data["vertices"]) - [0, 0, floor]
    centre = (v.min(0) + v.max(0)) / 2
    thumb, index = marks[4], marks[0]
    return {
        # azimuth, elevation, target, distance, lens, size, f-stop, lights turned by
        "side": (-89, 2, centre, 800, 145, (1480, 1780), 35.0, -48),
        "hero": (-37, 10, centre + [0, 0, 1], 760, 140, (1600, 2000), 24.0, 0),
        "closeup": (
            -98,
            9,
            thumb[3] * 0.33 + index[2] * 0.67,
            420,
            135,
            (2000, 1600),
            13.0,
            -40,
        ),
        "palm": (-140, 8, centre + [0, 0, 1], 760, 140, (1600, 2000), 24.0, -100),
        "macro": (
            -84,
            14,
            index[2] * 0.55 + index[3] * 0.45,
            420,
            300,
            (2000, 1600),
            16.0,
            -40,
        ),
    }


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--finish", choices=["knit", "film"], default="knit")
    p.add_argument("--views", nargs="+", default=["hero", "closeup", "macro", "palm"])
    p.add_argument("--samples", type=int, default=256)
    p.add_argument("--scale", type=int, default=100, help="resolution percent")
    p.add_argument("--data", type=Path, default=HERE / "out")
    p.add_argument("--out", type=Path, default=HERE / "out")
    p.add_argument("--threads", type=int, default=8)
    p.add_argument("--cpu", action="store_true")
    p.add_argument("--save-blend", action="store_true")
    args = p.parse_args(
        sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []
    )

    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.unit_settings.system, scene.unit_settings.scale_length = "METRIC", 0.001
    scene.render.engine = "CYCLES"
    scene.render.threads_mode, scene.render.threads = "FIXED", args.threads
    cycles = scene.cycles
    if not args.cpu:
        prefs = bpy.context.preferences.addons["cycles"].preferences
        prefs.compute_device_type = "METAL"
        prefs.get_devices()
        for device in prefs.devices:
            device.use = device.type == "METAL"
        cycles.device = "GPU"
    cycles.samples, cycles.seed = args.samples, 11
    cycles.use_adaptive_sampling, cycles.adaptive_threshold = True, 0.008
    cycles.use_denoising, cycles.denoiser = True, "OPENIMAGEDENOISE"
    cycles.max_bounces, cycles.diffuse_bounces = 8, 4
    scene.view_settings.view_transform = "AgX"
    scene.view_settings.look = "AgX - Medium High Contrast"
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_depth = "8"
    scene.render.resolution_percentage = args.scale

    data = np.load(args.data / "glove.npz")
    floor = float(data["vertices"][:, 1].min())
    glove(data, args.data, floor, args.finish)
    sweep()
    scene.world = bpy.data.worlds.new("Studio")
    scene.world.use_nodes = True
    fill = scene.world.node_tree.nodes["Background"]
    fill.inputs[0].default_value, fill.inputs[1].default_value = (
        (0.80, 0.88, 1.0, 1),
        0.22,
    )

    camera = bpy.data.objects.new("Camera", bpy.data.cameras.new("Camera"))
    scene.collection.objects.link(camera)
    scene.camera = camera
    camera.data.clip_end, camera.data.sensor_width = 6000, 36
    camera.data.sensor_fit = "HORIZONTAL"
    paper = bpy.data.objects["Sweep"]
    subject = bpy.data.collections.new("Subject")
    for name in ("Glove",):
        subject.objects.link(bpy.data.objects[name])
    for name in args.views:
        az, el, at, dist, lens, size, stop, turn = views(data, floor)[name]
        for ob in [o for o in scene.objects if o.type == "LIGHT"]:
            bpy.data.objects.remove(ob)
        mid = (0, 0, 85)
        softbox("Key", mid, turn - 74, 34, 620, (300, 460), 7800, (1.0, 0.965, 0.92))
        softbox(
            "Rim",
            mid,
            turn + 128,
            28,
            560,
            (120, 520),
            4600,
            (0.86, 0.94, 1.0),
            subject,
        )
        softbox("Front", mid, turn + 12, 20, 900, (600, 600), 2000, (0.93, 0.97, 1.0))
        softbox("Top", mid, turn, 84, 640, (420, 420), 1500)
        paper.rotation_euler[2] = math.radians(az)
        camera.data.lens = lens
        camera.location = orbit(at, az, el, dist)
        aim(camera, at)
        camera.data.dof.use_dof = True
        camera.data.dof.focus_distance = dist - (12 if name == "hero" else 4)
        # Scene units are mm, so the metre-based aperture has to be scaled up.
        camera.data.dof.aperture_fstop = stop / 1000
        scene.render.resolution_x, scene.render.resolution_y = size
        scene.view_settings.exposure = -0.45 if name in ("closeup", "macro") else -0.35
        scene.render.filepath = str(args.out / f"{args.finish}_{name}.png")
        bpy.ops.render.render(write_still=True)
    if args.save_blend:
        bpy.ops.wm.save_as_mainfile(filepath=str(args.out / "glove.blend"))


if __name__ == '__main__':
    main()
