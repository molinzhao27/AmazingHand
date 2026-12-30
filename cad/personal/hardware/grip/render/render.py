"""Studio product render of the gloved right hand holding the 65 mm PET bottle.

blender -b -t 4 --python-exit-code 1 -P render.py -- [--views hero profile]
Units are millimetres, +Z is up, the bottle axis is the Z axis.
"""

import argparse
import json
import sys
from pathlib import Path

import bpy
import numpy as np
from mathutils import Vector

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2] / "textile"))
from render import Nodes, aim, orbit, plain, softbox

GRIP = json.loads((HERE.parent / "target.json").read_text())
R = GRIP["diameter_mm"] / 2
WALL, BASE, SHOULDER, NECK, LIP = 0.35, -82, 57, 97, 113  # as in ../../viewer/bottle.js


def surface(name, vertices, faces, material):
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(vertices, [], faces)
    mesh.update()
    mesh.polygons.foreach_set("use_smooth", np.ones(len(mesh.polygons), bool))
    if material:
        mesh.materials.append(material)
    ob = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(ob)
    return ob


def lathe(name, line, material, n=360, knurl=None):
    """Revolve (radius, z) points. Normals face right of the travel direction."""
    line = np.array(line, float)
    a = 2 * np.pi * np.arange(n) / n
    r = np.repeat(line[:, :1], n, 1)
    if knurl is not None:
        r = r + np.array(knurl)[:, None] * 0.34 * np.tanh(2.4 * np.cos(60 * a))
    v = np.stack([r * np.cos(a), r * np.sin(a), np.repeat(line[:, 1:], n, 1)], -1)
    i, j = np.meshgrid(np.arange(len(line) - 1), np.arange(n), indexing="ij")
    q = lambda i, j: i * n + j % n
    f = np.stack([q(i, j), q(i, j + 1), q(i + 1, j + 1), q(i + 1, j)], -1).reshape(-1, 4)
    return surface(name, v.reshape(-1, 3), f.tolist(), material)


# ------------------------------------------------------------------ materials
def glove_material():
    """One white film: fine grain and faint creases, both fixed to the open hand."""
    mat = bpy.data.materials.new("Glove")
    n = Nodes(mat)
    p = n.attr("bind", True)
    fine = n.new("ShaderNodeTexNoise", 0, Vector=p, Scale=2.1, Detail=2.5, Roughness=0.62)
    broad = n.new("ShaderNodeTexNoise", 0, Vector=p, Scale=0.16, Detail=2.0)
    # Soft wrinkles run round the fingers and the cuff, only where the film is slack.
    q = n.new("ShaderNodeVectorMath", 0, {"operation": "MULTIPLY"}, i0=p, i1=(0.045, 0.17, 0.045))
    folds = n.new("ShaderNodeTexNoise", 0, Vector=q, Scale=1.0, Detail=1.5, Distortion=0.7)
    folds = n.math("MULTIPLY", n.math("SUBTRACT", folds, 0.5), n.math("MULTIPLY", n.attr("slack"), 2.2))
    height = n.math("MULTIPLY_ADD", fine, 0.125, n.math("MULTIPLY_ADD", broad, 0.30, folds))
    bump = n.new("ShaderNodeBump", 0, Strength=1.0, Distance=1.0, Height=height)
    shader = n.new("ShaderNodeBsdfPrincipled", 0, Base_Color=(0.83, 0.825, 0.805),
                   Roughness=0.56, Specular_IOR_Level=0.36, Normal=bump,
                   Subsurface_Weight=0.25, Subsurface_Scale=0.6,
                   Subsurface_Radius=(1.0, 0.85, 0.72))  # fmt: skip
    out = n.tree.nodes.new("ShaderNodeOutputMaterial")
    n.tree.links.new(shader, out.inputs["Surface"])
    return mat


def clear(name, ior, tint=(1, 1, 1), shade=0.97):
    """One refracting interface. Shadow rays pass, so no caustics are needed."""
    mat = bpy.data.materials.new(name)
    n = Nodes(mat)
    path = n.tree.nodes.new("ShaderNodeLightPath").outputs
    glass = n.new("ShaderNodeBsdfGlass", 0, Color=tint, Roughness=0.0, IOR=ior)
    through = n.new("ShaderNodeBsdfTransparent", 0, Color=(shade, shade, shade))
    easy = n.math("MAXIMUM", path["Is Shadow Ray"], path["Is Diffuse Ray"])
    out = n.tree.nodes.new("ShaderNodeOutputMaterial")
    n.tree.links.new(n.new("ShaderNodeMixShader", 0, i0=easy, i1=glass, i2=through),
                     out.inputs["Surface"])  # fmt: skip
    return mat


def paper():
    """Warm grey backdrop with a soft pool of light behind the subject."""
    mat = bpy.data.materials.new("Paper")
    n = Nodes(mat)
    p = n.new("ShaderNodeTexCoord", 3)  # object space, mm
    r = n.new("ShaderNodeVectorMath", 1, {"operation": "LENGTH"}, i0=p)
    glow = n.ramp(r, 0.0, 360.0, 1.0, 0.0)
    colour = n.mix(glow, (0.125, 0.119, 0.112), (0.430, 0.405, 0.375))
    out = n.tree.nodes.new("ShaderNodeOutputMaterial")
    n.tree.links.new(n.new("ShaderNodeEmission", 0, Color=colour, Strength=1.0), out.inputs["Surface"])
    return mat


# --------------------------------------------------------------------- bottle
def bottle(cap_colour):
    """500 ml bottle. The 65 mm body is the design input, the rest is illustration.

    Four interfaces, normals outwards: air/PET, PET/water, PET/air and water/air.
    """
    pet, water = 1.575, 1.333
    ribs = (-60, -46, -32, -18, -4, 10, 24, 38)
    a = np.linspace(0, np.pi / 2, 16)
    foot = np.c_[R - 5.5 + 5.5 * np.sin(a), BASE + 5.5 - 5.5 * np.cos(a)]
    z = np.arange(BASE + 6.5, SHOULDER, 0.4)
    rib = sum(0.9 * np.exp(-(((z - c) / 1.9) ** 2)) for c in ribs)
    t = np.linspace(0, 1, 60)[:, None]
    knots = np.array([(R, SHOULDER), (R, SHOULDER + 20), (13.2, NECK - 19), (12.6, NECK)])
    dome = ((1 - t) ** 3 * knots[0] + 3 * t * (1 - t) ** 2 * knots[1]
            + 3 * t**2 * (1 - t) * knots[2] + t**3 * knots[3])  # fmt: skip
    punt = [(0, BASE + 5), (13, BASE + 4), (21, BASE + 1.4), (R - 7.5, BASE + 0.1)]
    finish = [(12.6, NECK + 1), (16.2, NECK + 1.4), (16.5, NECK + 2.1), (16.2, NECK + 2.8),
              (12.6, NECK + 3.2), (12.6, LIP)]  # fmt: skip
    outer = np.vstack([punt, foot, np.c_[R - rib, z], dome, finish])
    inner = np.vstack([[(r, h + WALL) for r, h in punt], foot + [-WALL, WALL],
                       np.c_[R - WALL - rib, z], dome - [WALL, 0], [(12.6 - WALL, LIP)]])  # fmt: skip
    inner[:, 0] = np.maximum(inner[:, 0], 0)

    # Fill to the stated mass, taking 25 g for the bottle itself.
    r, h = inner.T
    volume = np.r_[0, np.cumsum(np.pi / 3 * (r[:-1] ** 2 + r[:-1] * r[1:] + r[1:] ** 2) * np.diff(h))]
    level = float(np.interp((GRIP["filled_mass_g"] - 25) * 1000, volume, h))
    k = int(np.searchsorted(h[20:], level)) + 20
    edge = (float(np.interp(level, h[20:], r[20:])), level)
    print(f"water level {level:.1f} mm above the grip centre")

    lathe("PET outside", np.vstack([outer, [(12.6 - WALL, LIP)]]), clear("Air to PET", pet))
    lathe("Wet wall", np.vstack([inner[:k], [edge]]), clear("PET to water", water / pet))
    lathe("Dry wall", np.vstack([[edge], inner[k:]]), clear("PET to air", 1 / pet))
    skin = [(edge[0], level), (edge[0] - 0.5, level - 0.28), (edge[0] - 1.6, level - 0.5), (0, level - 0.55)]
    lathe("Water surface", skin, clear("Water to air", water))

    lid = plain("Cap", cap_colour, 0.36, Specular_IOR_Level=0.45, Subsurface_Weight=0.1, Subsurface_Scale=1.0)
    lathe("Tamper band", [(13.4, NECK + 4), (15.1, NECK + 4.1), (15.3, NECK + 4.5), (15.3, NECK + 6.4),
                          (15, NECK + 6.8), (13.6, NECK + 6.8)], lid)  # fmt: skip
    side = [(13.6, NECK + 7.3, 0), (14.7, NECK + 7.3, 0), (15.05, NECK + 7.7, 1), (15, LIP + 1.4, 1),
            (14.75, LIP + 2.5, 0.6), (14.2, LIP + 3.4, 0), (13.2, LIP + 3.85, 0), (11.5, LIP + 3.95, 0),
            (0, LIP + 3.95, 0)]  # fmt: skip
    lathe("Cap", [s[:2] for s in side], lid, n=1440, knurl=[s[2] for s in side])


def hand(data):
    ob = surface("Glove", data["vertices"], data["faces"].tolist(), glove_material())
    ob.data.attributes.new("bind", "FLOAT_VECTOR", "POINT").data.foreach_set(
        "vector", data["bind"].ravel())  # fmt: skip
    ob.data.attributes.new("slack", "FLOAT", "POINT").data.foreach_set("value", data["slack"])
    # Shallow crossing folds on the closing side of the bent joints.
    normal = np.empty(len(ob.data.vertices) * 3, "f4")
    ob.data.vertices.foreach_get("normal", normal)
    r = np.hypot(*data["vertices"][:, :2].T)
    fold = 0.7 * data["folds"] * np.clip((r - R) / 2, 0, 1)  # never into the bottle
    v = data["vertices"] + fold[:, None] * normal.reshape(-1, 3)
    ob.data.vertices.foreach_set("co", v.astype("f4").ravel())
    ob.data.update()
    # The hand continues into the wrist: a dark plug just inside the cuff.
    loop, inward = data["hem"], data["axes"][:, 1]
    centre = loop.mean(0)
    plug = centre + 0.985 * (loop - centre) + 1.5 * inward
    surface("Wrist", plug, [list(range(len(plug)))], plain("Wrist", (0.05, 0.055, 0.06), 0.6))


# --------------------------------------------------------------------- studio
VIEWS = {
    # azimuth, elevation, target, distance, lens, size, f-stop, key light side
    "hero": (206, 9, (-34, 0, 15), 900, 150, (1600, 2000), 22, 1),
    "profile": (38, 9, (-41, 0, 15), 900, 146, (1600, 2000), 22, -1),
}


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--views", nargs="+", default=list(VIEWS))
    p.add_argument("--samples", type=int, default=128)
    p.add_argument("--scale", type=int, default=100, help="resolution percent")
    p.add_argument("--threads", type=int, default=4)
    p.add_argument("--data", type=Path, default=HERE / "out/hand.npz")
    p.add_argument("--out", type=Path, default=HERE)
    p.add_argument("--crop", type=float, nargs=4, help="left right bottom top, 0 to 1")
    p.add_argument("--orbit", type=float, nargs="*", help="preview azimuths instead of views")
    args = p.parse_args(sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else [])

    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.unit_settings.system, scene.unit_settings.scale_length = "METRIC", 0.001
    scene.render.engine = "CYCLES"
    scene.render.threads_mode, scene.render.threads = "FIXED", args.threads
    c = scene.cycles
    c.device, c.samples, c.seed = "CPU", args.samples, 7
    c.use_adaptive_sampling, c.adaptive_threshold = True, 0.01
    c.use_denoising, c.denoiser = True, "OPENIMAGEDENOISE"
    c.max_bounces, c.transmission_bounces, c.glossy_bounces = 20, 20, 8
    c.diffuse_bounces, c.transparent_max_bounces = 4, 24
    c.caustics_reflective = c.caustics_refractive = False
    scene.view_settings.view_transform = "AgX"
    scene.view_settings.look = "AgX - Medium High Contrast"
    scene.view_settings.exposure = 0.28
    scene.render.image_settings.file_format = "PNG"
    scene.render.resolution_percentage = args.scale

    if args.crop:
        r = scene.render
        r.use_border = r.use_crop_to_border = True
        r.border_min_x, r.border_max_x, r.border_min_y, r.border_max_y = args.crop

    hand(np.load(args.data))
    bottle((0.035, 0.12, 0.27))

    camera = bpy.data.objects.new("Camera", bpy.data.cameras.new("Camera"))
    scene.collection.objects.link(camera)
    scene.camera = camera
    camera.data.clip_end, camera.data.sensor_width = 9000, 36
    camera.data.sensor_fit = "HORIZONTAL"
    scene.world = bpy.data.worlds.new("Studio")
    scene.world.use_nodes = True
    fill = scene.world.node_tree.nodes["Background"].inputs
    fill[0].default_value, fill[1].default_value = (1.0, 0.985, 0.97, 1), 0.16

    shots = {n: VIEWS[n] for n in args.views}
    if args.orbit:
        shots = {f"orbit_{a:.0f}": (a, 9, (0, 0, 17), 900, 128, (1600, 1600), 22, -1) for a in args.orbit}
    for name, (az, el, at, dist, lens, size, stop, side_of_key) in shots.items():
        for ob in [o for o in scene.objects if o.type == "LIGHT" or o.name.startswith("Backdrop")]:
            bpy.data.objects.remove(ob)
        softbox("Key", (0, 0, 0), az + 72 * side_of_key, 42, 620, (260, 420), 4300, (1.0, 0.975, 0.945))
        softbox("Edge", (0, 0, 0), az - 112 * side_of_key, 14, 600, (150, 620), 1800, (0.98, 0.985, 1.0))
        softbox("Front", (0, 0, 0), az - 30 * side_of_key, 8, 950, (700, 700), 800, (1.0, 0.99, 0.98))
        softbox("Top", (0, 0, 0), az, 84, 640, (420, 420), 700)
        # The backdrop faces the lens, its light pool slightly behind the bottle.
        gaze = (Vector(at) - orbit(at, az, el, dist)).normalized()
        wall = surface("Backdrop", [(-3e3, -3e3, 0), (3e3, -3e3, 0), (3e3, 3e3, 0), (-3e3, 3e3, 0)],
                       [(0, 1, 2, 3)], paper())  # fmt: skip
        wall.location = Vector(at) + gaze * 650 + Vector((0, 0, 30))
        aim(wall, at)
        camera.data.lens = lens
        camera.location = orbit(at, az, el, dist)
        aim(camera, at)
        camera.data.dof.use_dof = True
        camera.data.dof.focus_distance = dist - 25
        camera.data.dof.aperture_fstop = stop / 1000  # millimetre scene
        scene.render.resolution_x, scene.render.resolution_y = size
        scene.render.filepath = str(args.out / f"{name}.png")
        bpy.ops.render.render(write_still=True)


if __name__ == "__main__":
    main()
