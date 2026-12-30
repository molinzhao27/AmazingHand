"""Preview renders of rack.glb. Run: blender -b -P render.py -- VIEW OUT.png [SAMPLES]   (VIEW: hero, open, side, channel, back, under)"""

import json
import sys
from math import radians
from pathlib import Path

import bpy
from mathutils import Matrix, Vector

HERE = Path(__file__).resolve().parent
view, out, *rest = sys.argv[sys.argv.index("--") + 1:]
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.gltf(filepath=str(HERE / "rack.glb"))
sc = bpy.context.scene
for o in sc.objects:  # the file is Z up, the importer assumes Y up
    if o.parent is None:
        o.matrix_world = Matrix.Rotation(radians(-90), 4, "X") @ o.matrix_world

for n, p in json.loads((HERE / "rack.json").read_text())["ports"].items():  # a short sheath from every port
    x, y, z = p["xyz"]
    cu = bpy.data.curves.new(n, "CURVE")
    cu.dimensions, cu.bevel_depth = "3D", 0.001
    sp = cu.splines.new("BEZIER")
    sp.bezier_points.add(1)
    for q, (at, h) in zip(sp.bezier_points, (((x, y, z), 30), ((x * 0.8, y + 85, z + 6), 30))):
        q.co = Vector(at) * 0.001
        q.handle_left, q.handle_right = (Vector((at[0], at[1] + d, at[2])) * 0.001 for d in (-h, h))
    o = bpy.data.objects.new(n + "_run", cu)
    m = bpy.data.materials.new("ptfe")
    m.use_nodes = True
    m.node_tree.nodes["Principled BSDF"].inputs["Base Color"].default_value = (0.9, 0.9, 0.88, 1)
    cu.materials.append(m)
    sc.collection.objects.link(o)

VIEWS = {  # target mm, camera mm, lens
    "hero": ((0, 16, 28), (-310, 480, 340), 55),
    "open": ((-96, 3, 52), (-190, 210, 260), 62),
    "channel": ((-40, 8, 54), (-95, 95, 150), 70),
    "side": ((96, 8, 54), (60, 110, 190), 60),
    "back": ((-60, -10, 35), (-330, -330, 210), 55),
    "under": ((-96, 0, 25), (-190, -200, -210), 50),
}
if view != "hero":
    for o in list(sc.objects):
        if "cover" in o.name or (view != "under" and o.name.endswith("fasteners")):
            o.hide_render = True
target, eye, lens = VIEWS[view]
cam = bpy.data.objects.new("cam", bpy.data.cameras.new("cam"))
sc.collection.objects.link(cam)
cam.data.lens, cam.data.clip_start = lens, 0.001
cam.location = Vector(eye) * 0.001
cam.rotation_euler = (Vector(target) * 0.001 - cam.location).to_track_quat("-Z", "Y").to_euler()
sc.camera = cam
if view != "under":
    bpy.ops.mesh.primitive_plane_add(size=6)
    m = bpy.data.materials.new("desk")
    m.use_nodes = True
    m.node_tree.nodes["Principled BSDF"].inputs["Base Color"].default_value = (0.62, 0.62, 0.6, 1)
    m.node_tree.nodes["Principled BSDF"].inputs["Roughness"].default_value = 0.7
    bpy.context.object.data.materials.append(m)
for at, power, size in (((-0.5, 0.5, 0.9), 14, 0.5), ((0.7, 0.2, 0.7), 7, 0.7), ((0, -0.8, 0.5), 5, 0.6), ((0, -0.3, -0.7), 5 if view == "under" else 0, 0.8)):
    li = bpy.data.objects.new("key", bpy.data.lights.new("key", "AREA"))
    li.data.energy, li.data.size, li.location = power, size, at
    li.rotation_euler = (-Vector(at)).to_track_quat("-Z", "Y").to_euler()
    sc.collection.objects.link(li)
w = bpy.data.worlds.new("w")
w.use_nodes = True
w.node_tree.nodes["Background"].inputs[0].default_value = (0.8, 0.84, 0.88, 1)
w.node_tree.nodes["Background"].inputs[1].default_value = 0.45
sc.world = w
sc.render.engine = "CYCLES"
sc.cycles.samples = int(rest[0]) if rest else 48
sc.cycles.use_denoising = True
sc.render.resolution_x, sc.render.resolution_y = 1500, 950
sc.view_settings.view_transform = "AgX"
sc.render.filepath = str(Path(out).resolve())
bpy.ops.render.render(write_still=True)
