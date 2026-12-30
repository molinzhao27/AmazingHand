"""Render the bench in Blender Cycles on CPU from the exported solids."""

from pathlib import Path
import sys, argparse, json
import bpy as b
import numpy as np
from mathutils import Vector
import importlib.util

DIR = Path(__file__).resolve().parent
ROOT = DIR.parent
WORK = ROOT.parent / "out/hardware/layout"
spec = importlib.util.spec_from_file_location("hand_render", ROOT / "viewer/render.py")
render = importlib.util.module_from_spec(spec)
spec.loader.exec_module(render)
studio = render.textile


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("name", choices=["rig", "release", "overhead", "opposite", "wrist"])
    ap.add_argument("--samples", type=int, default=36)
    ap.add_argument("--percent", type=int, default=100)
    ap.add_argument("--out", type=Path, default=ROOT / "renders")
    args = ap.parse_args(sys.argv[sys.argv.index("--") + 1 :])
    b.ops.wm.read_factory_settings(use_empty=True)
    sc = b.context.scene
    sc.render.engine = "CYCLES"
    sc.cycles.device = "CPU"
    sc.cycles.samples = args.samples
    sc.cycles.use_adaptive_sampling = True
    sc.cycles.use_denoising = True
    sc.cycles.denoiser = "OPENIMAGEDENOISE"
    sc.cycles.max_bounces = 5
    sc.render.threads_mode = "FIXED"
    sc.render.threads = 6
    sc.render.image_settings.file_format = "PNG"
    sc.view_settings.view_transform = "AgX"
    sc.view_settings.look = "AgX - Medium High Contrast"
    sc.view_settings.exposure = -0.35
    sc.world = b.data.worlds.new("Sky")
    sc.world.use_nodes = True
    bg = sc.world.node_tree.nodes["Background"]
    bg.inputs[0].default_value = (0.79, 0.88, 1.0, 1)
    bg.inputs[1].default_value = 0.28
    mats = json.loads((WORK / "materials.json").read_text())
    data = np.load(WORK / "model.npz")
    points = []
    for name, color in mats.items():
        if name + "_v" not in data:
            continue
        c = np.array(list(bytes.fromhex(color))) / 255.0
        c = np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)
        metal = name in {"aluminum", "steel", "screw", "head", "pin", "spring"}
        mat = studio.plain(
            name, tuple(c), 0.37 if metal else 0.46, Metallic=0.86 if metal else 0.01
        )
        v = data[name + "_v"]
        points.append(v)
        # The shared mesh writer expects an upright hand, so undo that rotation.
        render.mesh(
            name, np.stack([v[:, 0], v[:, 2], -v[:, 1]], 1), data[name + "_f"], mat
        )
    b.ops.mesh.primitive_plane_add(size=6000, location=(0, 0, -27))
    floor = b.context.object
    floor.data.materials.append(
        studio.plain(
            "Graphite backdrop", (0.046, 0.061, 0.073), 0.91, Specular_IOR_Level=0.16
        )
    )
    aim = (0, 350, 60)
    studio.softbox("Key", aim, -42, 55, 1550, (1250, 970), 49000, (1, 0.967, 0.935))
    studio.softbox("Fill", aim, 55, 29, 1420, (1750, 640), 11500, (0.89, 0.962, 1))
    studio.softbox("Edge", aim, 175, 25, 1280, (800, 510), 24800, (0.965, 0.983, 1))
    cam = b.data.objects.new("Bench camera", b.data.cameras.new("Bench camera"))
    sc.collection.objects.link(cam)
    sc.camera = cam
    cam.data.type = "ORTHO"
    cam.data.clip_end = 7000
    az, el, w, h, at, scale = {
        "rig": (66, 39, 2440, 1350, (0, 360, 45), 0),
        "overhead": (90, 89.995, 2400, 1150, (0, 360, 45), 0),
        "opposite": (-107, 37, 2400, 1340, (0, 360, 45), 0),
        "release": (21, 58, 1940, 1350, (0, 148, 64), 484),
        "wrist": (-110, 31, 1880, 1140, (0, 718, 78), 406),
    }[args.name]
    cam.location = studio.orbit(at, az, el, 1890)
    studio.aim(cam, at)
    if scale == 0:
        b.context.view_layer.update()
        v = np.vstack(points)
        R = np.asarray(cam.matrix_world)[:3, :3]
        screen = (v - at) @ R[:, :2]
        delta = np.ptp(screen, axis=0)
        mid = (screen.min(axis=0) + screen.max(axis=0)) / 2
        cam.location += Vector(R[:, :2] @ mid)
        scale = max(delta[0], delta[1] * w / h) * 1.095
    cam.data.ortho_scale = scale
    sc.render.resolution_x = w
    sc.render.resolution_y = h
    sc.render.resolution_percentage = args.percent
    sc.render.filepath = str(args.out / (args.name + ".png"))
    b.ops.render.render(write_still=True)


if __name__ == "__main__":
    main()
