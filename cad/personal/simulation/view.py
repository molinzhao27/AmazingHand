"""Look at the rig: interactive (run with mjpython on macOS) or --render to PNG.

In the viewer drag a link (ctrl + right mouse) and let go to see the springs
return it. The five sliders reel tendon in, in mm; zero is fully released.
"""

import argparse
import time
from pathlib import Path

import mujoco
import numpy as np

from model import HERE, MM, ORIENTATIONS, build, skin_xml
from rig import Hand


def camera(azimuth, elevation, distance=0.3):
    c = mujoco.MjvCamera()
    c.lookat[:] = (0, 0.09, -0.02)
    c.azimuth, c.elevation, c.distance = azimuth, elevation, distance
    return c


def settle(m, d, ctrl, seconds=2.5):
    d.ctrl[:] = ctrl
    mujoco.mj_step(m, d, round(seconds / m.opt.timestep))


def sheet(m, d, path, skin=None):
    """Rows: rest, tendons in, after release. Columns: dorsal, thumb side, palmar."""
    from PIL import Image

    renderer = mujoco.Renderer(m, 520, 520)
    views = [camera(90, -89), camera(0, -8), camera(90, 60)]
    option = mujoco.MjvOption()
    option.geomgroup[0] = skin is None  # the envelope replaces the proxies
    rows = []
    for ctrl in (0 * d.ctrl, m.actuator_ctrlrange[:, 1], 0 * d.ctrl):
        settle(m, d, ctrl)
        row = []
        for c in views:
            renderer.update_scene(d, c, option)
            row.append(renderer.render())
        rows.append(np.hstack(row))
    if skin is not None:
        # MuJoCo's own blended vertices against surface.py at the rest pose.
        v = np.array(renderer.scene.skinvert).reshape(-1, 3) / MM
        e = np.linalg.norm(v[: len(skin.mesh.vertices)] - skin.vertices("rest"), axis=1)
        print(f"skin vs surface.py at rest: max {e.max():.4f} mm")
    Image.fromarray(np.vstack(rows)).save(path, optimize=True)
    renderer.close()
    print(path)


def interactive(m, d, demo):
    import mujoco.viewer

    full = m.actuator_ctrlrange[:, 1]
    with mujoco.viewer.launch_passive(m, d) as v:
        v.cam.lookat[:] = (-0.012, 0.085, -0.02)
        v.opt.geomgroup[0] = m.nskin == 0
        v.cam.distance, v.cam.azimuth, v.cam.elevation = 0.4, 35, -30
        while v.is_running():
            start = time.time()
            if demo:
                # Each digit in turn: reel in for 1.5 s, let go for 1.5 s.
                n, phase = divmod(d.time / 3, 1)
                with v.lock():
                    d.ctrl[:] = 0
                    if phase < 0.5:
                        i = int(n) % m.nu
                        d.ctrl[i] = full[i] * min(1, phase / 0.35)
            for _ in range(16):
                mujoco.mj_step(m, d)
            v.sync()
            time.sleep(max(0, 16 * m.opt.timestep - time.time() + start))


if __name__ == "__main__":
    a = argparse.ArgumentParser(description=__doc__)
    a.add_argument("--variant", default="slim", choices=["slim", "photo"])
    a.add_argument("--gravity", default="palm_down", choices=ORIENTATIONS)
    a.add_argument("--friction", type=float, default=0.0, help="N·m per joint")
    a.add_argument("--skin", action="store_true", help="show ../surface.py instead of links")
    a.add_argument("--demo", action="store_true", help="cycle the tendons")
    a.add_argument("--render", type=Path, nargs="?", const=HERE / "preview.png")
    args = a.parse_args()
    hand = Hand(args.variant)
    text, skin = skin_xml(hand) if args.skin else ("", None)
    m, d, _ = build(hand, gravity=args.gravity, friction=args.friction, skin=text)
    if args.render:
        sheet(m, d, args.render, skin)
    else:
        interactive(m, d, args.demo)
