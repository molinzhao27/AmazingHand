"""Local independent-joint simulator. No connection to a controller or network."""

import argparse
import time
from functools import lru_cache
from pathlib import Path

import glfw
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont

if __package__:
    from .model import DIGITS, POSES, RANGES, load
else:
    from model import DIGITS, POSES, RANGES, load

PRESETS = ("rest", "straight", "spread", "curl", "fist", "point", "bottle")
ACCENT = "#046f69"
INK = "#203034"
DIM = "#56686b"
PAPER = "#f5f7f6"
WHITE = "#ffffff"


@lru_cache(maxsize=24)
def font(size, bold=False):
    name = "Arial Bold" if bold else "Arial"
    file = Path("/System/Library/Fonts/Supplemental") / (name + ".ttf")
    if not file.exists():
        from matplotlib.font_manager import FontProperties, findfont

        file = findfont(FontProperties(weight="bold" if bold else "normal"))
    return ImageFont.truetype(str(file), size)


class Studio:
    def __init__(self, window, model):
        self.w = window
        self.m = model
        self.d = mj.MjData(model)
        self.scene = mj.MjvScene(model, maxgeom=600)
        self.ctx = mj.MjrContext(model, mj.mjtFontScale.mjFONTSCALE_150)
        self.cam = mj.MjvCamera()
        self.opt = mj.MjvOption()
        self.active = None
        self.focus = 0
        self.glove = True
        self.pose = "rest"
        self.last = (0, 0)
        self.dirty = True
        self.panel = None
        self.track = []
        self.buttons = []
        self.snap("rest", True)
        self.reset_cam()
        self.resize()
        glfw.set_window_refresh_callback(window, self.invalidate)
        glfw.set_window_size_callback(window, self.resize)
        glfw.set_mouse_button_callback(window, self.button)
        glfw.set_cursor_pos_callback(window, self.motion)
        glfw.set_scroll_callback(window, self.scroll)
        glfw.set_key_callback(window, self.key)

    def resize(self, *args):
        self.width, self.height = glfw.get_window_size(self.w)
        self.fw, self.fh = glfw.get_framebuffer_size(self.w)
        self.pw = min(386, max(306, round(self.width * 0.32)))
        self.px = round(self.fw * self.pw / max(self.width, 1))
        self.invalidate()

    def invalidate(self, *args):
        self.panel = None
        self.dirty = True

    def snap(self, name, instant=False):
        self.pose = name
        self.guide = name == "bottle"
        self.d.ctrl[:] = POSES[name]
        if instant:
            self.d.qpos[:] = np.deg2rad(self.d.ctrl)
            self.d.qvel[:] = 0
            mj.mj_forward(self.m, self.d)
        self.invalidate()

    def reset_cam(self):
        self.cam.lookat[:] = [0, 0.031, 0.083]
        self.cam.azimuth = -104
        self.cam.elevation = -12
        self.cam.distance = 0.326
        self.dirty = True

    def toggle(self, glove):
        self.glove = glove
        self.invalidate()

    def toggle_guide(self):
        self.guide = not self.guide
        self.invalidate()

    def set_joint(self, i, value):
        self.focus = i
        self.pose = "manual"
        self.d.ctrl[i] = np.clip(round(value, 1), *RANGES[i])
        self.invalidate()

    def move_slider(self, i, x):
        a, b, _ = self.track[i]
        lo, hi = RANGES[i]
        self.set_joint(i, lo + (x - a) / (b - a) * (hi - lo))

    def button(self, w, key, action, mods):
        x, y = glfw.get_cursor_pos(w)
        self.last = x, y
        if action == glfw.RELEASE:
            self.active = None
            self.invalidate()
            return
        x -= self.width - self.pw
        if x < 0:
            self.active = "orbit" if key == glfw.MOUSE_BUTTON_LEFT else "pan"
            return
        for l, t, r, b, fn in self.buttons:
            if l <= x <= r and t <= y <= b:
                fn()
                return
        for i, (a, b, cy) in enumerate(self.track):
            if abs(y - cy) < self.dy / 2:
                if key == glfw.MOUSE_BUTTON_RIGHT:
                    self.set_joint(i, POSES["rest"][i])
                elif x >= a - 12 and x <= b + 12:
                    self.active = i
                    self.move_slider(i, x)
                else:
                    self.focus = i
                    self.invalidate()
                return

    def motion(self, w, x, y):
        dx = x - self.last[0]
        dy = y - self.last[1]
        self.last = x, y
        if self.active is None or self.height < 1:
            return
        if isinstance(self.active, int):
            self.move_slider(self.active, x - self.width + self.pw)
            return
        mode = (
            mj.mjtMouse.mjMOUSE_ROTATE_V
            if self.active == "orbit"
            else mj.mjtMouse.mjMOUSE_MOVE_V
        )
        mj.mjv_moveCamera(self.m, mode, dx / self.height, dy / self.height, self.cam)
        self.dirty = True

    def scroll(self, w, x, y):
        self.cam.distance = np.clip(self.cam.distance * np.exp(-0.055 * y), 0.105, 1.1)
        self.dirty = True

    def key(self, w, k, sc, action, mods):
        if action not in (glfw.PRESS, glfw.REPEAT):
            return
        if glfw.KEY_1 <= k < glfw.KEY_1 + len(PRESETS):
            self.snap(PRESETS[k - glfw.KEY_1])
        elif k == glfw.KEY_B:
            self.toggle_guide()
        elif k == glfw.KEY_G:
            self.toggle(not self.glove)
        elif k in (glfw.KEY_R, glfw.KEY_HOME):
            self.reset_cam()
        elif k in (glfw.KEY_UP, glfw.KEY_DOWN, glfw.KEY_TAB):
            self.focus = (
                self.focus + (-1 if k == glfw.KEY_UP or mods & glfw.MOD_SHIFT else 1)
            ) % 19
            self.invalidate()
        elif k in (glfw.KEY_LEFT, glfw.KEY_RIGHT):
            step = (0.1 if mods & glfw.MOD_SHIFT else 1) * (
                -1 if k == glfw.KEY_LEFT else 1
            )
            self.set_joint(self.focus, self.d.ctrl[self.focus] + step)
        elif k == glfw.KEY_ESCAPE:
            glfw.set_window_should_close(w, True)

    def controls(self):
        s = 2
        w, h = self.pw, self.height
        im = Image.new("RGB", (w * s, h * s), PAPER)
        g = ImageDraw.Draw(im)
        self.buttons = []
        self.track = []

        def put(x, y, label, sz=13, col=INK, b=False, align="lm"):
            g.text(
                (round(x * s), round(y * s)),
                label,
                font=font(sz * s, b),
                fill=col,
                anchor=align,
            )

        def box(x, y, u, v, r, c):
            g.rounded_rectangle(
                tuple(round(z * s) for z in (x, y, u, v)), radius=s * r, fill=c
            )

        def row(y, items):
            width = (w - 36 + 5) / len(items)
            for j, (label, on, fn) in enumerate(items):
                l = 18 + j * width
                r = l + width - 5
                box(l, y, r, y + 26, 6, ACCENT if on else "#e2e9e8")
                put((l + r) / 2, y + 13, label, 12, WHITE if on else INK, on, "mm")
                self.buttons.append((l, y, r, y + 26, fn))

        put(19, 24, "Right hand", 21, INK, True)
        put(w - 18, 24, "MuJoCo   /   19 DOF", 12, ACCENT, True, "rm")
        row(
            47,
            [
                ("White glove", self.glove, lambda: self.toggle(True)),
                ("Mechanism", not self.glove, lambda: self.toggle(False)),
                ("Reset view", False, self.reset_cam),
            ],
        )
        for j, ns in enumerate((PRESETS[:4], PRESETS[4:])):
            row(
                84 + 31 * j,
                [
                    (
                        {"straight": "Open", "bottle": "Bottle pose"}.get(p, p.title()),
                        p == self.pose,
                        lambda f=p: self.snap(f),
                    )
                    for p in ns
                ],
            )
        y = 155
        self.dy = (h - y - 59) / 24
        for k, n in enumerate(DIGITS):
            put(19, y + self.dy * 0.48, n.upper(), 11, ACCENT, True)
            y += self.dy
            for t in (
                ("Opposition", "MCP", "IP")
                if k == 4
                else ("Spread", "MCP", "PIP", "DIP")
            ):
                i = len(self.track)
                cy = y + self.dy * 0.47
                a = 101
                b = w - 72
                self.track.append((a, b, cy))
                if i == self.focus:
                    box(10, y, w - 10, y + self.dy - 1, 6, "#e0eeeb")
                put(20, cy, t, 12, INK, i == self.focus)
                value = self.d.ctrl[i]
                lo, hi = RANGES[i]
                m = a + (b - a) * (value - lo) / (hi - lo)
                box(a, cy - 1.5, b, cy + 1.5, 1, "#c3d0cd")
                box(a, cy - 1.5, m, cy + 1.5, 1, ACCENT)
                g.ellipse(
                    tuple(z * s for z in (m - 5.3, cy - 5.3, m + 5.3, cy + 5.3)), ACCENT
                )
                put(w - 20, cy, f"{value:.1f}°", 12, INK, False, "rm")
                y += self.dy
        put(18, h - 36, "Drag to orbit   ·   Scroll to zoom   ·   G for glove", 11, DIM)
        put(18, h - 17, "B · 65 mm guide   /   Virtual joints only", 11, DIM)
        if im.size != (self.px, self.fh):
            im = im.resize((self.px, self.fh), Image.Resampling.LANCZOS)
        return np.ascontiguousarray(np.asarray(im)[::-1])

    def draw(self):
        if self.fh < 1 or self.fw <= self.px:
            return
        self.opt.geomgroup[1] = int(not self.glove)
        self.opt.geomgroup[3] = int(self.guide)
        self.opt.flags[mj.mjtVisFlag.mjVIS_SKIN] = int(self.glove)
        mj.mjv_updateScene(
            self.m, self.d, self.opt, None, self.cam, mj.mjtCatBit.mjCAT_ALL, self.scene
        )
        vw = self.fw - self.px
        mj.mjr_render(mj.MjrRect(0, 0, vw, self.fh), self.scene, self.ctx)
        if self.panel is None:
            self.panel = self.controls()
        mj.mjr_drawPixels(
            self.panel.ravel(), None, mj.MjrRect(vw, 0, self.px, self.fh), self.ctx
        )
        self.dirty = False

    def screenshot(self, path):
        rgb = np.empty((self.fh, self.fw, 3), np.uint8)
        mj.mjr_readPixels(
            rgb.ravel(), None, mj.MjrRect(0, 0, self.fw, self.fh), self.ctx
        )
        Image.fromarray(rgb[::-1]).save(path)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--snapshot", type=Path)
    parser.add_argument("--bare", action="store_true")
    parser.add_argument("--pose", choices=list(POSES), default="rest")
    parser.add_argument("--test", action="store_true")
    args = parser.parse_args()
    m = load()
    if not glfw.init():
        raise RuntimeError("GLFW needs a window session")
    if args.test:
        glfw.window_hint(glfw.VISIBLE, False)
    _, _, width, height = glfw.get_monitor_workarea(glfw.get_primary_monitor())
    w = glfw.create_window(
        min(1150, width - 36),
        min(858, height - 44),
        "Right hand  •  MuJoCo",
        None,
        None,
    )
    if not w:
        raise RuntimeError("Unable to create the MuJoCo window")
    glfw.set_window_size_limits(w, 720, 610, glfw.DONT_CARE, glfw.DONT_CARE)
    glfw.make_context_current(w)
    glfw.swap_interval(1)
    app = Studio(w, m)
    app.toggle(not args.bare)
    app.snap(args.pose, True)
    last = time.monotonic()
    try:
        while not glfw.window_should_close(w):
            now = time.monotonic()
            nstep = max(1, min(50, round((now - last) / m.opt.timestep)))
            last = now
            moving = (
                np.max(np.abs(np.rad2deg(app.d.qpos) - app.d.ctrl)) > 0.001
                or np.max(abs(app.d.qvel)) > 1.0e-4
            )
            if moving or app.dirty:
                mj.mj_step(m, app.d, nstep)
                mj.mj_forward(m, app.d)
                app.draw()
                if args.snapshot:
                    args.snapshot.parent.mkdir(exist_ok=True, parents=True)
                    app.screenshot(args.snapshot)
                    args.snapshot = None
                glfw.swap_buffers(w)
            if args.test:
                break
            if moving:
                glfw.poll_events()
            else:
                glfw.wait_events_timeout(0.1)
    finally:
        app.ctx.free()
        glfw.destroy_window(w)
        glfw.terminate()


if __name__ == "__main__":
    main()
