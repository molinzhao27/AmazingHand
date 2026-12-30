"""preview.png from the real solids. No window is opened."""

import importlib.util
from math import degrees

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import station as s  # noqa: E402
from matplotlib.collections import LineCollection  # noqa: E402

spec = importlib.util.spec_from_file_location("bench_draw", s.HERE.parent / "bench_fit/draw.py")
d = importlib.util.module_from_spec(spec)
spec.loader.exec_module(d)
u, c = s.u, s.c
X, Y, Z = np.eye(3)
RED, GREEN, ORANGE, SAND = "#d3352b", "#2f9e54", "#eda04a", "#efdcb8"


def tone(n):
    for key, col in (("red_", RED), ("green", GREEN), ("pin", "#7a1712"), ("slide_thumb", ORANGE), ("slide_main", SAND), ("gantry", d.BLOCK), ("beam", d.BLOCK), ("rail", "#8a6a3c"), ("thumb_stop", "#8a6a3c"),
                     ("fork", d.PRINT), ("wheel", d.PRINT), ("weight_catch", d.DECK), ("weight", "#a9d2ea"), ("bottle_plate", "#2b7a4b"), ("bottle_ladder", "#e8894a"), ("bottle_collar", "#d9a05b"),
                     ("post", d.BLOCK), ("wedge", d.BLOCK), ("block", d.BLOCK), ("bottle_leg", d.BLOCK), ("bottle_fence", d.BLOCK), ("stand", "#c9ccd1"), ("upright", "#c9ccd1"), ("sheath", "#c9ccd1"), ("cap", "#c9ccd1"), ("wrist", d.PRINT)):
        if n.startswith(key):
            return col
    return d.WOOD


def items(parts, bottle=None, hand=True, size=14.0):
    out = [(d.fine(d.tris(q), size), tone(n)) for n, q in parts.items()]
    if bottle is not None:
        out.append((d.fine(d.tris(bottle), size), "#8cc8ea"))
    W = u.st.world()
    return out + ([(t @ W[:3, :3].T + W[:3, 3], d.HAND) for t in d.hand("bottle")] if hand else [])


def view(v):
    v = np.array(v, float) / np.linalg.norm(v)
    across = np.cross(Z, v) / np.linalg.norm(np.cross(Z, v))
    return across, np.cross(v, across), v


def ropes(ax, across, up, main=0.0, thumb=0.0, low=-90.0):
    for n in u.LINES:
        state = thumb if n == s.THUMB else main
        e, touch, off, *_ = u.bare(n, state)
        paths = [(u.world(u.tube(n)[0]), 1.6), (np.array([e, touch]), 0.8)] + ([(np.array([off, [off[0], off[1], low]]), 0.8)] if not state else [])
        for q, w in paths:
            ax.add_collection(LineCollection([np.c_[q @ across, q @ up]], colors="#b3261e" if n == s.THUMB else "#1c7fb5", linewidths=w, zorder=5, linestyles="--" if state and w < 1 else "-"))


def state(ax, main, thumb, theta, title, green=0.0):
    """The slides from above, lever and beam left out."""
    p = {n: q for n, q in s.everything(main, thumb).items() if n.startswith(("bed", "slide", "fork", "wheel", "rail", "thumb_stop", "guide", "pin", "post"))}
    d.paint(ax, items(p, hand=False), X, Y, Z)
    ropes(ax, X, Y, main, thumb)
    for k, (x, y) in s.PINS.items():
        ax.plot(x, y, "x" if {"main": main, "thumb": thumb}[k] else "o", color=RED, ms=9, mew=2.5, zorder=9)
    ax.set_xlim(-235, 235), ax.set_ylim(-352, -120)
    ax.set_title(title, fontsize=10.5, loc="left", color=d.INK)


def main():
    fig = plt.figure(figsize=(15, 11.6), dpi=110)
    a, b = fig.add_axes([0.0, 0.31, 0.54, 0.66]), fig.add_axes([0.54, 0.42, 0.45, 0.48])
    parts = {n: q for n, q in s.everything(raised=False).items() if not n.startswith("weight_catch")}
    across, up, v = view([-0.62, -0.5, 0.55])
    d.paint(a, items(parts, c.bottle(False)), across, up, v)
    ropes(a, across, up)
    a.autoscale_view()
    at = lambda p: (float(np.dot(p, across)), float(np.dot(p, up)))  # noqa: E731
    a.set_title("From behind on the thumb side, holding. Weight boards left out", fontsize=10.5, loc="left", color=d.INK)
    x0, y0 = at([s.LEVER[0], s.PINS["main"][1], 171])
    d.note(a, "RED lever: lift 80 mm.\nFingers go first, then the thumb", (x0 - 150, y0 - 20), (x0, y0))
    x1, y1 = at([*s.PINS["main"], 193])
    d.note(a, "GREEN knob:\nfingers only", (x1 + 25, y1 + 190), (x1, y1))
    x2, y2 = at([-170, -250, 12])
    d.note(a, "thumb slide,\nits own pin", (x2 - 130, y2 - 75), (x2, y2))
    # section across the pins
    near = {n: q for n, q in s.everything().items() if n.startswith(("bed", "slide", "rail", "guide", "gantry", "pin", "green"))} | {"red_lever": s.lever(0), "beam": s.gantry()["beam"]}
    cut = s.box(-400, 400, s.PINS["main"][1], 0, -50, 400)
    d.paint(b, items({n: q.intersect(cut) for n, q in near.items() if q.intersect(cut).Volume() > 1}, hand=False), X, Z, -Y)
    up_lever = d.tris(s.lever(s.FULL_LIFT))
    for t in up_lever:
        b.add_patch(plt.Polygon(np.c_[t @ X, t @ Z], fc=RED, alpha=0.13, lw=0))
    for k, (x, _) in s.PINS.items():
        b.plot([x, x], [16, s.BEAM_Z[1] + s.LEVER_T], color=RED, lw=1.4, zorder=8)
    t = s.LEVER_T + s.BEAM_Z[1]
    b.plot([s.PINS["thumb"][0], s.PINS["thumb"][0] + 12, s.PINS["thumb"][0]], [t, t + 17, t + 34], color=RED, lw=1.4)
    b.plot(s.PINS["thumb"][0], t + 34, "s", color=d.INK, ms=6)
    b.plot([s.HINGE[0]] * 2, [127, t + 6], color=d.INK, lw=2.4)
    d.note(b, "35 mm slack, so the\nthumb goes last", (-150, 262), (s.PINS["thumb"][0] + 6, t + 26))
    d.note(b, "loose hinge screw", (215, 228), (s.HINGE[0], t + 6))
    d.note(b, "main pin", (50, 62), (2, 20)), d.note(b, "thumb pin", (-95, 62), (s.PINS["thumb"][0] + 3, 20))
    b.annotate("", (s.LEVER[0] + 12, t + 72), (s.LEVER[0] + 12, t + 6), arrowprops=dict(arrowstyle="->", color=RED, lw=2))
    b.set_xlim(-305, 265), b.set_ylim(-20, 300)
    b.set_title(f"Cut through both pins, seen from the desk edge. Faint: lever lifted {degrees(s.FULL_LIFT):.0f} degrees", fontsize=10.5, loc="left", color=d.INK)
    for i, (m, th, text) in enumerate(((0, 0, "1  Holding: both pins in"), (s.TRAVEL, 0, "2  Green pulled: nine lines slack, thumb held"), (s.TRAVEL, s.TRAVEL, "3  Red lifted: all ten slack"))):
        state(fig.add_axes([0.005 + i * 0.333, 0.01, 0.323, 0.27]), m, th, 0, text)
    fig.savefig(s.HERE / "preview.png"), plt.close(fig)


if __name__ == "__main__":
    main()
