"""preview.png and routes.png from the real solids. No window is opened."""

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.collections import LineCollection  # noqa: E402

import upright as u  # noqa: E402
import draw as d  # noqa: E402  ../bench_fit

COLOR = {"thumb": "#b3261e", "main": "#1c7fb5", "assist": "#2f8a4c"}
X, Y, Z = np.eye(3)


def items(weights=True):
    tone = {"bottle": "#8cc8ea", "sole": d.WOOD, "shelf": d.DECK, "stand_base": "#c9ccd1", "upright_slotted": d.PRINT, "wrist_comb": d.PRINT}
    out = [(s, tone.get(n, d.BLOCK if n.startswith(("wedge", "leg")) else "#c9ccd1")) for n, s in u.stand().items()]
    out += [(s, d.BLOCK if n.startswith(("post", "block")) else d.WOOD) for n, s in u.fixed().items()]
    out += [(s, "#efdcb8" if n == "slide" else d.PRINT) for n, s in u.moving().items()] + [(u.pin(), "#c81e1e")]
    if weights:
        out += [(s, d.BLOCK if "side" in n else d.DECK) for n, s in u.catch_frame().items()] + [(s, "#a9d2ea") for s in u.weights().values()]
    W = u.st.world()
    return [(d.fine(d.tris(s), 14.0), c) for s, c in out] + [(t @ W[:3, :3].T + W[:3, 3], d.HAND) for t in d.hand("bottle")]


def lines(ax, across, up, low=-90.0):
    for n in u.LINES:
        t = u.world(u.tube(n)[0])
        e, touch, off, *_ = u.bare(n)
        for q, w in ((t, 1.8), (np.array([e, touch]), 0.8), (np.array([off, [off[0], off[1], low]]), 0.8)):
            ax.add_collection(LineCollection([np.c_[q @ across, q @ up]], colors=COLOR[u.kind(n)], linewidths=w, zorder=5))


def preview(solid):
    fig, (a, c) = plt.subplots(1, 2, figsize=(14, 8.4), dpi=120, width_ratios=[1.05, 1])
    d.paint(a, solid, Y, Z, X)
    lines(a, Y, Z, u.UPPER_TOP)
    a.add_patch(plt.Rectangle((u.DESK_EDGE, -u.PLY - 28), 620, 28, fc="#dddfe2", ec=d.INK, lw=0.8))
    a.text(120, -28, "desk", fontsize=9, ha="center", va="center")
    d.note(a, "slide with ten wheels.\nPull the red pin: it runs forward", (-300, 235), (-250, 20))
    d.note(a, "ten seat blocks", (-120, 285), (-150, 112))
    d.note(a, "bottle 3 mm above\nits fixed shelf", (300, 330), (215, 290))
    d.note(a, "weights 15 mm above\ntheir catch boards", (-160, -300), (-335, -308), "left")
    a.set_xlim(-400, 345), a.set_ylim(-600, 375)
    a.set_title("Side view, lines loaded", fontsize=10, loc="left", color=d.INK)
    v = np.array([-0.62, -0.55, 0.56])
    v /= np.linalg.norm(v)
    across = np.cross(Z, v) / np.linalg.norm(np.cross(Z, v))
    up = np.cross(v, across)
    d.paint(c, solid, across, up, v)
    lines(c, across, up, u.UPPER_TOP)
    c.autoscale_view()
    c.set_title("From behind, thumb side", fontsize=10, loc="left", color=d.INK)
    fig.tight_layout()
    fig.savefig(u.HERE / "preview.png"), plt.close(fig)


def plan(solid):
    fig, a = plt.subplots(figsize=(11, 8.2), dpi=120)
    d.paint(a, solid, X, Y, Z)
    lines(a, X, Y)
    for n in u.LINES:
        a.text(u.WHEEL_X[n], u.AXLE_Y - 34, n.replace("_", "\n"), fontsize=7.5, ha="center", va="top", color=COLOR[u.kind(n)])
    a.plot([-260, 260], [u.DESK_EDGE] * 2, color=d.INK, lw=1, ls="--")
    a.text(262, u.DESK_EDGE, "desk edge", fontsize=8.5, va="center")
    for x, y in u.CLAMPS:
        a.add_patch(plt.Circle((x, y), 10, fc="none", ec=d.NOTE, lw=1.6, zorder=6))
    d.note(a, "clamp", (-285, -215), (-210, u.CLAMPS[0][1] + 6))
    d.note(a, "release pin", (-285, -170), (u.PIN[0] - 5, u.PIN[1]))
    a.set_xlim(-310, 320), a.set_ylim(-400, 60)
    a.set_title("From above. Red thumb, blue main, green assist. Thick: tube, thin: bare line", fontsize=10, loc="left", color=d.INK)
    fig.tight_layout()
    fig.savefig(u.HERE / "routes.png"), plt.close(fig)


if __name__ == "__main__":
    preview(items())
    plan(items(False))
