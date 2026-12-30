"""plan.png and gravity.png from the real solids. No window is opened.   python draw.py [plan] [gravity]"""

import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.collections import LineCollection, PolyCollection  # noqa: E402

import check_fit as c  # noqa: E402
import fit as f  # noqa: E402
import static  # noqa: E402

WOOD, BLOCK, DECK, PRINT, RACK, UNIT, HAND = "#e3cda4", "#b98547", "#efdcb8", "#e8894a", "#8f9aa8", "#a793c9", "#d9dcd6"
INK, NOTE = "#22262b", "#1f5fa8"


def tris(shape):
    v, t = shape.tessellate(0.3, 0.4)
    return np.array([p.toTuple() for p in v])[np.array(t)]


def paint(ax, items, across, up, toward):
    """Flat shaded triangles, far ones first. across, up and toward are unit vectors."""
    P, col, far = [], [], []
    for t, color in items:
        n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
        n /= np.linalg.norm(n, axis=1)[:, None] + 1e-12
        face = n @ toward
        keep = face > 1e-3
        t, n, face = t[keep], n[keep], face[keep]
        shade = np.clip(0.62 + 0.38 * face + 0.12 * (n @ up), 0, 1.0)[:, None]
        flat = np.stack([t @ across, t @ up], -1)
        e, g = flat[:, 1] - flat[:, 0], flat[:, 2] - flat[:, 0]
        seen = abs(e[:, 0] * g[:, 1] - e[:, 1] * g[:, 0]) > 0.06  # smaller than a tenth of a pixel
        flat, t, shade = flat[seen], t[seen], shade[seen]
        P.append(flat), far.append((t @ toward).mean(1))
        col.append(np.c_[np.array(matplotlib.colors.to_rgb(color)) * shade, np.ones(len(t))])
    P, col, order = np.concatenate(P), np.concatenate(col), np.argsort(np.concatenate(far))
    ax.add_collection(PolyCollection(P[order], facecolors=col[order], edgecolors=col[order], linewidths=0.25))
    ax.set_aspect("equal"), ax.axis("off")


def fine(t, size=9.0):
    """Split large triangles, so near and far ones sort correctly."""
    from trimesh.remesh import subdivide_to_size
    v, q = subdivide_to_size(t.reshape(-1, 3), np.arange(3 * len(t)).reshape(-1, 3), size, max_iter=12)
    return v[q]


def dim(ax, p, q, text, off=(0, 0), color=NOTE, size=8.5):
    ax.annotate("", p, q, arrowprops=dict(arrowstyle="<->", color=color, lw=1, shrinkA=0, shrinkB=0))
    ax.text((p[0] + q[0]) / 2 + off[0], (p[1] + q[1]) / 2 + off[1], text, color=color, fontsize=size, ha="center", va="center",
            bbox=dict(fc="white", ec="none", pad=1.2, alpha=0.9))


def note(ax, text, at, to, ha="center"):
    ax.annotate(text, to, at, fontsize=8.5, color=INK, ha=ha, va="center", arrowprops=dict(arrowstyle="-", color=INK, lw=0.7), bbox=dict(fc="white", ec="none", pad=1.5))


def hand(pose="rest"):
    from hardware.frames import Kinematics
    from hardware.grip.kit import assembly as kit
    T = kit.transforms(Kinematics(), kit.POSES[pose], False)
    return [(m.triangles @ T[k][:3, :3].T + T[k][:3, 3]) for g, k, m in kit.make().values() if g not in kit.FLEXIBLE]


def plan():
    wood, printed, rack = f.wood(), c.printed(), f.rack_solids()
    items = [(tris(s), BLOCK if n in f.BLOCKS else DECK if n == "deck" else WOOD) for n, s in wood.items()]
    items += [(tris(s), PRINT if n.startswith(("comb", "upright", "wrist")) else "#c9ccd1") for n, s in printed.items()]
    items += [(tris(s), UNIT if n.startswith("equalizer") else "#dcc49a" if n == "sled" else RACK) for n, s in rack.items()]
    items += [(t, HAND) for t in hand()]
    X, Y, Z = np.eye(3)
    fig, (a, d) = plt.subplots(2, 1, figsize=(13, 9.2), height_ratios=[1.95, 1], dpi=130)
    paint(a, items, Y, -X, Z)
    paint(d, items, Y, Z, X)
    lines = [f.path(n, 2.0) for n in f.C["lines"]]
    a.add_collection(LineCollection([np.c_[q[:, 1], -q[:, 0]] for q in lines], colors="#1c7fb5", linewidths=1.3))
    d.add_collection(LineCollection([np.c_[q[:, 1], q[:, 2]] for q in lines], colors="#1c7fb5", linewidths=1.0))
    x0, x1, y0, y1, _ = f.BOARDS["base"]
    for n, (x, y, w, l, *_) in f.BLOCKS.items():
        a.add_patch(plt.Rectangle((y - l / 2, -x - w / 2), l, w, fill=False, ec="#6b3f12", lw=1.1, ls="--"))
        a.text(y, -x, n[0], fontsize=10, weight="bold", color="#6b3f12", ha="center", va="center")
    s = f.BOARDS["sole"]
    a.add_patch(plt.Rectangle((s[2], -s[1]), s[3] - s[2], s[1] - s[0], fill=False, ec="#6b3f12", lw=0.9, ls=":"))
    dim(a, (y0, -x1 - 28), (y1, -x1 - 28), f"base {y1 - y0:.1f}")
    dim(a, (y0 - 26, -x1), (y0 - 26, -x0), f"{x1 - x0:.0f}", (0, 0))
    e, r = f.face_y("index_flex"), f.face_y("thumb_side")
    dim(a, (e, -x1 - 56), (0, -x1 - 56), f"equalizer face to wrist {-e:.0f}   (rack ports {-r:.1f})")
    dim(a, (s[2], 112), (s[3], 112), f"sole {s[3] - s[2]:.0f} x {s[1] - s[0]:.0f}")
    note(a, "deck 270 x 139.6\nunder the combs", (-250, 232), (-205, 128))
    note(a, "clamp here, both A blocks\non one side", (-560, 232), (f.CLAMPS[1][1], 179))
    note(a, "same", (-740, 232), (f.CLAMPS[0][1], 179))
    note(a, "stand on the sole", (110, -150), (40, -56))
    a.set_xlim(y0 - 45, 215), a.set_ylim(-275, 250)
    a.set_title("From above. Thumb side at the top, dashed: blocks", fontsize=10, loc="left", color=INK)
    z = f.DESK
    d.plot([y0 - 45, 215], [z, z], color=INK, lw=1.4)
    dim(d, (y0 - 14, z), (y0 - 14, f.BASE_TOP - f.BOARD), "A 71", (-20, 0))
    dim(d, (-120, f.STAND_FLOOR), (-120, f.BASE_TOP - f.BOARD), "B 59")
    dim(d, (-232, f.BASE_TOP), (-232, f.DECK_TOP - f.BOARD), "C 39.3", (-20, 0))
    dim(d, (205, z), (205, 0), "143")
    d.plot([-30, 210], [0, 0], color=NOTE, lw=0.7, ls="--")
    d.text(192, 9, "hand axis", fontsize=8.5, color=NOTE, ha="right")
    d.text(-600, z - 12, "desk", fontsize=8.5, color=INK)
    d.set_xlim(y0 - 45, 215), d.set_ylim(z - 18, 30)
    d.set_title("From the little finger side", fontsize=10, loc="left", color=INK)
    fig.tight_layout()
    fig.savefig(f.HERE / "plan.png"), plt.close(fig)


def gravity():
    W = static.world()
    items = [(fine(tris(s)), {"bottle": "#8cc8ea", "sole": WOOD, "shelf": DECK, "base": "#c9ccd1", "upright": PRINT}.get(n, BLOCK)) for n, s in static.solids().items()]
    items += [(fine(tris(static.placed(s, 90))), "#c9ccd1") for s in (f.b.adapter(), f.b.cap(), f.b.turned(f.b.cap(), 180))]
    items += [(t @ W[:3, :3].T + W[:3, 3], HAND) for t in hand("bottle")]
    X, Y, Z = np.eye(3)
    fig, (a, d) = plt.subplots(1, 2, figsize=(12, 6.2), dpi=130)
    paint(a, items, Y, Z, X)
    v = np.array([0.62, 0.62, 0.48])
    v /= np.linalg.norm(v)
    across = np.cross(Z, v) / np.linalg.norm(np.cross(Z, v))
    paint(d, items, across, np.cross(v, across), v)
    q = static.summary()
    a.plot([-40, 330], [0, 0], color=INK, lw=1.4)
    dim(a, (262, 0), (262, static.shelf_top() - 12), f"leg {q['leg_height_mm']:.0f}", (22, 0))
    dim(a, (0, -12), (250, -12), "wedge 250")
    a.annotate("", (300, 190), (300, 260), arrowprops=dict(arrowstyle="-|>", color="#b3261e", lw=2))
    a.text(300, 268, "gravity", color="#b3261e", fontsize=9, ha="center")
    a.text(20, 40, f"{q['finger_end_up_deg']:.1f}°", color=NOTE, fontsize=10)
    a.set_xlim(-40, 335), a.set_ylim(-25, 340), d.autoscale_view()
    a.set_title("Side view: bottle upright, 3 mm above a fixed shelf", fontsize=10, loc="left", color=INK)
    d.set_title("Separate fixture. No rack, no motors", fontsize=10, loc="left", color=INK)
    fig.tight_layout()
    fig.savefig(f.HERE / "gravity.png"), plt.close(fig)


if __name__ == "__main__":
    for name in sys.argv[1:] or ("plan", "gravity"):
        {"plan": plan, "gravity": gravity}[name]()
