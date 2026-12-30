"""python preview.py      # about 10 s. Sections through the real CAD, written to preview.png"""
import twocores  # noqa: F401  isort: skip
import json

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import trimesh as tm
from matplotlib.collections import LineCollection
from scipy.spatial import ConvexHull

from cuff import heel
from geometry import CACHE, HERE, KIN, MANIFEST, NAMES, in_link, link, part

FOAM, PART, STEEL, FILM, INK = "#cfe3f5", "#2c6d6d", "#c0143c", "#111111", "#444444"
R, FIL = json.loads((HERE / "report.json").read_text()), json.loads((HERE / "changes.json").read_text())


def lines(m, y):
    return tm.intersections.mesh_plane(m, [0, 1, 0], [0, y, 0])[:, :, [0, 2]]


def film(ax, meshes, y, **k):
    p = np.concatenate([lines(m, y).reshape(-1, 2) for m in meshes])
    v = p[ConvexHull(p).vertices]
    ax.plot(*np.r_[v, v[:1]].T, c=FILM, **{"lw": 1.6, **k})


def section(ax, y, hard, soft, title, meshes_for_film):
    for m in soft:
        for q in m.section([0, 1, 0], [0, y, 0]).discrete:
            ax.fill(q[:, 0], q[:, 2], fc=FOAM, ec="#5b87ad", lw=1)
    for m, c in hard:
        if m.bounds[0, 1] < y < m.bounds[1, 1]:
            ax.add_collection(LineCollection(lines(m, y), colors=c, lw=1.3))
    film(ax, meshes_for_film, y)
    ax.set_title(title, fontsize=10)
    ax.set(aspect="equal", xlabel="mm")
    ax.margins(0.12)
    ax.autoscale_view()


def main():
    fig, ax = plt.subplots(1, 4, figsize=(17, 4.4), width_ratios=[1, 1.1, 1.5, 1.7])
    f = {n: in_link(tm.load_mesh(HERE / r["stl"]), r["bone"]) for n, r in FIL.items()}
    core = link(1)
    section(ax[0], 25.0, [(core, PART)], [f["wrap_index"]], "Index shaft, wrap open at the screw", [core, f["wrap_index"]])
    Z = KIN.neutral_inv[13]
    names = [n for n, p in MANIFEST["parts"].items() if p["bone"] == 13]
    ms = [part(n).copy().apply_transform(Z) for n in names]
    section(ax[1], 38.0, [(m, STEEL if "bolt" in n or "nut" in n else PART) for n, m in zip(names, ms)], [f["patch_nuts"]],
            "Thumb base, nuts sunk in the patch", [*ms, f["patch_nuts"]])
    with np.load(CACHE / "skin_rest.npz") as z:
        skin = tm.Trimesh(z["v"], z["f"], process=False)
    s = lines(skin.copy().apply_transform(Z), 38.0)
    s = s[np.all(np.abs(s.reshape(-1, 4)) < 17, axis=1)]
    ax[1].add_collection(LineCollection(s, colors="#aaaaaa", lw=1))
    a = ax[2]
    c = np.array(heel().exterior.coords)
    a.plot(*c.T, c=FILM, lw=3)
    a.fill(*c.T, fc="#f3f3f3")
    for x, z in ports():
        a.add_patch(plt.Circle((x, z), 1.3, fc="white", ec=STEEL, lw=1.4))
    a.set_title("Wrist from behind: band outside, lines inside", fontsize=10)
    a.set(aspect="equal", xlabel="mm", ylim=(-20, 20))
    a = ax[3]
    g = R["sizes"][R["suggested_size"]]["glove"]
    for i, n in enumerate(NAMES):
        lo, hi = R["measure_on_glove"][n]["flat_width_mid_finger"]
        a.plot([lo, hi], [i, i], lw=9, c=FOAM, solid_capstyle="butt")
        bare = R["digit_girth_bare"][n]["proximal"]["mid"] / 2
        a.plot(bare, i, "|", c=PART, ms=16, mew=2.4)
        a.plot(g["finger_flat_width_mid"][n], i, "o", c=INK, ms=6)
    a.set(yticks=range(5), yticklabels=NAMES, xlabel="flat width at mid finger, mm", ylim=(6.4, -0.6))
    a.set_title("What to look for in the glove", fontsize=10)
    a.plot([], [], lw=9, c=FOAM, label="fits")
    a.plot([], [], "|", c=PART, ms=12, mew=2.4, label="bare shaft, half its girth")
    a.plot([], [], "o", c=INK, label=f"size {R['suggested_size']}, estimated")
    a.legend(fontsize=8, loc="lower center", ncol=3, frameon=False)
    for a in ax:
        a.spines[["top", "right"]].set_visible(False)
    fig.tight_layout()
    fig.savefig(HERE / "preview.png", dpi=95, metadata={"Software": None})


def ports():
    return MANIFEST["wrist_ports_xz_mm"].values()


if __name__ == "__main__":
    main()
