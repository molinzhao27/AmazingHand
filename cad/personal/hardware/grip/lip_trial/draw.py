"""preview.png: the slot wall as sliced, and the hand test.   python -m hardware.grip.lip_trial.draw   (about 15 s, after study.py)"""

import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle

from hardware.assist.geometry import Assist

from . import build, versions

SHOW = (("as_is", 1.80, "As it is: two passes\nthat overlap by half"), ("thin_wall_on", 1.48, "Thin-wall detection on:\nholes in the wall"),
        ("add_0.20", 2.12, "Wall 0.2 mm thicker:\nthe two beads part"))


def one(name, mesh, root):
    return versions.cut(next(v for v in versions.VERSIONS if v.name == name), mesh, Path(root))[0]


def rings(shape):
    for g in getattr(shape, "geoms", [shape]):
        if g.geom_type == "Polygon":
            yield np.array(g.exterior.coords), [np.array(r.coords) for r in g.interiors]


def main():
    a = Assist()
    meshes = {v.name: build.version(a, v.add) for v in versions.VERSIONS if v.name in [s[0] for s in SHOW]}
    with tempfile.TemporaryDirectory(prefix="lip_draw_") as tmp, ProcessPoolExecutor(3) as pool:
        parts = [j.result() for j in [pool.submit(one, n, meshes[n], tmp) for n, *_ in SHOW]]
    fig, ax = plt.subplots(1, 4, figsize=(14, 4.6), width_ratios=(1, 1, 1, 1.15))
    for x, part, (_, z, title) in zip(ax, parts, SHOW):
        span = min(part.layers, key=lambda s: abs(s[1] - z))
        for ring, holes in rings(part.want[span]):
            x.fill(*ring.T, fc="#e4e4e4", ec="none")
            for h in holes:
                x.fill(*h.T, fc="white", ec="none")
        for kind, w, line, *_ in part.layers[span]:
            for ring, _ in rings(line.buffer(w / 2)):
                x.fill(*ring.T, fc="#c8641e" if "wall" in kind else "#5a7d9a", alpha=0.35, ec="none")
            x.plot(*line.xy, color="#5b2a08", lw=0.7)
        for ring, holes in rings(part.want[span]):
            for r in (ring, *holes):
                x.plot(*r.T, color="black", lw=0.9)
        x.set(xlim=(-3.4, 0.9), ylim=(3.4, 8.2), aspect="equal", xticks=[], yticks=[])
        x.set_title(title, fontsize=10)
        x.text(-2.17, 5.6, "slot", ha="center", fontsize=9)
        x.text(0, 5.6, "main\nline", ha="center", fontsize=9)
    x = ax[3]
    t = np.radians(30)
    R = np.array([[np.cos(t), -np.sin(t)], [np.sin(t), np.cos(t)]])
    put = lambda p: np.asarray(p, float) @ R.T
    x.add_patch(Polygon(put([(-3.3, 0), (3.3, 0), (3.3, 9), (-3.3, 9)]), fc="#d98a4e", ec="black"))
    for s in (-1, 1):
        x.add_patch(Polygon(put([(s * 3.3, 5.6), (s * 6.3, 5.6), (s * 6.3, 10.5), (s * 3.3, 10.5)]), fc="#cdb58c", ec="black"))
    lip = put([(-2, 0.2)])[0]
    x.plot([lip[0], lip[0]], [lip[1], -10], color="black", lw=1.4)
    x.add_patch(Rectangle((lip[0] - 2, -15), 4, 5, fc="#9ec3dc", ec="black"))
    x.add_patch(Rectangle((lip[0] - 4.5, -17.4), 9, 1.4, fc="#bbbbbb", ec="black"))
    for at, s in (((6.4, 3.0), "sample, tail up,\nbed face down"), ((3.6, 12.6), "clamp on the last 10 mm"), ((1.5, -6), "same braid\nand knot"), ((1.5, -13), "weighed bottle"), ((4, -17.2), "10 mm above a tray")):
        x.text(*at, s, fontsize=9, va="center")
    x.set(xlim=(-12, 17), ylim=(-18.5, 14.5), aspect="equal", xticks=[], yticks=[])
    x.set_title("Hand test, 30° tilt. Not to scale", fontsize=10)
    fig.tight_layout()
    fig.savefig(build.HERE / "preview.png", dpi=110)


if __name__ == "__main__":
    main()
