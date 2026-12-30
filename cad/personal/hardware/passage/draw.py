"""Cuts through the sliced index as the check sees it. Writes preview.png, about 25 s.

From cad/personal:  python -m hardware.passage.draw [--plates FOLDER]
"""

import argparse
import tempfile
from pathlib import Path

import matplotlib
import numpy as np
from shapely import LineString

from hardware.passage import check, toolpath as tp
from hardware.printing import kobra
from rig import apply

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

CUTS = (("index proximal bend line, straight", "finger link: bend line"), ("index proximal return tunnel", "finger link: return cord"),
        ("index base bend line, straight", "index base: bend line"), ("index base side line", "index base: side line"),
        ("index base return cord", "index base: knuckle cord"))
PLASTIC, DRAWN, HELD = "#e2a36f", "#1f2d3a", "#1b7f79"


def bars(ax, slabs, start, along, span):
    """Every layer's plastic on one upright cut."""
    line = LineString([start - span * along, start + span * along])
    for a, b, area in slabs:
        cut = area.intersection(line)
        for g in getattr(cut, "geoms", [cut]):
            if g.geom_type == "LineString" and not g.is_empty:
                u = sorted((np.array(c) - start) @ along for c in g.coords)
                ax.add_patch(plt.Rectangle((u[0], a), u[-1] - u[0], b - a, fc=PLASTIC, ec="white", lw=0.6))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--plates", type=Path, default=kobra.PLATES)
    saved = ap.parse_args().plates
    every, manifest = check.passages()
    find = {q.name: q for q in every}
    with tempfile.TemporaryDirectory(prefix="passage_") as tmp:
        sliced = {n: check.one_plate(n, Path(tmp), saved) for n in ("links", "carriers")}

    def on_plate(name):
        q = find[name]
        plate, meshes, _ = sliced[q.plate]
        info = manifest["parts"][q.part]
        stl = check.PERSONAL / info["stl"]
        shift = check.on_bed(meshes[stl.stem], stl)
        place = lambda p: apply(np.linalg.inv(np.array(info["print_to_hand"])), p) + shift
        path = place(q.path)
        near = plate.near((path.min(0) - 1.5, path.max(0) + 1.5))
        return q, path, {k: place(p) for k, p in q.floor.items()}, tp.plastic(near)

    fig, axes = plt.subplots(2, 3, figsize=(12, 7.6))
    circle = lambda ax, z, d, **k: ax.add_patch(plt.Circle((0, z), d / 2, **k))
    for ax, (name, title) in zip(axes.flat, CUTS):
        q, path, _, slabs = on_plate(name)
        mid, t = path.mean(0), (path[-1] - path[0])[:2]
        side = np.array([-t[1], t[0]]) / np.linalg.norm(t)
        bars(ax, slabs, mid[:2], side, 2.6)
        circle(ax, mid[2], q.bore, fc="none", ec=DRAWN, lw=1.4)
        circle(ax, mid[2] - q.bore / 2 + q.holds / 2 + 0.05, q.holds, fc=HELD, ec="none")
        ax.set(xlim=(-2.2, 2.2), ylim=(mid[2] - 1.7, mid[2] + 1.7), title=f"{title}, {q.holds} in {q.bore}")
    q, path, marks, slabs = on_plate("index middle bend line, over both lips")
    ax, start = axes.flat[5], marks["tongue"]
    bars(ax, slabs, start[:2], np.array([0.0, 1.0]), 6)
    ax.plot(path[:, 1] - start[1], path[:, 2], color=HELD, lw=1.4)
    ax.set(xlim=(-3, 1.4), ylim=(start[2] - 1.9, start[2] + 1.5), title="finger link: rounded mouth, side cut")
    for ax in axes.flat:
        ax.set_aspect("equal")
        ax.set_xlabel("mm")
        ax.spines[["top", "right"]].set_visible(False)
    axes[0, 0].set_ylabel("height on the bed, mm")
    axes[1, 0].set_ylabel("height on the bed, mm")
    fig.suptitle("Sliced beads, not a photo. Orange: plastic per 0.16 mm layer. Black: drawn bore. Green: line or cord.", fontsize=11)
    fig.tight_layout()
    fig.savefig(Path(__file__).with_name("preview.png"), dpi=110)


if __name__ == "__main__":
    main()
