"""Pictures for the README: preview.png (CAD) and drift.png (results.json). Run after cad.py and study.py."""

import json

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

import cad as K  # noqa: E402
from digits import render as R  # noqa: E402


def picture():
    _, new = K.build()
    q = K.poses()["rest"]
    bits = {k: K.pose(s, q, b) for k, (b, s) in K.hardware().items()}
    cords = {f"flexor{i}": K.tube(p, 0.7) for i, p in enumerate(K.line(q))}
    extra = {**cords, "flexor9": bits["knot"], "elastic": bits["spring"], "pin9": bits["clamp_screw"]}
    solid = {k: K.pose(s, q, K.bone_of(k)) for k, s in new.items()}
    keep = K.box(-30, K.CORD_X, -60, 140, -120, 60)
    cut = {k: s.intersect(keep) for k, s in solid.items() if not k.startswith("pin")}
    mid, scale = (0, 38, -27), 38
    R.render([((0, 0.5, 1, 1), {**solid, **extra}, (1, 0, 0), (0, 0, 1), mid, scale),
              ((0, 0, 1, 0.5), {**cut, **extra}, (1, 0, 0), (0, 0, 1), mid, scale)], K.HERE / "preview.png", (1300, 1400))


def chart():
    r = json.loads((K.HERE / "results.json").read_text())
    names = ["palm_down", "fingers_up", "thumb_up", "thumb_down", "fingers_down", "palm_up"]
    fig, axes = plt.subplots(1, 2, figsize=(10, 3.8), sharey=True, layout="constrained")
    for ax, pose in zip(axes, ("rest", "fist")):
        for off, key, colour, label in ((0.2, "plain", "#b9bec2", "no check cord"), (-0.2, "fitted", "#c0392b", "with check cord")):
            v = [r[key][pose][o]["tip_mm"] for o in names]
            bars = ax.barh([i + off for i in range(6)], v, 0.38, color=colour, label=label)
            ax.bar_label(bars, fmt="%.1f", padding=3, fontsize=8, color="#444")
        ax.set_title(f"Held at the {pose} command", loc="left", fontsize=10)
        ax.set_yticks(range(6), [n.replace("_", " ") for n in names])
        ax.set_xlim(0, 22)
        ax.set_xlabel("index fingertip error, mm (calculated)")
        ax.spines[["top", "right", "left"]].set_visible(False)
        ax.tick_params(left=False)
    axes[1].legend(frameon=False, loc="lower right")
    fig.savefig(K.HERE / "drift.png", dpi=130)


if __name__ == "__main__":
    picture()
    chart()
