"""Draw sheet.pdf: setup, weights and six 1:1 marking strips. Fits Letter and A4. Also writes readings_template.csv."""

import csv

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

import rail  # noqa: E402

W, H, MM = 200.0, 262.0, 1 / 25.4


def strip(ax, x, y, name, face):
    ax.text(x, y + 2, f"{name}, face {face}", fontsize=8, weight="bold", va="bottom")
    ax.plot([x, x, x + 56, x + 56, x], [y, y - 45, y - 45, y, y], "k", lw=0.5)
    for i in range(1, 45):
        ax.plot([x + (4 if i % 5 else 2 if i % 10 else 0), x + 56], [y - i] * 2, "k" if i % 10 == 0 else "0.45", lw=0.4 if i % 10 == 0 else 0.2)
        if i % 10 == 0:
            ax.text(x - 0.8, y - i, i, fontsize=6, ha="right", va="center")
    mid = x + 28
    for label, u in (("B", mid), ("A", mid - rail.SIDE if face == 1 else mid + rail.SIDE)):
        ax.plot([u, u], [y, y - 45], "0.4", lw=0.3, ls="--")
        ax.text(u, y - 2.6, label, fontsize=7, weight="bold", ha="center", va="center", bbox=dict(fc="w", ec="none", pad=0.6))


def main():
    fig = plt.figure(figsize=(W * MM, H * MM))
    ax = fig.add_axes((0, 0, 1, 1), xlim=(0, W), ylim=(0, H))
    ax.axis("off")
    ax.text(10, 252, "Rail stiffness test", fontsize=14, weight="bold")
    ax.text(10, 242, "Print at 100 % (no fit to page). This bar must\nmeasure 100 mm. If not, print again.", fontsize=8)
    ax.plot([90, 190], [247, 247], "k", lw=1)
    for u in (90, 190):
        ax.plot([u, u], [245, 249], "k", lw=0.6)

    # Side view at 60 %, foot face at x = 40
    q, x0, y0 = 0.6, 40.0, 218.0
    px = lambda v: x0 + q * v
    ax.add_patch(plt.Rectangle((8, y0 - 4.2 - 5), 32, 5, fc="0.85", ec="k", lw=0.6))
    ax.text(10, y0 - 6.7, "table", fontsize=7, va="center")
    ax.add_patch(plt.Rectangle((px(-18), y0 - 4.2), 18 * q, 8.4, fc="#9cc3e6", ec="k", lw=0.6))
    ax.add_patch(plt.Rectangle((x0, y0 - 3), 118 * q, 6, fc="#cfe3f5", ec="k", lw=0.6))
    ax.annotate("", (px(-9), y0 + 4.2), (px(-9), y0 + 11), arrowprops=dict(arrowstyle="-|>", lw=1))
    ax.text(px(-9), y0 + 12, "clamp the foot only", fontsize=7, ha="center")
    ax.plot([px(118), px(230) - 0.6], [y0, y0], color="#b5651d", lw=1.3)
    ax.plot([x0, px(230) - 0.6], [y0 + 1.4, y0 + 1.4], color="#5a3210", lw=0.9, ls=(0, (6, 2)))
    ax.text(px(180), y0 + 3, "A (from the foot, beside the rail)", fontsize=7, ha="center")
    ax.text(px(180), y0 - 4.5, "B (from the rail tip)", fontsize=7, ha="center")
    ax.plot([px(230)] * 2, [y0 - 18, y0 + 14], "k", lw=2)
    ax.text(px(230) + 2, y0 + 8, "this sheet,\non a wall", fontsize=7, va="center")
    ax.plot([px(100)] * 2, [y0, y0 - 10], "k", lw=0.6)
    ax.add_patch(plt.Circle((px(100), y0 - 13), 3, fc="0.6", ec="k", lw=0.6))
    ax.text(px(100) + 5, y0 - 13, "weight", fontsize=7, va="center")
    for v, t, y in ((100, "100 mm to string hole", y0 - 20), (230, "230 mm to paper", y0 - 25)):
        ax.annotate("", (x0, y), (px(v), y), arrowprops=dict(arrowstyle="<->", lw=0.6))
        ax.text(px(v / 2), y + 0.6, t, fontsize=7, ha="center")
    ax.text(10, 184, "Weights include the string and bag.  "
            + "   ".join(f"{k}: {', '.join(map(str, v))} g" for k, v in rail.LOADS_G.items()), fontsize=8, weight="bold")
    ax.text(10, 167, "For each strip: mark both tips empty, then 1 minute after each weight, then empty again. On face 2, leave the largest weight on\n"
            "and mark again at 10 minutes before unloading. Label every dot with its weight. Read millimetres down the strip.\n"
            "Face 2 is the coupon turned over. Strips are drawn as seen from the table. Before each run, slide the sheet until both tips point\n"
            "near the top of the right strip, then tape it and do not move it until the run is finished.", fontsize=7, linespacing=1.4)
    order = [("deep_1", 1), ("deep_2", 1), ("old_1", 1), ("deep_1", 2), ("deep_2", 2), ("old_1", 2)]
    for i, (name, face) in enumerate(order):
        strip(ax, 10 + 63 * (i % 3), 158 - 62 * (i // 3), name, face)
    ax.text(10, 40, "Foot dots: deep_1 one, deep_2 two, old_1 three.   Stop at any crack, whitening, noise, or a foot that shifts.\n"
            "This measures stiffness. It does not set a safe load.", fontsize=8, linespacing=1.5)
    fig.savefig(rail.HERE / "sheet.pdf", metadata={"CreationDate": None})

    with open(rail.HERE / "readings_template.csv", "w", newline="") as f:
        out = csv.writer(f, lineterminator="\n")
        out.writerow(["coupon", "face", "load_g", "minutes", "a_mm", "b_mm"])
        for name in ("deep_1", "deep_2", "old_1"):
            for face in (1, 2):
                loads = rail.LOADS_G[name.split("_")[0]]
                out.writerows([name, face, g, 1, "", ""] for g in (0, *loads))
                if face == 2:
                    out.writerow([name, face, loads[-1], 10, "", ""])
                out.writerow([name, face, 0, 1, "", ""])


if __name__ == "__main__":
    main()
