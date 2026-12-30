"""preview.png and the 1:1 paper sheets gauges.pdf. No window is opened."""

import importlib.util
import sys

import catch as c
import numpy as np

spec = importlib.util.spec_from_file_location("bench_draw", c.HERE.parent / "bench_fit/draw.py")
d = importlib.util.module_from_spec(spec)
spec.loader.exec_module(d)
plt = d.plt
from matplotlib.backends.backend_pdf import PdfPages  # noqa: E402

COLOR = {"bottle": "#8cc8ea", "plate": "#2b7a4b", "ladder": "#e8894a", "shelf": d.DECK}
GATE = "#d9a05b"


def preview():
    parts = c.solids(raised=False) | {"bottle": c.bottle(raised=True)}
    color = lambda n: GATE if n == "collar" else COLOR.get(n, d.BLOCK if n.startswith(("leg", "fence", "cleat", "front", "strip")) else d.WOOD)  # noqa: E731
    mine = [(d.fine(d.tris(q)), color(n)) for n, q in parts.items()]
    rig = [(d.fine(d.tris(q)), "#c9ccd1") for n, q in c.s.solids().items() if n not in ("bottle", "shelf", "leg_left", "leg_right")]
    W = c.s.world()
    hand = [(t @ W[:3, :3].T + W[:3, 3], d.HAND) for t in d.hand("bottle")]
    X, Y, Z = np.eye(3)
    fig = plt.figure(figsize=(13, 9.5), dpi=120)
    a, b, e = fig.add_axes([0, 0.03, 0.5, 0.92]), fig.add_axes([0.5, 0.48, 0.5, 0.47]), fig.add_axes([0.52, 0.03, 0.46, 0.4])
    v = np.array([-0.5, 0.74, 0.45])
    v /= np.linalg.norm(v)
    across = np.cross(Z, v) / np.linalg.norm(np.cross(Z, v))
    d.paint(a, mine + rig + hand, across, np.cross(v, across), v)
    a.autoscale_view(), a.set_title("From the finger side. The collar lifts off to load", fontsize=10, loc="left")
    d.paint(b, mine + rig + hand, -X, Z, Y)
    b.plot([-190, 190], [0, 0], color=d.INK, lw=1.2)
    d.dim(b, (-168, 0), (-168, c.SHELF_Z), f"{c.SHELF_Z:.1f}", (-14, 0))
    d.dim(b, (182, 0), (182, c.collar_z()), f"{c.collar_z():.0f} for a\n{c.BOTTLE_H:.0f} mm\nbottle", (22, 0))
    b.set_xlim(-200, 228), b.set_ylim(-12, 375), b.set_title("From the front", fontsize=10, loc="left")
    near = {n: q for n, q in parts.items() if n in ("bottle", "plate", "ladder", "shelf", "fence_rear", "front_stop", "fence_front")}
    cut = c.f.box(c.AXIS[0] - 36.5, 200, 0, 400, 0, 400)
    d.paint(e, [(d.fine(d.tris(q.intersect(cut)), 4), color(n)) for n, q in near.items()], -Y, Z, -X)
    y, z = c.AXIS[1], c.DOWN_Z
    d.note(e, "3.0 mm real gap", (-y - 62, z + 33), (-y - 26, z + 2))
    d.note(e, "stepped cards, pulled out", (-y - 60, c.SHELF_Z - 20), (-y - 58, c.SHELF_Z + 2))
    d.note(e, "plate, landed on four pucks", (-y + 45, c.SHELF_Z - 20), (-y + 30, z - 5))
    e.set_xlim(-y - 105, -y + 85), e.set_ylim(c.SHELF_Z - 28, z + 40), e.set_title("Cut through the plate after lowering, operator on the left", fontsize=10, loc="left")
    fig.savefig(c.HERE / "preview.png"), plt.close(fig)


def sheet(pdf, title, draw):
    """Letter page in millimetres."""
    fig = plt.figure(figsize=(8.5, 11))
    a = fig.add_axes([0, 0, 1, 1])
    a.set_xlim(0, 215.9), a.set_ylim(0, 279.4), a.axis("off")
    a.text(15, 267, title, fontsize=13, weight="bold"), a.text(15, 261, "Print at 100 %. The bar must measure 100 mm.", fontsize=9)
    a.plot([15, 115], [256, 256], "k", lw=1.2), [a.plot([x, x], [254, 258], "k", lw=1) for x in (15, 65, 115)]
    draw(a), pdf.savefig(fig), plt.close(fig)


def rect(a, x, y, w, h, text="", size=7, **k):
    a.add_patch(plt.Rectangle((x, y), w, h, **({"fill": False, "ec": "k", "lw": 0.7} | k)))
    a.text(x + w / 2, y + h / 2, text, fontsize=size, ha="center", va="center")


def stair(a):
    """Widths 2 to 24 mm, 8 mm each, glued to stiff card."""
    x0, y0 = 25, 52
    edge = [(x0, y0)]
    for i, w in enumerate(range(24, 1, -1)):
        edge += [(x0 + w, y0 + 8 * i), (x0 + w, y0 + 8 * (i + 1))]
        a.text(x0 + w + 1.5, y0 + 8 * i + 4, str(w), fontsize=8, va="center")
    edge += [(x0, y0 + 8 * 23)]
    a.add_patch(plt.Polygon(edge, fill=False, ec="k", lw=0.7))
    a.text(62, 222, "Stair gauge. Glue to stiff card and cut out. Copy the numbers onto it.\nLay it flat and slide the narrow end in between bottle and guard,\n"
           "straight edge along the wood. Read the widest step\nthat reaches the narrowest place.", fontsize=9, va="top")
    rect(a, 70, 100, 90, 90, "Paper under the bottle\ncut this shape from baking paper", 8)
    rect(a, 160, 130, 40, 30, "tab, to the front", 8)
    a.text(70, 90, "Go card: five index cards glued, 80 x 150 mm, 1.5 mm thick.\nThickness cards: single index cards, 0.3 mm each.\nMeasure yours with a caliper.", fontsize=9, va="top")


def cards(a):
    h, x0, y0 = c.plate_half(), 50, 78
    low = -h - c.TRAVEL
    at = lambda y: y0 + y - low  # noqa: E731
    rect(a, x0, at(low), 2 * h, 95 - low)
    rect(a, x0 + h - 22, at(7), 44, 55, "cut out", 8)
    for x, y in c.pucks():
        for n in range(c.CARDS):
            p, q = c.cards(y, n)
            rect(a, x0 + h + x - 5, at(p), 10, q - p, lw=0.35)
    a.text(x0 + 2 * h + 5, at(82), "front tab", fontsize=9), a.text(x0 + 2 * h + 5, at(low) + 2, "rear", fontsize=9)
    a.text(15, 66, "Glue ten 10 mm wide strips on each of the four marked places. Longest strip first, front edges flush, each next one\n"
           "2.5 mm shorter at the rear. From the bottom they are " + ", ".join(f"{q - p:g}" for p, q in (c.cards(0, n) for n in range(c.CARDS))) + " mm long.\n"
           "Press flat under a book. Ten strips must add 3.0 mm to the sheet, within 0.1 mm. Change a strip until they do.", fontsize=8.5, va="top")
    a.text(15, 42, "Pushed home, the rear edge of the sheet lies flush with the rear edge of the shelf. Mark the tab at the front edge\n"
           "of the shelf. Make a second mark 34 mm nearer to the hand: pull until it shows.", fontsize=8.5, va="top")


def hole(a):
    x0, y0 = 108, 130
    a.add_patch(plt.Circle((x0, y0), c.HOLE, fill=False, ec="k", lw=0.8))
    for y, name in ((64, "front edge"), (-50, "rear edge")):
        a.plot([x0 - 90, x0 + 90], [y0 + y] * 2, "k", lw=0.8), a.text(x0 - 90, y0 + y + (3 if y > 0 else -6), name, fontsize=9)
    a.plot([x0 - 80, x0 + 80], [y0, y0], "k", lw=0.3), a.plot([x0, x0], [y0 - 55, y0 + 70], "k", lw=0.3)
    rect(a, x0 - c.HOLE - 20, y0 - 40, 20, 80, "strip", 8, ls="--"), rect(a, x0 - c.HOLE, y0 + c.HOLE, 60, 20, "strip", 8, ls="--")
    a.text(15, 62, f"Collar hole, {2 * c.HOLE:.0f} mm, seen from above. A 2 1/2 inch hole saw is close enough. The vertical line goes {c.AXIS[0] - c.SHELF[0]:.1f} mm\n"
           "from the end on your right, standing on the finger side. Glue the two 6 mm strips on top: they are the straight edges\n"
           "for the stair gauge. Set the real place with the bottle standing in the closed hand: 17 mm to the cap all round.", fontsize=8.5, va="top")


def gauges():
    with PdfPages(c.HERE / "gauges.pdf", metadata={"CreationDate": None}) as pdf:
        sheet(pdf, "1  Stair gauge and paper", stair), sheet(pdf, "2  Card ladder", cards), sheet(pdf, "3  Collar hole", hole)


if __name__ == "__main__":
    for name in sys.argv[1:] or ("preview", "gauges"):
        {"preview": preview, "gauges": gauges}[name]()
