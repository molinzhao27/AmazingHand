"""Pictures for the README, straight from the CAD.   From cad/personal:  python -m hardware.relief.render"""

import sys

import cadquery as cq
from PIL import Image

from ..layout import paths as P
from ..release import release as r
from . import relief as g

sys.path.insert(0, str(r.HERE))                  # release/render.py imports its neighbour by plain name
import render as R  # noqa: E402

R.COLORS |= {"shelf": (222, 214, 200), "bar": (190, 194, 200), "comb": (226, 122, 52), "rail": (70, 110, 160), "shoe": (120, 165, 215), "bridge": (200, 30, 45)}


def scene(s, tab):
    """Everything with the bar at s. tab(lane number) gives the butt faces (hand, drive)."""
    out = [(g.supports()["shelf"], "shelf")]
    for i, x in enumerate(g.LANES.values()):
        hand, drive = tab(i)
        for n, p in g.coupler(hand, drive).items():
            if n in ("base", "lid", "hand_body", "drive_body") or "m3" in n:
                out.append((p.translate(cq.Vector(x, g.Y0, 0)), R.kind(n)))
    for n, p in {**g.fixed(), **g.moving(s)}.items():
        out.append((p, next((k for k in ("comb", "rail", "shoe") if n.startswith(k)), "bar" if n == "bar" else "steel")))
    return out


def section(s, hand, drive):
    x0 = P.x[7]                                  # one lane, cut on its line
    keep = r.box(x0 - 13, x0, 180, 345, -10, 60)
    out = []
    for n, p in g.coupler(hand, drive).items():
        if "m3" in n or "nut_" in n or "m2" in n:
            continue
        p = p.translate(cq.Vector(x0, g.Y0, 0))
        out.append((p if R.kind(n) in ("steel", "magnet") else p.intersect(keep), R.kind(n)))
    out.append((r.box(x0 - 2, x0 + 0.05, g.Y0 + g.STOP[0], g.Y0 + g.STOP[1], r.BASE_TOP, r.TOTAL_H), "bridge"))
    for n in ("bar", "comb_right"):
        out.append((g.moving(s)[n].intersect(keep), n.split("_")[0]))
    return out


def main():
    pulled = (0, 4, 9, 14, 6, 3, 8, 12, 2, 5)
    view = ((0.55, -0.75, 0.8), (0, 0, 1), (0, 262, 12), 146, (1700, 900))
    end, stop = r.Y_OUT - g.SHORT, g.STOP_JOINT
    bar_y, side = g.BAR_Y, g.PILLAR_X
    a = R.picture(scene(0, lambda i: (r.Y_REST - pulled[i],) * 2), *view, [
        ("one bar behind all ten tabs", (0, bar_y, 38), (-60, -170)), ("squeeze this post\nand the bar together", (side, 323, 45), (60, -150)),
        ("rail on the existing\npillar screws", (side + 6, 186, 4), (-230, 10))])
    b = R.picture(scene(g.STROKE, lambda i: (end, stop - 3 * (i % 3))), *view, [
        ("latch has sprung up\nbehind the shoe", (side + 3, g.TOOTH, 30), (60, 150)), ("tabs held at the hand end", (0, bar_y + g.STROKE, 38), (-60, -140))])
    x0 = P.x[7]
    flat = ((1, 0, 0), (0, 0, 1), (x0, 262, 17), 27, (1700, 560))
    c = R.picture(section(0, r.Y_REST, r.Y_REST), *flat, [
        ("blade, parked", (x0, g.PARK - 2, 26), (-120, -120)), ("tab", (x0, g.Y0 + r.tab_y(0), 27), (120, -110)),
        ("new bridge in the lid", (x0, g.Y0 + 56, 20.5), (-330, -60)), ("drive half", (x0, g.Y0 + 52, 6), (-250, 120))])
    d = R.picture(section(g.STROKE, end - g.LATCH_PLAY, stop), *flat, [
        ("drive half stopped\nby the bridge", (x0, g.Y0 + 54, 20.5), (-200, -120)),
        (f"{end - g.LATCH_PLAY - stop:.1f} mm gap, held open", (x0, g.Y0 + stop + 1.4, 12), (-60, 190)),
        ("hand half held\nby the blade", (x0, g.PARK + g.STROKE, 26), (150, -110))])
    R.title(a, "Parked: every tab can move freely"), R.title(b, "Latched")
    R.title(c, "Parked, section through one lane"), R.title(d, "Latched, worst case: servo line completely slack")
    out = Image.new("RGB", (1700, 2 * 900 + 2 * 560), "white")
    y = 0
    for im in (a, b, c, d):
        out.paste(im, (0, y))
        y += im.height
    out.save(g.HERE / "preview.png")


if __name__ == "__main__":
    main()
