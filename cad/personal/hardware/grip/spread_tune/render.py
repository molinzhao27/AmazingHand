"""preview.png: the lane cut open at rest, pulled and with the pin broken, and the two new parts.   python render.py"""

import sys

import link as k
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(k.HERE.parent / "short_lanes"))
import render as old  # noqa: E402

COLOR = dict(link_base=old.GREY, link_lid=old.GREY, line_hood=old.BLUE, hand_shuttle=(.62, .70, .80), fork=old.RED, tongue=old.ORANGE, lead=(.05, .05, .05), cord_loop=(.15, .60, .30))
LINE = (.10, .35, .85)


def scene(open_top=False, **state):
    u, out = k.unit(**state), []
    half = k.box(-60, 0, -100, 200, -20, 60)
    for n, s in u.items():
        if open_top and n == "link_lid":
            continue
        if not open_top and n in ("link_base", "link_lid", "line_hood"):
            s = s.intersect(half)
        if s.solids().vals():
            out.append(old.actor(s, COLOR.get(n, old.STEEL)))
    f, h = u["fork"].val().BoundingBox(), u["hand_shuttle"].val().BoundingBox()
    out += [old.actor(k.ycyl(0, k.AX, *y, 0.4), LINE) for y in ((-75, f.ymin + 4), (h.ymax - 4, 150))]
    return out


def main():
    wide, side = 1800, dict(cam=(300, 0, 0), up=(0, 0, 1))
    look = (0, 68, 9)
    shots = [
        (old.shoot(scene(open_top=True), (130, -30, 200), (0, 68, 8), (-1, 0, 0), (wide, 420), 14), "Lid off, at rest. Drum on the left, hand on the right. Red and orange are new, the rest is the rack's thumb lane"),
        (old.shoot(scene(), look=look, size=(wide, 330), scale=11, **side), "Cut at rest. Green: elastic loop, relaxed. Black: pencil lead"),
        (old.shoot(scene(pull=4, stretch=5.5), look=look, size=(wide, 330), scale=11, **side), "Pulled, about 4.4 N. The loop is 5.5 mm longer, read as the distance between the screw heads"),
        (old.shoot(scene(pull=2, stretch=5, broken=True, back=6), look=look, size=(wide, 330), scale=11, **side), "Lead broken. The hand line is slack and the drum can no longer pull the finger"),
        (old.shoot([old.actor(k.fork(), COLOR["fork"]), old.actor(k.tongue(1.0).translate((16, 0, 0)), COLOR["tongue"]), old.actor(k.tongue(3.1).translate((29, 0, 0)), COLOR["tongue"]),
                    old.actor(k.tongue(5.2).translate((42, 0, 0)), COLOR["tongue"])], (40, -90, 110), (21, 18, 10), (0, 0, 1), (wide, 560), 16), "Fork, and tongues with 1.0, 3.1 and 5.2 mm webs. A wider web breaks the lead later"),
    ]
    font = ImageFont.truetype("/System/Library/Fonts/Helvetica.ttc", 30)
    page, y = Image.new("RGB", (wide, sum(im.height + 46 for im, _ in shots)), "white"), 0
    for im, text in shots:
        ImageDraw.Draw(page).text((24, y + 8), text, fill=(30, 30, 30), font=font)
        page.paste(im, (0, y + 46))
        y += im.height + 46
    page.save(k.HERE / "preview.png")


if __name__ == "__main__":
    main()
