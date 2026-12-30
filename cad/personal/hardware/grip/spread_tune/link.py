"""Soft link for a spread lane: elastic cord loop plus a pencil-lead pin, in the rack's own thumb-lane tray. CadQuery, mm.

    python link.py             # stl/, step/, parts.json, about 15 s

Unit frame as in ../rack: y = 0 at the drive end of the tray, line at x = 0, z = 10.7.
Drum line > fork (new) > lead pin > web (new) > cord loop > rack link_shuttle > hand line.
The pin lies across the pull in slots open at the top. The web is the only part of the tongue that touches it, so the
width of the web sets the break. Tray, lid, hand shuttle, posts and screws are the rack's parts, unchanged.
"""

import json
import sys
from pathlib import Path

import cadquery as cq

import model as m

HERE = Path(__file__).resolve().parent
for p in ("rack", "short_lanes"):
    if str(HERE.parent / p) not in sys.path:
        sys.path.insert(0, str(HERE.parent / p))
import rack as r  # noqa: E402

box, cyl, ycyl, cut, join = r.box, r.cyl, r.ycyl, r.cut, r.join
AX, Q = r.UNIT_H, r.SHUTTLE
Z0, Z1, W = Q["z0"], Q["z1"], Q["w"] / 2

SOLID = 7.8                      # knot end of the fork
WEB_Y = (8.3, 11.3)              # the web behind the pin
PIN_SLOT = 0.9
PIN_Y = WEB_Y[1] + PIN_SLOT / 2
FORK_L = WEB_Y[1] + PIN_SLOT + 3.0
FLOOR = 2.0                      # keeps the cheeks apart and catches lead
TONGUE_W = m.FORK - 0.6
TONGUE_L = 23.0                  # fork frame, front of the tongue
NOSE = 7.0
POST = TONGUE_L - Q["pin"]
PIN_L = 10.0
WEBS = tuple(round(1.0 + 0.35 * k, 2) for k in range(13))  # 1.0 to 5.2
LOOP_L = (16.0, 40.0)            # post to post, just straight
LOOP_SHOWN = 24.0
REST = 3.0                       # hand shuttle to the front wall at rest


def fork():
    """Rack shuttle's knot end, then two cheeks and a floor."""
    s = box(-W, W, 0, FORK_L, Z0, Z1)
    s = cut(s, ycyl(0, AX, -1, 5, r.LINE_BORE / 2 + 0.1), cyl(0, 5.0, AX - 2, 99, 2.2), box(-0.7, 0.7, -1, 5, AX, 99))
    s = s.cut(box(-m.FORK / 2, m.FORK / 2, SOLID, 99, Z0 + FLOOR, 99))
    return s.cut(box(-9, 9, PIN_Y - PIN_SLOT / 2, PIN_Y + PIN_SLOT / 2, AX - m.LEAD_D / 2, 99))


def tongue(web):
    """Fork frame. Web at the drive side of the pin, M2 post for the cord loop in front. One notch on the left per size above 1.0."""
    h = TONGUE_W / 2
    s = box(-h, h, WEB_Y[0], TONGUE_L, Z0 + FLOOR + 0.3, Z1)
    a, b = PIN_Y - PIN_SLOT / 2, PIN_Y + PIN_SLOT / 2
    s = s.cut(box(-9, 9, a, b, AX - m.LEAD_D / 2, 99))
    for x in (-1, 1):
        s = s.cut(box(*sorted((x * web / 2, x * 9)), WEB_Y[0] - 1, b, AX - m.LEAD_D / 2 - 0.5, 99))
    s = cut(s, box(-2.6, 2.6, TONGUE_L - NOSE, TONGUE_L + 1, AX - 1.5, AX + 1.5), cyl(0, POST, AX, 99, 1.05), cyl(0, POST, 0, AX, r.M2_PILOT / 2))
    for k in range(WEBS.index(web)):
        s = s.cut(box(-h - 1, -h + 0.35, 12.7 + 0.75 * k, 13.05 + 0.75 * k, Z1 - 1.2, 99))
    return s


def label(web):
    return f"tongue_{web:.2f}".replace(".", "p")


PARTS = {"fork": (fork, 4), **{label(w): (lambda w=w: tongue(w), 1) for w in WEBS}}


def printed(name):
    s = PARTS[name][0]()
    b = s.val().BoundingBox()
    return s.translate((-b.xmin, -b.ymin, -b.zmin))


def unit(pull=0.0, stretch=0.0, back=0.0, loop=LOOP_SHOWN, web=WEBS[6], broken=False):
    """One lane. pull = hand shuttle back from rest, stretch = loop extension, back = extra retreat of the fork once the pin has broken."""
    import spread as sp
    at = lambda s, y, z=0.0: s.translate((0, y, z))  # noqa: E731
    yh = r.TRAY_IN[1] - REST - pull
    hand_post = yh - Q["l"] + Q["pin"]
    post = hand_post - loop - stretch
    if broken:                                      # the loop has pulled the tongue to the hand shuttle
        post = yh - Q["l"] - 0.2 - Q["pin"]
    yt = post - POST
    yf = (hand_post - loop - stretch - POST) - back
    out = {"link_base": r.link_base(), "link_lid": at(r.link_lid(), r.TRAY[0], 16.2), "line_hood": sp.hood(),
           "hand_shuttle": at(r.shuttle().rotate((0, 0, 0), (0, 0, 1), 180), yh), "fork": at(fork(), yf), "tongue": at(tongue(web), yt)}
    out["post_hand"] = join(cyl(0, hand_post, Z1 - 10, Z1 + 2, 0.8), cyl(0, hand_post, Z1, Z1 + 2, 1.9))
    out["post_tongue"] = join(cyl(0, post, Z1 - 10, Z1 + 2, 0.8), cyl(0, post, Z1, Z1 + 2, 1.9))
    if not broken:
        out["lead"] = cq.Workplane(cq.Solid.makeCylinder(m.LEAD_D / 2, PIN_L, cq.Vector(-PIN_L / 2, yf + PIN_Y, AX), cq.Vector(1, 0, 0)))
        ring = lambda e: r.slot(0, post, 0, hand_post, AX - 1.05, AX + 1.05, 2 * e)  # noqa: E731
        out["cord_loop"] = ring(2.05).cut(ring(1.05))
    return out


def main():
    for d in ("stl", "step"):
        (HERE / d).mkdir(exist_ok=True)
    rows = {}
    for n, (_, qty) in PARTS.items():
        s = printed(n)
        v, b = s.val(), s.val().BoundingBox()
        assert v.isValid() and len(s.solids().vals()) == 1, n
        cq.exporters.export(s, str(HERE / f"stl/{n}.stl"), tolerance=0.02, angularTolerance=0.15)
        rows[n] = dict(quantity=qty, size_mm=[round(q, 2) for q in (b.xlen, b.ylen, b.zlen)], cm3=round(v.Volume() / 1000, 3))
    cq.exporters.export(printed("fork"), str(HERE / "step/fork.step"))
    cq.exporters.export(printed(label(WEBS[6])), str(HERE / f"step/{label(WEBS[6])}.step"))
    a = cq.Assembly(name="soft_spread_lane")
    for n, s in unit().items():
        a.add(s, name=n)
    a.export(str(HERE / "step/soft_spread_lane.step"))
    rep = dict(status="CAD only. Nothing printed or loaded.", units="mm", webs=WEBS, fork_inside=m.FORK, lead_d=m.LEAD_D, lead_piece=PIN_L,
               loop_length=LOOP_L, retreat_mm={f"{x:g} mm loop": round(retreat(x), 1) for x in (LOOP_L[0], LOOP_SHOWN, LOOP_L[1])}, parts=rows,
               from_rack_per_lane=["link_base", "link_lid", "link_shuttle"], from_short_lanes_per_lane=["line_hood"])
    (HERE / "parts.json").write_text(json.dumps(rep, indent=1) + "\n")
    print(json.dumps({k: rep[k] for k in ("webs", "retreat_mm")}), rows["fork"], rows[label(WEBS[6])])


def retreat(loop):
    """How far the fork can go back from rest before it meets the rear wall."""
    return r.TRAY_IN[1] - REST - Q["l"] + Q["pin"] - loop - POST - r.TRAY_IN[0]


if __name__ == "__main__":
    main()
