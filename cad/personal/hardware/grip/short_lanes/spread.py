"""Preloaded spring cartridge, tray and line hood for the desk rack's short lanes. CadQuery, mm.

    python spread.py        # stl/, step/, parts.json   (about 15 s)

Unit frame, as in ../rack: x = 0 on the lane, y = 0 at the drive end of the bay, z = 0 on the mounting face, line at z = 10.7.
Drum line > rear wall of the cartridge > spring > puller (knot in its pocket). Pulling squeezes the spring on the rear wall.
The cartridge then pulls the hand shuttle through the same 20 mm break loop as every other short lane.
"""

import json
import sys
from pathlib import Path

import cadquery as cq

HERE = Path(__file__).resolve().parent
if "rack" not in sys.modules:
    sys.path.insert(0, str(HERE.parent / "rack"))
import rack as r  # noqa: E402

box, cyl, ycyl, cut, join, slot = r.box, r.cyl, r.ycyl, r.cut, r.join, r.slot

# Lee Spring LC 026E 12 M, music wire. Values and tolerances from its product page.
SPRING = dict(part="Lee Spring LC 026E 12 M", od=9.14, wire=0.66, free=38.10, free_tol=1.22, rate=0.473, rate_tol=0.10, solid=6.07, solid_tol=0.05,
              load_at_solid=15.57, url="https://www.leespring.com/product/compression-spring-lc026e12m-music-wire")
PRELOAD = 6.9                    # N wanted, and what the hung-weight test has to show
PRELOAD_OK = (6.5, 7.3)
RINGS, RING_NOMINAL, RING_MAX = (0.5, 1.0, 2.0), 2.0, 4.0
TAKE_UP = 7.0                    # puller tube then stands on the rear wall. The spring can never go solid
SPREADS = ("index_side", "middle_side", "ring_side", "little_side")

W, Z0, Z1, AX = 6.5, 3.3, 15.7, r.UNIT_H   # half width and heights of both sliders, line height
REAR, FLANGE, BULK, NOSE = 5.0, 3.5, 4.5, 7.0
SET = round(SPRING["free"] - PRELOAD / SPRING["rate"], 1)  # spring length at the wanted preload
SEAT = REAR + SET + RING_NOMINAL           # rear face of the puller flange at rest
STOP = SEAT + FLANGE                       # it rests on the bulkhead here
LENGTH = STOP + BULK + NOSE
TUBE = SEAT - REAR - TAKE_UP
BORE = 4.95                                # half width of the spring trough
COVER_T = 1.6
COVER_HOLES = [(4.4, 2.5), (-4.4, STOP + BULK / 2)]

T0, T1 = r.TRAY
IN0, IN1 = r.TRAY_IN
INNER, OUTER, TOP = 6.8, 8.8, 19.8         # tray channel and wall half widths, wall top
LID = [(-10.1, 28.0), (10.1, 98.0)]
HAND_L, GAP = r.SHUTTLE["l"], r.LINK_CC - 2 * r.SHUTTLE["pin"]
REST = 3.0                                 # hand shuttle to the front wall at rest
SLIDE = IN1 - IN0 - HAND_L - GAP - LENGTH
HOOD_Y = (-67.0, 11.5)


def slider_nose(s, length):
    """M2 post and loop room at the +y end. Same post and loop as the rack's link_shuttle."""
    y = length - r.SHUTTLE["pin"]
    return cut(s, box(-3.4, 3.4, length - NOSE, length + 1, AX - 1.5, AX + 1.5), cyl(0, y, AX, 99, 1.05), cyl(0, y, Z0 + 0.8, AX, r.M2_PILOT / 2))


def cartridge():
    s = box(-W, W, 0, LENGTH, Z0, Z1)
    s = cut(s, ycyl(0, AX, REAR, STOP, BORE), box(-BORE, BORE, REAR, STOP, AX, 99))
    s = cut(s, ycyl(0, AX, -1, REAR + 1, r.KNOT_HOLE / 2), box(-0.7, 0.7, -1, REAR + 1, AX, 99),
            cq.Workplane(cq.Solid.makeCone(1.5, 0.7, 0.8, cq.Vector(0, 0, AX), cq.Vector(0, 1, 0))))
    for x, y in COVER_HOLES:
        s = s.cut(cyl(x, y, Z1 - 5.5, 99, r.M2_PILOT / 2))
    return slider_nose(s, LENGTH)


def cover():
    """Keeps the loaded spring in when the lid is off. Notches beside the window are 0, 1.5, 5 and 7 mm of take-up."""
    s = box(-W, W, 0, STOP + BULK, 0, COVER_T)
    s = s.cut(slot(0, STOP - TAKE_UP - 1.0, 0, STOP - 0.8, -1, 9, 2.4))
    for x, y in COVER_HOLES:
        s = s.cut(cyl(x, y, -1, 9, r.M2 / 2))
    for k in (0.0, 1.5, 5.0, 7.0):
        s = s.cut(box(1.0, 4.2, STOP - k - 0.25, STOP - k + 0.25, COVER_T - 0.6, 9))
    return s


def puller():
    """Origin on the front face of the flange, tube towards -y. Flats stop it turning and leave the line central."""
    s = join(ycyl(0, 0, -FLANGE, 0, 4.65), ycyl(0, 0, -FLANGE - TUBE, -FLANGE + 0.5, 3.3))
    s = cut(s, ycyl(0, 0, -99, 1, r.KNOT_HOLE / 2), ycyl(0, 0, -2.6, 1, 1.9))
    return s.cut(cq.Workplane(cq.Solid.makeCone(1.3, 0.7, 0.8, cq.Vector(0, -FLANGE - TUBE, 0), cq.Vector(0, 1, 0))))


def ring(t):
    return cyl(0, 0, 0, t, 4.65).cut(cyl(0, 0, -1, 9, 3.6))


def hand_shuttle():
    """link_shuttle at the cartridge's width. The line knot sits at the outer end."""
    s = box(-W, W, 0, HAND_L, Z0, Z1)
    s = cut(s, ycyl(0, AX, -1, 5, r.LINE_BORE / 2 + 0.1), cyl(0, 5.0, AX - 2, 99, 2.2), box(-0.7, 0.7, -1, 5, AX, 99))
    return slider_nose(s, HAND_L)


def tray():
    """link_base with a wider channel. Same footprint, holes and screws."""
    s = join(box(-12, 12, 0, r.BAY_L, 0, 3), box(-OUTER, OUTER, T0, T1, 0, TOP))
    for x, y in LID:
        s = s.union(box(*sorted((x / 10.1 * 7.5, x / 10.1 * 12.6)), y - 4.2, y + 4.2, 0, TOP))
    s = cut(s, box(-INNER, INNER, IN0, IN1, 3, 99), box(-0.9, 0.9, -1, r.BAY_L + 1, AX - 1.2, 99))
    for x, y in LID:
        s = s.cut(cyl(x, y, TOP - 11.2, 99, r.M3_PILOT / 2))
    for x, y in r.BAY_HOLES:
        s = cut(s, cyl(x, y, -1, 9, r.M3 / 2))
    y = IN1 - REST - HAND_L  # rear face of the hand shuttle at rest, then every 5 mm of pull
    for k in range(3):
        s = s.cut(box(INNER - 1, OUTER + 1, y - 5 * k - 0.3, y - 5 * k + 0.3, TOP - 0.6, 99))
    return s


def lid():
    s = box(-OUTER, OUTER, 0, T1 - T0, 0, 2.4)
    for x, y in LID:
        s = s.union(box(*sorted((0, x / 10.1 * 12.6)), y - T0 - 4.2, y - T0 + 4.2, 0, 2.4))
    s = s.cut(slot(0, 10, 0, T1 - T0 - 10, -1, 9, 3.0))
    for x, y in LID:
        s = s.cut(cyl(x, y - T0, -1, 9, r.M3 / 2))
    return s


def hood():
    """Roof and sides over the bare drum line. Clamped by the tray's rear screw, stops 2.4 mm short of the slackened drive.
    Off centre because the line comes in from 1.75 mm beside the lane."""
    x, y = r.BAY_HOLES[0]
    s = join(box(-2.9, 3.3, *HOOD_Y, 7.7, 14.9), box(2.6, 12, 1, 11, 3, 14.9)).cut(box(-1.9, 2.3, HOOD_Y[0] - 1, HOOD_Y[1] + 1, 0, 13.7))
    return cut(s, cyl(x, y, 0, 99, r.M3 / 2), cyl(x, y, 5.5, 99, r.M3_HEAD / 2))


X = (1, 0, 0)
PARTS = {  # builder, print rotation, how many for six lanes, note
    "spread_cartridge": (cartridge, None, 4, "flat"),
    "spread_puller": (lambda: puller(), (X, -90), 4, "flange on the bed, tube up"),
    "spread_cover": (cover, None, 4, "flat"),
    "spread_shuttle": (hand_shuttle, None, 4, "flat"),
    "spread_tray": (tray, None, 4, "flat"),
    "spread_lid": (lid, None, 4, "flat"),
    **{f"preload_ring_{t}".replace(".", "p"): (lambda t=t: ring(t), None, 8 if t == 2.0 else 4, "flat, stack to set the preload") for t in RINGS},
    "line_hood": (hood, (X, 180), 6, "roof on the bed"),
}


def printed(name):
    f, rot = PARTS[name][:2]
    s = f() if rot is None else f().rotate((0, 0, 0), *rot)
    b = s.val().BoundingBox()
    return s.translate((-b.xmin, -b.ymin, -b.zmin))


def force(take_up, preload=PRELOAD, rate=SPRING["rate"]):
    return preload + rate * take_up


def unit(pull=0.0, take_up=0.0, back=0.0, hardware=True):
    """One spread lane. pull = hand shuttle back from rest, take_up = spring squeeze, back = extra retreat once the loop has parted."""
    yh = IN1 - REST - pull
    yc = yh - HAND_L - GAP - LENGTH - back
    at = lambda s, y, z=0.0: s.translate((0, y, z))  # noqa: E731
    out = {"spread_tray": tray(), "spread_lid": at(lid(), T0, TOP), "line_hood": hood(),
           "spread_shuttle": at(hand_shuttle().rotate((0, 0, 0), (0, 0, 1), 180), yh),
           "spread_cartridge": at(cartridge(), yc), "spread_cover": at(cover(), yc, Z1),
           "spread_puller": at(puller(), yc + STOP - take_up, AX),
           "preload_ring": ycyl(0, AX, yc + REAR, yc + REAR + RING_NOMINAL, 4.65).cut(ycyl(0, AX, yc, yc + 20, 3.6))}
    if hardware:
        head = lambda x, y, z, grip, length, d, hd, hh: cyl(x, y, z - length + 0.01, z + 0.1, d / 2 - 0.2).union(cyl(x, y, z, z + hh, hd / 2))  # noqa: E731
        out["spring"] = ycyl(0, AX, yc + REAR + RING_NOMINAL, yc + SEAT - take_up, SPRING["od"] / 2).cut(ycyl(0, AX, yc, yc + 60, SPRING["od"] / 2 - SPRING["wire"]))
        # threads cut into the prints are drawn at pilot size
        out["post_hand"] = join(cyl(0, yh - HAND_L + r.SHUTTLE["pin"], Z1 - 10, Z1 + 2, 0.8), cyl(0, yh - HAND_L + r.SHUTTLE["pin"], Z1, Z1 + 2, 1.9))
        yp = yc + LENGTH - r.SHUTTLE["pin"]
        out["post_drive"] = join(cyl(0, yp, Z1 - 10, Z1 + 2, 0.8), cyl(0, yp, Z1, Z1 + 2, 1.9))
        for i, (x, y) in enumerate(COVER_HOLES):
            z = Z1 + COVER_T
            out[f"cover_screw_{i}"] = join(cyl(x, yc + y, z - 6, z + 1, 0.8), cyl(x, yc + y, z, z + 2, 1.9))
        for i, (x, y) in enumerate(LID):
            out[f"lid_screw_{i}"] = join(cyl(x, y, TOP + 2.4 - 8, TOP + 3, 1.25), cyl(x, y, TOP + 2.4, TOP + 4.05, 2.85))
        for i, ((x, y), z, n) in enumerate(((r.BAY_HOLES[0], 5.5, 20), (r.BAY_HOLES[1], 3.0, 12))):
            out[f"mount_screw_{i}"] = join(cyl(x, y, z - n, z + 1, 1.45), cyl(x, y, z, z + 1.65, 2.85))
    return out


def main():
    for d in ("stl", "step"):
        (HERE / d).mkdir(exist_ok=True)
    rows = {}
    for n, (_, _, qty, note) in PARTS.items():
        s = printed(n)
        v, b = s.val(), s.val().BoundingBox()
        assert v.isValid() and len(s.solids().vals()) == 1, n
        cq.exporters.export(s, str(HERE / f"stl/{n}.stl"), tolerance=0.02, angularTolerance=0.15)
        cq.exporters.export(s, str(HERE / f"step/{n}.step"))
        rows[n] = dict(quantity=qty, print=note, size_mm=[round(q, 2) for q in (b.xlen, b.ylen, b.zlen)], cm3=round(v.Volume() / 1000, 3))
    a = cq.Assembly(name="spread_lane")
    for n, s in unit().items():
        a.add(s, name=n)
    a.export(str(HERE / "step/spread_lane.step"))
    hi = lambda f: round(f, 2)  # noqa: E731
    sp = SPRING
    rep = dict(status="CAD and calculation only. Nothing printed or loaded. Unpowered.", units="mm, N", spring=sp,
               cartridge=dict(length=LENGTH, spring_set_length=SET, ring_nominal=RING_NOMINAL, take_up_limit=TAKE_UP, tray_slide=round(SLIDE, 2),
                              retreat_left_at_rest=round(SLIDE - REST, 2)),
               force=dict(preload=PRELOAD, accept=PRELOAD_OK, at_1p5=hi(force(1.5)), at_take_up_limit=hi(force(TAKE_UP)),
                          at_take_up_limit_stiffest=hi(force(TAKE_UP, PRELOAD_OK[1], sp["rate"] * (1 + sp["rate_tol"]))),
                          shortest_spring=round(SET + RING_NOMINAL - RING_MAX - TAKE_UP, 2), solid_max=hi(sp["solid"] * (1 + sp["solid_tol"])),
                          per_mm_of_ring=sp["rate"]),
               hood=dict(y=HOOD_Y, x=[-2.9, 3.3], bare_line_left_open_in_RUN_mm=round(r.LINK_Y0 + HOOD_Y[0] - (r.SHAFT_Y["small"] + r.GUARD["small"]["y"][1]), 1)),
               parts=rows)
    (HERE / "parts.json").write_text(json.dumps(rep, indent=1) + "\n")
    print(json.dumps({k: rep[k] for k in ("cartridge", "force", "hood")}), sum(q["cm3"] * q["quantity"] for q in rows.values()), "cm3")


if __name__ == "__main__":
    main()
