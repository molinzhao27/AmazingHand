"""Manual gang release: one push bar over the ten magnetic couplers, latched at the released end. CadQuery, mm.

From cad/personal:  python -m hardware.relief.relief      writes stl/, step/, relief.json

Rack frame of ../layout: x across the lanes, +y towards the hand. Here z = 0 is the TOP OF THE SHELF.
Rails are drawn in their own X: 0 on the pillar screw, positive away from the couplers.
`s` is bar travel, 0 parked, STROKE latched. Lane positions, holes and coupler parts come from the real modules.
"""

import json
import tempfile
from functools import cache
from pathlib import Path

import cadquery as cq

from ..layout import paths as P
from ..release import release as r

HERE = Path(__file__).resolve().parent
V, box, cyl, hexagon, one = cq.Vector, r.box, r.cyl, r.hexagon, r.one

LANES = dict(zip(P.keys, (float(v) for v in P.x)))
Y0 = P.y_release                                 # servo face of every coupler
PILLAR_X, REAR_Y, FRONT_Y = 177.0, 190.0, 323.0  # existing pillar screws that carry the rails
assert {(a, b) for a in (-PILLAR_X, PILLAR_X) for b in (REAR_Y, FRONT_Y)} <= set(P.posts)

# ---- what the bar has to reach, y of the hand tab's rear face
TAB_REAR = r.HAND_PIN0 + r.PIN_SLOT              # from the butt face
TAB_MIN, TAB_MAX = Y0 + r.Y_IN + TAB_REAR, Y0 + r.Y_OUT + TAB_REAR
TAB_TOP = r.TOTAL_H + r.TAB_UP

# ---- lid with a stop for the drive half
STOP = (r.LEN - 66.0, r.LEN - 63.9)                              # bridge across the lid slot, y in the coupler's frame
STOP_JOINT = STOP[0] + r.DRIVE_PIN0 + r.PIN_SLOT # furthest butt face of the drive half
STOP_GRIP = r.TOTAL_H - 1.0 - 0.8 - r.BASE_TOP  # drive tab on the bridge: top 1 below the lid face, 0.8 chamfer
PAYOUT_SPARE = STOP_JOINT - r.Y_REST             # was 5.0 without the stop

# ---- bar and blades
PARK, SHORT = TAB_MIN - 0.25, 0.4                # blade face when parked; it stops this far before the coupler's end wall
STROKE = TAB_MAX - SHORT - PARK
BLADE_T, BLADE_W, BLADE_Z = 4.0, 10.0, r.TOTAL_H + 0.7
STRIP_Z, STRIP_T = TAB_TOP + 0.8, 3.5
BAR_W, BAR_T, BAR_HALF = 20.0, 5.0, 190.0        # flat aluminium bar, 380 long
BAR_Z = STRIP_Z + STRIP_T
BAR_Y = PARK - BLADE_T                           # rear edge when parked
STRIP_SCREWS = (14.0, 42.0, 98.0)                # from the first lane of a comb, always between lanes

# ---- rails and shoes
PLATE, GAP, CHEEK = 6.0, 0.35, 4.0
RAIL_TOP, FINGER, SLIT = 27.0, 3.6, 3.0
POST = (BAR_Y + STROKE + BAR_W, 332.0, 45.0)     # hard stop for the bar, and the thing to squeeze against
SHOE_L = 72.0
SHOE_Y = BAR_Y + BAR_W - SHOE_L                  # rear face when parked
ROOF = RAIL_TOP + 0.5
PIN_AT, PIN_Z, PIN_SLOT = (6.0, SHOE_L - 6.0), 13.0, 3.5
BAR_SCREWS = (SHOE_L - BAR_W + 4.5, SHOE_L - 4.5)
TOOTH_H, LEAN = 2.3, 0.49                        # above the rail; front face leans over by 12 deg
TOOTH = SHOE_Y + STROKE - 0.1 - LEAN             # foot of the tooth's front face
LATCH_PLAY = 0.1 + LEAN * (TOOTH_H - (ROOF - RAIL_TOP)) / TOOTH_H
FINGER_ROOT = TOOTH + 48.0
SHOE_X = (-GAP - CHEEK, PLATE + GAP + CHEEK)


def prism(yz, x0, x1):
    """Polygon in y, z, extruded along x."""
    return cq.Workplane("YZ", origin=(x0, 0, 0)).polyline(yz).close().extrude(x1 - x0).val()


# ---------------------------------------------------------------- printed parts, where they work
@cache
def lid(marks=True):
    """The coupler's own lid with its slot bridged, so the drive half cannot follow a slack line to the hand end."""
    bridge = box(-r.SLOT_X - 1, r.SLOT_X + 1, *STOP, r.BASE_TOP, r.TOTAL_H)
    return one(r.lid(marks).fuse(bridge))


@cache
def comb(side):
    """Five blades on a strip, screwed under the bar. side -1: the bend lines, +1: the spread lines and thumb."""
    xs = [x for x in LANES.values() if x * side > 0]
    s = box(xs[0] - BLADE_W / 2, xs[-1] + BLADE_W / 2, BAR_Y, BAR_Y + BAR_W, STRIP_Z, BAR_Z)
    s = s.fuse(*[box(x - BLADE_W / 2, x + BLADE_W / 2, BAR_Y, PARK, BLADE_Z, STRIP_Z + 1) for x in xs])
    return one(s.cut(*[cyl((x, BAR_Y + BAR_W / 2, 0), (0, 0, 1), 1.7, 60) for x in strip_screws(side)]))


def strip_screws(side):
    first = min(x for x in LANES.values() if x * side > 0)
    return [first + d for d in STRIP_SCREWS]


def tooth(grow=0.0, front=0.0):
    a, h = 3.3 + grow, RAIL_TOP + TOOTH_H + (0.3 if grow else 0)
    return [(TOOTH + front, RAIL_TOP - 1), (TOOTH + front, RAIL_TOP), (TOOTH + LEAN + front, h),
            (TOOTH - 1.0 - grow, h), (TOOTH - 1.0 - a, RAIL_TOP), (TOOTH - 1.0 - a, RAIL_TOP - 1)]


@cache
def rail_x():
    y0, y1 = REAR_Y - 6, FRONT_Y - 5
    low = RAIL_TOP - FINGER - SLIT
    s = box(0, PLATE, y0, y1, 0, low).fuse(
        box(0, PLATE, FINGER_ROOT, y1, 0, RAIL_TOP),
        box(0, PLATE, TOOTH - 13, FINGER_ROOT + 1, RAIL_TOP - FINGER, RAIL_TOP), prism(tooth(), 0, PLATE),
        box(-6, PLATE, y0, REAR_Y + 6, 0, 5), box(-6, PLATE, *POST[:2], 0, POST[2]))
    s = s.cut(cyl((0, FINGER_ROOT, RAIL_TOP - FINGER - SLIT / 2), (1, 0, 0), SLIT / 2, PLATE))   # round slit end
    for d in PIN_AT:                             # straight slots for the shoe's cross screws
        a, b = SHOE_Y + d - 1.0, SHOE_Y + d + STROKE + 0.5
        s = s.cut(box(-1, 9, a, b, PIN_Z - PIN_SLOT / 2, PIN_Z + PIN_SLOT / 2),
                  *[cyl((-1, y, PIN_Z), (1, 0, 0), PIN_SLOT / 2, 10) for y in (a, b)])
    for y in (REAR_Y, FRONT_Y):                  # longer M4 through the existing pillar
        s = s.cut(cyl((0, y, -1), (0, 0, 1), 2.25, 60), cyl((0, y, 5), (0, 0, 1), 4.25, 60))
    return one(s)


@cache
def shoe_x():
    a, b = SHOE_Y, SHOE_Y + SHOE_L
    s = box(*SHOE_X, a, b, 8, BAR_Z).cut(box(-GAP, PLATE + GAP, a - 1, b + 1, 0, ROOF))
    lean = LEAN / TOOTH_H * (BAR_Z - ROOF)       # rear edge of the roof follows the leaning tooth
    s = s.cut(prism([(a - 1, ROOF), (a, ROOF), (a + lean, BAR_Z), (a - 1, BAR_Z)], -GAP, PLATE + GAP))
    s = s.cut(prism(tooth(0.5, 0.6), -GAP, PLATE + GAP))                    # parked: the tooth rests in here
    for d in PIN_AT:                             # M3x16 from outside, nut in the inner cheek
        s = s.cut(cyl((-9, a + d, PIN_Z), (1, 0, 0), 1.7, 30),
                  hexagon(0, 0, 0, 1.6, r.M3_AF).rotate(V(), V(0, 1, 0), 90).translate(V(SHOE_X[0], a + d, PIN_Z)))
    for d in BAR_SCREWS:                         # M3x10 down through the bar
        s = s.cut(cyl((PLATE / 2, a + d, 0), (0, 0, 1), 1.7, 60), hexagon(PLATE / 2, a + d, ROOF - 1, ROOF + 3, r.M3_AF, 0))
    return one(s)


def handed(shape, side):
    s = shape if side > 0 else shape.mirror("YZ")
    return s.translate(V(side * PILLAR_X, 0, 0))


@cache
def bar():
    s = box(-BAR_HALF, BAR_HALF, BAR_Y, BAR_Y + BAR_W, BAR_Z, BAR_Z + BAR_T)
    return one(s.cut(*[cyl((x, y, 0), (0, 0, 1), 1.7, 60) for x, y in bar_holes()]))


def bar_holes():
    mid = [(x, BAR_Y + BAR_W / 2) for side in (-1, 1) for x in strip_screws(side)]
    return mid + [(side * (PILLAR_X + PLATE / 2), SHOE_Y + d) for side in (-1, 1) for d in BAR_SCREWS]


# ---------------------------------------------------------------- hardware and placement
@cache
def supports():
    """Shelf, pillars and sheath combs of ../layout. Its builder also writes DXF files: send those to a scratch folder."""
    from ..layout import board
    home = board.HERE
    with tempfile.TemporaryDirectory() as tmp:
        board.HERE = Path(tmp)
        try:
            parts = dict(board.assemble())
        finally:
            board.HERE = home
    return {n: s.translate(V(0, 0, -P.plate_top)) for n, s in parts.items()}


def fixed():
    out = {f"rail_{n}": handed(rail_x(), s) for n, s in (("left", -1), ("right", 1))}
    for s in (-1, 1):                            # washer and M4 head
        for y in (REAR_Y, FRONT_Y):
            out[f"m4_{s}_{y:.0f}"] = cyl((s * PILLAR_X, y, 5), (0, 0, 1), 4.0, 4.8)
    return out


def moving(s=0.0):
    out = {"bar": bar(), "comb_left": comb(-1), "comb_right": comb(1)}
    out |= {f"shoe_{n}": handed(shoe_x(), k) for n, k in (("left", -1), ("right", 1))}
    for i, (x, y) in enumerate(bar_holes()):
        top = BAR_Z + BAR_T
        long = 12 if i < 2 * len(STRIP_SCREWS) else 10
        q = cyl((x, y, top - long), (0, 0, 1), 1.5, long).fuse(cyl((x, y, top), (0, 0, 1), 2.85, 1.65))
        if long == 12:
            q = q.fuse(hexagon(x, y, STRIP_Z - 2.4, STRIP_Z, 5.5))
        out[f"bar_m3_{i}"] = one(q)
    for k in (-1, 1):
        for d in PIN_AT:
            q = cyl((SHOE_X[1] - 16, SHOE_Y + d, PIN_Z), (1, 0, 0), 1.5, 16)
            out[f"pin_{k}_{d:.0f}"] = handed(one(q.fuse(cyl((SHOE_X[1], SHOE_Y + d, PIN_Z), (1, 0, 0), 2.85, 1.65))), k)
    return {k: v.translate(V(0, s, 0)) for k, v in out.items()}


def coupler(hand=None, drive=None, marks=False):
    """One coupler in its own frame with the new lid. Positions are those of the butt faces."""
    hand = r.Y_REST if hand is None else hand
    return r.assembly(hand, hand if drive is None else drive) | {"lid": lid(marks)}


# name: (shape, axis and turn that lay it on the bed, quantity, orientation)
PRINTED = {
    "lid_stop": (lid, ((0, 1, 0), 180), 10, "text face on the bed, replaces release/stl/lid.stl"),
    "comb_left": (lambda: comb(-1), ((1, 0, 0), 180), 1, "strip on the bed, blades up"),
    "comb_right": (lambda: comb(1), ((1, 0, 0), 180), 1, "strip on the bed, blades up"),
    "rail_left": (lambda: handed(rail_x(), -1), ((0, 1, 0), -90), 1, "outer side on the bed"),
    "rail_right": (lambda: handed(rail_x(), 1), ((0, 1, 0), 90), 1, "outer side on the bed"),
    "shoe_left": (lambda: handed(shoe_x(), -1), ((1, 0, 0), 180), 1, "roof on the bed, open side up"),
    "shoe_right": (lambda: handed(shoe_x(), 1), ((1, 0, 0), 180), 1, "roof on the bed, open side up"),
}


def printed(name):
    fn, (axis, angle), *_ = PRINTED[name]
    s = fn().rotate(V(), V(*axis), angle)
    b = (r.printed("lid", False) if name == "lid_stop" else s).BoundingBox()
    if name == "lid_stop":                       # text loosens the box a little, so take the plain lid's
        return s.translate(V(0, -r.LEN / 2, r.TOTAL_H))
    return s.translate(V(-(b.xmin + b.xmax) / 2, -(b.ymin + b.ymax) / 2, -b.zmin))


# ---------------------------------------------------------------- hand calculations
def forces():
    """No measurement behind any of this. Tab friction 0.35 is release/force.py's own assumption."""
    f = json.loads((r.HERE / "force.json").read_text())
    tab = f["loads"]["tab"]["push_n_no_line_tension"]
    left = {q["apart_mm"]: q["pull_n"] for q in f["after_release"]}
    gap = r.Y_OUT - SHORT - LATCH_PLAY - STOP_JOINT
    pull = left[int(gap * 4) / 4]                # next lower tabulated gap, so the higher pull
    alu, petg = 70000.0, 1800.0
    inertia = BAR_T * BAR_W**3 / 12
    load, span = 10 * tab, 2 * (PILLAR_X + PLATE / 2)
    # bar on two shoes, ten equal loads: superpose simple-beam deflections at midspan
    sag = sum(tab * b * (3 * span**2 - 4 * b**2) / 48 for b in (span / 2 - abs(x) for x in LANES.values())) / alu / inertia
    lever = STRIP_Z - (BLADE_Z + 1.0)
    length = FINGER_ROOT - TOOTH
    lift = TOOTH_H - (ROOF - RAIL_TOP)
    return {
        "status": "calculated, not measured",
        "push_per_tab_n": tab, "ten_at_once_n": round(load), "each_hand_n": round(load / 2),
        "bar_sag_ten_at_once_mm": round(sag, 2),
        "blade_root_mpa_across_layers": round(tab * lever / (BLADE_W * BLADE_T**2 / 6), 1),
        "stop_contact": {"height_mm": round(STOP_GRIP, 2), "mpa": round(tab / (STOP_GRIP * 2 * r.POST_X), 1)},
        "slack_line_gap_when_latched_mm": round(gap, 2), "magnet_pull_left_per_lane_n": pull, "latch_load_total_n": round(10 * pull, 1),
        "latch_finger_strain_pct": round(150 * FINGER * lift / length**2, 2),
        "latch_finger_press_n": round(petg * PLATE * FINGER**3 * lift / 4 / length**3, 1),
        "one_hand_offset_that_jams_mm": {f"friction {m}": round(SHOE_L / 2 / m) for m in (0.15, 0.25, 0.35)},
    }


BOM = [
    ("Aluminium flat bar 20 x 5 x 380 mm", 1), ("M3x12 button head screw + nut, combs to bar", 6),
    ("M3x10 button head screw + nut, bar to shoes", 4), ("M3x16 button head screw + nut + threadlocker, shoe cross screws", 4),
    ("M4x70 screw, replaces the four outer pillar screws at y 190 and 323; keep their nuts and washers", 4),
]


def interface():
    q = lambda v: round(float(v), 3)
    return {
        "units": "mm, N", "status": "CAD, calculation and slicer only. Nothing printed, assembled or pushed.",
        "frame": "rack x and y, z = 0 on top of the shelf",
        "new_board_or_shelf_holes": [],
        "uses_existing_pillar_holes_xy": [[s * PILLAR_X, y] for s in (-1, 1) for y in (REAR_Y, FRONT_Y)],
        "tab_rear_face_y": [q(TAB_MIN), q(TAB_MAX)], "blade_face_y": {"parked": q(PARK), "latched_hard_stop": q(PARK + STROKE)},
        "stroke": q(STROKE), "latch_play": q(LATCH_PLAY),
        "lid_stop": {"bridge_y_in_coupler_frame": list(STOP), "payout_past_zero_mark": q(PAYOUT_SPARE), "without_it": r.MARGIN_OUT},
        "bar_holes_from_left_and_rear_edge": [[q(x + BAR_HALF), q(y - BAR_Y)] for x, y in sorted(bar_holes())],
        "forces": forces(), "bom": [{"item": i, "qty": n} for i, n in BOM], "parts": {},
    }


def main():
    for d in ("stl", "step"):
        (HERE / d).mkdir(exist_ok=True)
    data = interface()
    for name, (*_, qty, how) in PRINTED.items():
        s = printed(name)
        cq.exporters.export(cq.Workplane(obj=s), str(HERE / f"stl/{name}.stl"), tolerance=0.02, angularTolerance=0.15)
        b = s.BoundingBox()
        data["parts"][name] = {"qty": qty, "size_mm": [round(v, 2) for v in (b.xlen, b.ylen, b.zlen)],
                               "solid_cm3": round(s.Volume() / 1000, 2), "orientation": how}
        print(name, data["parts"][name])
    a = cq.Assembly(name="gang_release")         # parked; one stop lid shown, on the first lane
    for n, s in {**fixed(), **moving(), "lid_stop": lid(False).translate(V(P.x[0], Y0, 0))}.items():
        a.add(s, name=n)
    a.export(str(HERE / "step/gang_release.step"))
    (HERE / "relief.json").write_text(json.dumps(data, indent=1) + "\n")
    print(json.dumps({k: v for k, v in data.items() if k not in ("parts", "bom")}, indent=1))


if __name__ == "__main__":
    main()
