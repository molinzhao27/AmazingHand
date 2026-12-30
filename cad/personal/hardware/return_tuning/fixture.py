"""Bench jig for the passive flexor bias: finger mount, rail and one tensioner lane. CadQuery, mm.

    python fixture.py              # writes stl/, step/, fixture.json and drawing.svg

Rig frame: +y along the hand towards the fingertip, +x dorsal, +z up from the desk, MCP axis at x = y = 0.
The finger lies on its side, so gravity does not turn its joints. Tensioner frame: line at x = 0, z = LINE_Z, y = 0 at
the inner face of the front wall, scale reading s = -y. All parts print without supports in PETG. The STEP files
leave out the engraved text and numerals, which only the STLs carry.
"""

import json
import re
import sys
from concurrent.futures import ProcessPoolExecutor
from math import cos, radians, sin, sqrt
from pathlib import Path

import cadquery as cq
from cadquery import Vector
from OCP.gp import gp_Trsf

HERE = Path(__file__).resolve().parent
PERSONAL = HERE.parents[1]
sys.path[:0] = [str(PERSONAL), str(PERSONAL / "digits")]
from digits import digit  # noqa: E402
from mechanism import dimensions  # noqa: E402

RAIL_T, RAIL_X, RAIL_Y = 5.0, (-24.0, 20.0), (-174.0, -9.0)
LINE_Z = 9.5  # line above the tensioner's underside
AXIS_Z = RAIL_T + LINE_Z  # line and finger centre plane above the desk
SHEATH_D, SHEATH_DEPTH, LEDGE, LEDGE_D = 2.2, 8.0, 2.0, 1.3  # for a 2 mm OD, 1 mm ID sheath
FRONT_Y = -60.0  # inner face of the tensioner's front wall in the rig
CHANNEL, INNER, WALL, SCALE_WALL, REAR = 106.0, 14.0, 2.6, 6.5, 6.0
FLOOR, WALL_TOP, END_TOP = 3.0, LINE_Z - 0.5, LINE_Z + 6.0
FLOOR_SCREWS = (12.0, 96.0)
SLIDER_BACK, SLIDER_WALL = 14.4, 4.0  # post to rear face, wall the pull bolt bears on
PINCH = (1.75, 8.5)  # pinch screw from the hook post; the line runs tangent to the M3 shank on the axis
SHUTTLE_FRONT, POST_R = 13.0, 1.0
SEAT = 1.5  # washer recess of the rear wall: the knob must be pulled back this far to lift out
LINK = 45.0  # rigid link in place of the spring
KNOB_D, KNOB_BOSS, KNOB_WEB, BOLT_L = 12.0, 1.3, 3.6, 50.0  # the boss reaches into the washer recess
M3, M2 = 3.4, 2.2
FOOT_SCREWS = ((-18.5, -30.0), (13.5, -30.0))
MOUNT_REAR = -38.0
SPRING_OD, SPRING_LOOP = 4.78, 3.96


def box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, Vector(x0, y0, z0))


def cyl(p, q, d):
    v = Vector(*q) - Vector(*p)
    return cq.Solid.makeCylinder(d / 2, v.Length, Vector(*p), v)


def cone(p, q, d0, d1):
    v = Vector(*q) - Vector(*p)
    return cq.Solid.makeCone(d0 / 2, d1 / 2, v.Length, Vector(*p), v)


def hexagon(x, y, z, af, h):
    return cq.Workplane("XY", origin=(x, y, z)).polygon(6, af * 2 / sqrt(3)).extrude(h).val()


def text(s, x, y, z, size, depth, angle=0):
    t = cq.Workplane("XY").text(s, size, depth, combine=False, halign="center", valign="center", kind="bold").val()
    return t.rotate(Vector(), Vector(0, 0, 1), angle).translate(Vector(x, y, z))


def single(name, s):
    s = s.clean()
    if len(s.Solids()) != 1 or not s.isValid():
        raise RuntimeError(f"{name}: {len(s.Solids())} solids, valid {s.isValid()}")
    return s.Solids()[0]


def sheath_stop(x, y, z, d, depth=SHEATH_DEPTH):
    """Tools for a sheath end at y + LEDGE facing direction d (+1 = sheath leaves towards +y), line hole through the ledge."""
    at = lambda t: (x, y + d * t, z)
    return [cyl(at(LEDGE), at(LEDGE + depth + 0.01), SHEATH_D), cyl(at(-0.1), at(LEDGE + 0.1), LEDGE_D),
            cone(at(-0.01), at(0.7), 2.6, LEDGE_D), cone(at(LEDGE + depth - 0.6), at(LEDGE + depth + 0.01), SHEATH_D, 3.3)]


# ---------------------------------------------------------------- tensioner lane
def tensioner(numerals=True):
    xs = (-INNER / 2 - WALL, INNER / 2 + SCALE_WALL)
    front = SHEATH_DEPTH + LEDGE
    s = box(*xs, -CHANNEL - REAR, front, 0, WALL_TOP).fuse(
        box(*xs, 0, front, 0, END_TOP), box(*xs, -CHANNEL - REAR, -CHANNEL, 0, END_TOP)).clean()
    s = cq.Workplane(obj=s).edges("|Z").chamfer(1.0).val()
    cuts = [box(-INNER / 2, INNER / 2, -CHANNEL, 0, FLOOR, 40), *sheath_stop(0, 0, LINE_Z, 1)]
    for t in FLOOR_SCREWS:
        cuts += [cyl((0, -t, -1), (0, -t, 9), M3), cone((0, -t, FLOOR - 1.8), (0, -t, FLOOR + 0.01), M3, 6.8)]
    back = -CHANNEL - REAR
    cuts += [box(-1.75, 1.75, back - 1, -CHANNEL + 1, LINE_Z, 40), cyl((0, back - 1, LINE_Z), (0, -CHANNEL + 1, LINE_Z), 3.5),
             cyl((0, back - 1, LINE_Z), (0, back + SEAT, LINE_Z), 7.6),
             box(4.9, 6.1, back - 1, -CHANNEL + 1, LINE_Z + 3.1, 40)]  # notch for the tail of the line
    x = INNER / 2
    for i in range(0, int(CHANNEL) - 1, 2):
        major = i % 10 == 0
        cuts.append(box(x - 1, x + (2.6 if major else 1.6), -i - 0.25, -i + 0.25, WALL_TOP - 0.5, WALL_TOP + 1))
        if numerals and major and 10 <= i <= 100:
            cuts.append(text(str(i), x + 4.6, -i, WALL_TOP - 0.5, 3.0, 2, 90))
    return single("tensioner", s.cut(*cuts))


def shuttle():
    """Floats on the line. Origin at the hook post; nuts sit underneath, both screws are reached from above."""
    z0, z1 = LINE_Z - 4.5, LINE_Z - 0.5
    s = cq.Workplane(obj=box(-5.2, 5.2, -POST_R - 1.5, SHUTTLE_FRONT, z0, z1)).edges("|Z").chamfer(1.0).val()
    return single("shuttle", s.cut(
        cyl((*PINCH, 0), (*PINCH, 20), M3), hexagon(*PINCH, z0 - 0.01, 5.7, 2.5),
        cyl((0, 0, 0), (0, 0, 20), M2), hexagon(0, 0, z0 - 0.01, 4.25, 1.8),
        box(2.6, 6, -0.25, 0.25, z1 - 0.5, z1 + 1)))


def slider():
    """Spring anchor, pulled by an M3 x 50 hex bolt whose head cannot turn. Origin at the hook post."""
    w, z0, shelf, top = INNER / 2 - 0.3, FLOOR + 0.4, LINE_Z - 0.5, LINE_Z + 4
    s = box(-w, w, -SLIDER_BACK, POST_R + 1.5, z0, shelf).fuse(box(-w, w, -SLIDER_BACK, -3.6, z0, top)).clean()
    y0, y1 = -SLIDER_BACK + SLIDER_WALL, -5.0
    return single("slider", s.cut(
        box(-2.9, 2.9, y0, y1, LINE_Z - 3.4, 40), box(-1.75, 1.75, -40, y0 + 1, LINE_Z, 40),
        cyl((0, -40, LINE_Z), (0, y0 + 1, LINE_Z), 3.5),
        box(3.9, 8, -40, -3, LINE_Z - 1, 40),  # the tail of the line passes here
        cyl((0, 0, 0), (0, 0, 20), M2), hexagon(0, 0, z0 - 0.01, 4.25, 1.8),
        box(3.0, 8, -0.25, 0.25, shelf - 0.5, shelf + 1)))


def knob():
    s = cyl((0, 0, KNOB_BOSS), (0, 0, 6.6), KNOB_D).fuse(cyl((0, 0, 0), (0, 0, KNOB_BOSS + 1), 7.0))
    flutes = [cyl((7.0 * cos(radians(a)), 7.0 * sin(radians(a)), -1), (7.0 * cos(radians(a)), 7.0 * sin(radians(a)), 8), 3.4)
              for a in range(0, 360, 45)]
    return single("knob", s.cut(*flutes, cyl((0, 0, -1), (0, 0, 8), M3), hexagon(0, 0, KNOB_WEB, 5.7, 5)))


def link():
    s = cq.Workplane(obj=box(-3, 3, -LINK - 3, 3, 0, 2)).edges("|Z").fillet(2.4).val()
    return single("link", s.cut(cyl((0, 0, -1), (0, 0, 3), M2), cyl((0, -LINK, -1), (0, -LINK, 3), M2)))


def cord_strand():
    """Printed TPU candidate for the elastic: 0.8 x 0.8 mm, 1.13 mm across corners, with pads to handle it by."""
    return single("cord", box(0, 150, -0.4, 0.4, 0, 0.8).fuse(box(-10, 0, -4, 4, 0, 0.8), box(150, 160, -4, 4, 0, 0.8)))


# ---------------------------------------------------------------- finger mount
def seat(shape, pitch):
    """Digit frame to rig frame: on its side, clamp screws (-X) up, joint end of the tab pitched dorsally as in the hand."""
    c, s = cos(radians(pitch)), sin(radians(pitch))
    t = gp_Trsf()
    t.SetValues(0, s, c, 0, 0, c, -s, 0, -1, 0, 0, AXIS_Z)
    return shape.moved(cq.Location(t))


def seat_point(p, pitch):
    c, s = cos(radians(pitch)), sin(radians(pitch))
    return p[1] * s + p[2] * c, p[1] * c - p[2] * s, AXIS_Z - p[0]


def line_corner(spec):
    """Where the line leaves the tab's direction and turns along the rig."""
    f = digit.base_interface(spec.lengths, spec.widths)["flexor_exit"]
    return seat_point((0, -21.5, f[2]), spec.seat_deg)


def mount(spec):
    """Socket with the hand's own pocket, wall and M2 pattern (palm.py), plus a sheath stop behind it."""
    i = digit.base_interface(spec.lengths, spec.widths)
    w, h, r = 2 * i["tab_box_x"][1] + 3.4, (16 if spec.name in ("little", "index", "thumb") else 18) - 1.8, i["elastic_exit"][2]
    block = box(-w / 2, AXIS_Z - RAIL_T + 2, -23, -8.65, 0.15 - h / 2, 0.15 + h / 2)
    x, y, z = line_corner(spec)
    top = AXIS_Z + w / 2
    s = seat(block, spec.seat_deg).fuse(box(min(x - 5, -12.5), 5.5, MOUNT_REAR, y, RAIL_T, top),
                                        box(*RAIL_X, MOUNT_REAR, -22, RAIL_T, RAIL_T + 5)).clean()
    pocket = digit.base_pocket(spec.lengths, spec.widths, 0.2, 60)
    # base_pocket's line tunnels run 15 mm past the tab: keep only what is needed, then turn along the rig
    keep = box(-30, 30, -21.5, 5, -40, 40)
    tools = [seat(pocket.intersect(keep), spec.seat_deg), seat(box(-2, 2, -17.55, -12.95, 3, 40), spec.seat_deg),
             seat(cyl((0, -17, r), (0, -60, r), 2.8), spec.seat_deg),
             cq.Solid.makeSphere(1.25, Vector(x, y, z), Vector(0, 0, 1), -90, 90, 360),
             *sheath_stop(x, y - 1.0, z, -1, y - 1.0 - LEDGE - MOUNT_REAR), box(-60, 60, -60, 20, -20, RAIL_T)]
    tools += [cyl((a, b, 0), (a, b, 30), M3) for a, b in FOOT_SCREWS]
    return single("mount", s.cut(*tools))


def rail(spec, numerals=True):
    x = line_corner(spec)[0]
    s = cq.Workplane(obj=box(*RAIL_X, *RAIL_Y, 0, RAIL_T)).edges("|Z").chamfer(2.0).val()
    pts = [*FOOT_SCREWS, *[(x, FRONT_Y - t) for t in FLOOR_SCREWS]]
    cuts = [t for a, b in pts for t in (cyl((a, b, -1), (a, b, 9), M3), hexagon(a, b, -0.01, 5.7, 2.7))]
    z = RAIL_T - 0.4
    if not numerals:
        return single("rail", s.cut(*cuts))
    cuts += [text("PALM SIDE DOWN", -21.0, -110, z, 4, 2, 90), text("BIAS JIG  INDEX" if spec.name == "index" else spec.name.upper(), 13.5, -95, z, 5, 2, 90),
             box(12.9, 13.7, -70, -46, z, 9), cq.Solid.extrudeLinear(cq.Wire.makePolygon(
                 [Vector(10.8, -46, z), Vector(15.8, -46, z), Vector(13.3, -41, z)], close=True), [], Vector(0, 0, 3))]
    return single("rail", s.cut(*cuts))


# ---------------------------------------------------------------- hardware envelopes and assembly
def lane(hook, post):
    """Moving parts of the tensioner frame with the hook post of the shuttle and of the slider at scale readings."""
    go = lambda s, y: s.translate(Vector(0, y, 0))
    z = LINE_Z
    nut = lambda: hexagon(0, 0, 0, 5.5, 2.4).cut(cyl((0, 0, -1), (0, 0, 4), 2.9))
    head = -post - SLIDER_BACK + SLIDER_WALL
    knob_y = -CHANNEL - REAR + SEAT - 0.5
    turn = lambda s: s.rotate(Vector(), Vector(1, 0, 0), 90)  # +z becomes -y
    parts = {
        "shuttle": go(shuttle(), -hook), "slider": go(slider(), -post),
        "pinch_M3x6": go(cyl((*PINCH, z - 5.2), (*PINCH, z + 0.8), 2.95).fuse(cyl((*PINCH, z + 0.8), (*PINCH, z + 2.45), 5.7)), -hook),
        "washer_a": go(cyl((*PINCH, z - 0.5), (*PINCH, z), 7).cut(cyl((*PINCH, z - 1), (*PINCH, z + 1), 3.2)), -hook),
        "washer_b": go(cyl((*PINCH, z + 0.3), (*PINCH, z + 0.8), 7).cut(cyl((*PINCH, z), (*PINCH, z + 1), 3.2)), -hook),
        "pull_bolt": hexagon(0, 0, 0, 5.5, 2.0).fuse(cyl((0, 0, 1), (0, 0, 2 + BOLT_L), 2.95)),
        "knob": turn(knob()).translate(Vector(0, knob_y, z)),
        "knob_nut": turn(nut()).translate(Vector(0, knob_y - KNOB_WEB, z)),
        "knob_washer": cyl((0, knob_y + 0.5, z), (0, knob_y, z), 7).cut(cyl((0, 0, z), (0, -200, z), 3.2)),
    }
    parts["pull_bolt"] = turn(parts["pull_bolt"].rotate(Vector(), Vector(0, 0, 1), 30)).translate(Vector(0, head + 2.0, z))
    for n, y in (("shuttle", -hook), ("slider", -post)):
        parts[f"hook_M2x6_{n}"] = cyl((0, y, z - 5.1), (0, y, z + 0.9), 1.95).fuse(cyl((0, y, z + 0.9), (0, y, z + 2.9), 3.8))
    a, b = -hook - (SPRING_LOOP - POST_R), -post + (SPRING_LOOP - POST_R)
    parts["spring"] = cyl((0, a, z - 0.2), (0, b, z - 0.2), SPRING_OD).cut(cyl((0, a, z - 0.2), (0, b, z - 0.2), SPRING_OD - 0.82))
    return parts


def in_rig(shape, spec):
    return shape.translate(Vector(line_corner(spec)[0], FRONT_Y, RAIL_T))


def assembly(spec, angles, hook, post, numerals=False):
    parts = {"rail": rail(spec, numerals), "mount": mount(spec), "tensioner": in_rig(tensioner(numerals), spec)}
    parts |= {k: in_rig(s, spec) for k, s in lane(hook, post).items()}
    side = -1 if spec.name in ("thumb", "index", "middle") else 1
    solids = digit.build_digit(*spec.parameters(), screw_side=side)
    solids = {k: digit.step_link(s) if k in digit.names(len(angles)) else s for k, s in solids.items()}
    d = digit.pose_digit(solids, spec.lengths, angles)
    return parts | {f"{spec.name}_{k}": seat(s, spec.seat_deg) for k, s in d.items()}


def printed(spec):
    """Print orientation: rail, shuttle and knob upside down, mount on its rear face."""
    flip = lambda s: s.rotate(Vector(), Vector(1, 0, 0), 180)
    out = {f"mount_{spec.name}": mount(spec).rotate(Vector(), Vector(1, 0, 0), 90), "rail": flip(rail(spec)),
           "tensioner": tensioner(), "shuttle": flip(shuttle()), "slider": slider(), "knob": flip(knob()), "link_45": link(),
           "cord_tpu_0p8": cord_strand()}
    for k, s in out.items():
        b = s.BoundingBox()
        out[k] = s.translate(Vector(-(b.xmin + b.xmax) / 2, -(b.ymin + b.ymax) / 2, -b.zmin))
    return out


def drawing(parts, spec, path):
    """Top view of the assembled jig as SVG, 1:1 in mm, with the numbers needed to set it up."""
    comp = cq.Compound.makeCompound([s for k, s in parts.items()])
    raw = cq.exporters.getSVG(comp, opts=dict(projectionDir=(0, 0, 1), showHidden=False, showAxes=False, width=300, height=300, strokeWidth=0.2))
    paths = re.findall(r'<path[^>]*d="([^"]+)"', raw)
    b = comp.BoundingBox()
    # HLR output is y up with +z towards the viewer; swap to page: y down
    nums = lambda d: re.sub(r"(-?[\d.eE+-]+),(-?[\d.eE+-]+)", lambda m: f"{float(m[1]):.2f},{-float(m[2]):.2f}", d)
    x = line_corner(spec)[0]
    left, right, top, bot = b.xmin - 62, b.xmax + 78, -b.ymax - 14, -b.ymin + 10
    label = [
        ((-1, 30), "finger on its side, dorsal to the right"),
        ((3.5, -11), "2x M2x16 through the hand's own tab pattern"),
        ((x + 1, -34), "sheath stop A (2 mm OD) or bare line"),
        ((x + 1, -52), "sheath stop B"),
        ((x + 2, -73.3), "M3x6 pinch: 1.5 turns of line"),
        ((x + 2, -100), "spring LE 016B 03"),
        ((x + 6, -127), "slider, read at its mark"),
        ((x + 5, -178), "knob: 0.5 mm per turn; pull back 1.5 mm and lift to release"),
    ]
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{right - left:.0f}mm" height="{bot - top:.0f}mm" viewBox="{left:.1f} {top:.1f} {right - left:.1f} {bot - top:.1f}">',
           '<rect x="-500" y="-500" width="1000" height="1000" fill="white"/><g fill="none" stroke="#223" stroke-width="0.25">']
    out += [f'<path d="{nums(d)}"/>' for d in paths]
    out.append('</g><g font-family="Helvetica,Arial" font-size="3.4" fill="#111" stroke="none">')
    lx = max(RAIL_X[1], 14) + 8
    for (px, py), t in label:
        out.append(f'<path d="M{px:.1f},{-py:.1f}L{lx - 1:.1f},{-py:.1f}" stroke="#a40" stroke-width="0.2"/><text x="{lx:.1f}" y="{-py + 1.2:.1f}">{t}</text>')
    dims = [(RAIL_Y[1], 0, f"{-RAIL_Y[1]:.0f} rail edge to MCP axis"), (RAIL_Y[0], RAIL_Y[1], f"{RAIL_Y[1] - RAIL_Y[0]:.0f}")]
    for a, c, t in dims:
        dx = RAIL_X[0] - 6
        out.append(f'<path d="M{dx},{-a}V{-c}M{dx - 1.5},{-a}h3M{dx - 1.5},{-c}h3" stroke="#05a" stroke-width="0.25"/><text x="{dx - 2.5}" y="{-(a + c) / 2 + 1.2:.1f}" text-anchor="end" fill="#05a">{t}</text>')
    out.append('</g></svg>')
    path.write_text("\n".join(out) + "\n")


REST = (21.8, 65.5)  # scale readings at rest with 2 N: straight stop + 4 mm + 4.8 mm of line; spring at 45.7 mm


def job(name):
    from build_bench import export_step, write_stl

    spec = dimensions()["index"]
    if name == "stl":
        out = {}
        for k, s in printed(spec).items():
            m = write_stl(s, HERE / f"stl/{k}.stl")
            out[k] = dict(size_mm=[round(float(v), 1) for v in m.extents], cm3=round(m.volume / 1000, 2), watertight=bool(m.is_watertight))
        return out
    if name == "lane":
        return export_step({"tensioner": tensioner(False), **lane(*REST)}, HERE / "step/tensioner_lane.step")
    parts = assembly(spec, spec.rest, *REST)
    if name == "drawing":
        return drawing(parts, spec, HERE / "drawing.svg")
    return export_step(parts, HERE / "step/jig_index_rest.step")


def main():
    spec = dimensions()["index"]
    for d in ("stl", "step"):
        (HERE / d).mkdir(exist_ok=True)
    with ProcessPoolExecutor(4) as pool:  # independent files
        stl, lane_step, jig_step, _ = pool.map(job, ("stl", "lane", "jig", "drawing"))
    rep = dict(line_corner_mm=[round(v, 3) for v in line_corner(spec)], tab_pitch_deg=spec.seat_deg, axis_above_desk_mm=AXIS_Z,
               mcp_axis_from_rail_front_mm=-RAIL_Y[1], mcp_axis_from_palm_edge_mm=-RAIL_X[0],
               print=stl, step=dict(tensioner_lane=lane_step, jig_index_rest=jig_step))
    (HERE / "fixture.json").write_text(json.dumps(rep, indent=1) + "\n")
    print(json.dumps(rep, indent=1))


if __name__ == "__main__":
    main()
