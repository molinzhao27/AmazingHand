"""Sideways 5.20 N bottle pull on the flat bench. Marble sled, pull line, and ten dead weights that one slide slackens.

    python fixture.py      writes stl/, fixture.step, holes.csv, lines.csv and dimensions.json

Hand frame of ../bench_fit, mm: +X little side, +Y to the fingertips, +Z back of the hand, wrist y = 0, desk z = -143.
Sled frame: s along the bottle towards its base (the pull), v across it in the desk plane, z as the hand. No motor, no power.
"""

import csv
import json
import sys
from math import atan2, cos, degrees, radians, sin, sqrt
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "bench_fit"))

import cadquery as cq  # noqa: E402
import fit as f  # noqa: E402  puts rack, wrist and bench on the path
import numpy as np  # noqa: E402

V, rk, b = f.V, f.rk, f.b
G = 9.81
LOAD = f.TARGET["filled_mass_g"] / 1000 * G
CENTRE = np.array(f.TARGET["center_mm"], float)
HEADING = degrees(atan2(f.DOWN[1], f.DOWN[0]))          # the pull, seen from above. The 0.8 deg rise is left out
R = f.TARGET["diameter_mm"] / 2
M3, PILOT = 3.4, 2.62

# ---- sled under the bottle
PLY, THIN = 12.0, 6.0
MARBLE = 16.0                                            # measure yours. All three from one bag, within 0.1
TRACK = f.DESK + PLY                                     # marble floor, level with the sole
PLANK_Z = (TRACK + MARBLE, TRACK + MARBLE + THIN)
PLANK = (-150.0, 150.0, -35.0, 35.0)
MARBLES = [(-135.0, 0.0), (130.0, -24.0), (130.0, 24.0)]  # three points never rock
TRACKS = {"track_thumb": (-170.0, -115.0, -45.0, 45.0), "track_little": (121.5, 168.0, -50.0, 50.0)}
PEGS, PEG_HOLE, PEG_D = [(-122.0, 24.0), (148.0 - 8.0, 0.0)], 15.0, 3.0
TRAVEL = (PEG_HOLE - PEG_D) / 2
SADDLES, SADDLE_T, SADDLE_W = (-45.0, 62.0), 12.0, 56.0
SADDLE_TOP = -71.0
POSTS = {"cap_stop": -120.0, "pull_post": 119.0}
POST_TOP = 8.0                                           # above the bottle axis

# ---- idler for every line. The line runs over the top of the wheel
WHEEL_R, WHEEL_OD, WHEEL_W, AXLE = 12.0, 28.0, 7.0, 3.0
FORK = (-8.0, 27.0, 14.0, 4.0)                           # rear, front, width, floor. The wheel overhangs the rear
FORK_SCREWS = (12.0, 22.0)
AXLE_H = 20.0
IDLER_UP = AXLE_H + WHEEL_R                              # fork underside to the line
PULL_S = 300.0                                           # nearest sensible place of the pull idler, any further is fine
ARM = (-120.0, 8.5, -20.0, 20.0)                         # ply under the pull fork, from PULL_S. It overhangs the desk

# ---- weight slide: the rack's rails, glides, red pin and 40 mm travel, with a longer plain board
SLACK = rk.SLACK
BASE_REAR = f.BOARDS["base"][2]
IDLER_Y = BASE_REAR - 51.0                               # wheel axis, RUN
SLIDE = (-188.0, 188.0, IDLER_Y - 8.5, rk.SLED_Y[1] + f.SHIFT[1])
SLIDE_Z = (f.BASE_TOP + rk.GAP, f.BASE_TOP + rk.SLED_TOP)
LINE_Z = 0.0
RISER = LINE_Z - IDLER_UP - SLIDE_Z[1]                   # 18.5: 12 + 6 mm ply, 0.5 mm card
RISER_Y = (IDLER_Y - 8.5, IDLER_Y + 31.5)
LINES = ("thumb_side", "thumb_flex", "index_flex", "index_assist", "middle_assist", "middle_flex", "ring_assist", "ring_flex", "little_assist", "little_flex")
IDLER_X = dict(zip(LINES, (-179.0, -141.0, -103.0, -65.0, -28.0, 9.0, 49.0, 88.0, 127.0, 166.0)))
PIN_XY = (rk.PIN_XY[0], rk.PIN_XY[1] + f.SHIFT[1])
HANG = 15.0                                              # weight above its shelf in RUN
BREAK_BACK = f.WRIST["rack"]["tube_exit_face_y"] - f.wp.SEAT_T
SEAT_BLOCKS = [(-110.0, -361.0), (110.0, -361.0)]        # stud on the base, 39.3 high like block C
SEAT_STRIP = (-170.0, 170.0, -380.0, -338.0)
REAR_GLIDES = [(-60.0, BASE_REAR + 15.0), (60.0, BASE_REAR + 15.0)]  # between the foot blocks
CLAMPS = [(-179.0, -325.0), (179.0, -325.0)]             # both middle feet. The slide covers the old rear clamp spot


def place(shape, s=0.0, v=0.0):
    """Sled frame to hand frame."""
    return shape.moved(cq.Location(V(s, v, 0))).rotate(V(0, 0, 0), V(0, 0, 1), HEADING).moved(cq.Location(V(CENTRE[0], CENTRE[1], 0)))


def xy(s, v=0.0):
    c, k = cos(radians(HEADING)), sin(radians(HEADING))
    return CENTRE[0] + c * s - k * v, CENTRE[1] + k * s + c * v


def cyl(x, y, z0, z1, d):
    return cq.Solid.makeCylinder(d / 2, z1 - z0, V(x, y, z0))


def along(d, x0, x1, y, z):
    return cq.Solid.makeCylinder(d / 2, x1 - x0, V(x0, y, z), V(1, 0, 0))


# ---- printed parts, each in its own frame with z = 0 on the wood
def saddle():
    """V block, so 60 to 68 mm bottles sit on two lines. Local x along the bottle."""
    apex = CENTRE[2] - R * sqrt(2) - PLANK_Z[1]
    top, w, t = SADDLE_TOP - PLANK_Z[1], SADDLE_W / 2, SADDLE_T / 2
    s = b.box(-t, t, -w, w, 0, top)
    half = top - apex + 1
    vee = cq.Solid.extrudeLinear(cq.Wire.makePolygon([V(-t - 1, 0, apex), V(-t - 1, half, apex + half), V(-t - 1, -half, apex + half)], close=True), [], V(2 * t + 2, 0, 0))
    return s.cut(vee, *(cyl(0, y, -1, 11, PILOT) for y in (-18, 18)))


def post():
    """Used twice: pushes on the cap through an M3 screw, and holds the pull line. The hole is on the bottle axis."""
    h = CENTRE[2] - PLANK_Z[1]
    s = b.box(-15, 15, -9, 9, 0, 5).fuse(b.box(-5, 5, -9, 9, 0, h + POST_TOP))
    rib = cq.Solid.extrudeLinear(cq.Wire.makePolygon([V(4, -3, 4), V(15, -3, 4), V(4, -3, 40)], close=True), [], V(0, 6, 0))
    return s.fuse(rib, rib.mirror("YZ")).clean().cut(along(PILOT, -9, 9, 0, h), *(cyl(x, y, -1, 6, M3) for x in (-11, 11) for y in (-6, 6)))


def wheel():
    """Turns on an M3 screw. Groove radius 12 at the line. Axis along local x."""
    r = WHEEL_R - 0.25
    e = WHEEL_OD / 2
    w = WHEEL_W / 2
    q = [(1.7, -w), (e, -w), (e, -w + 0.8), (r, -0.5), (r, 0.5), (e, w - 0.8), (e, w), (1.7, w)]
    return cq.Workplane("XY").polyline(q).close().revolve(360, (0, 0, 0), (0, 1, 0)).val().rotate(V(0, 0, 0), V(0, 0, 1), 90)


def fork():
    """Local x across the line, y along it. Two M3 x 16 through the floor into wood, one M3 x 20 as the axle."""
    y0, y1, w, t = FORK
    s = b.box(-w / 2, w / 2, y0, y1, 0, t)
    for k in (-1, 1):
        s = s.fuse(b.box(*sorted((k * 3.9, k * w / 2)), -6.5, 6.5, 0, AXLE_H + 5.5))
    s = s.clean().cut(along(M3, 0, 9, 0, AXLE_H), along(PILOT, -9, 0, 0, AXLE_H), *(cyl(0, y, -1, 9, M3) for y in FORK_SCREWS))
    return s.cut(b.box(-3.9, 3.9, -6.5, 6.5, 3.0, 9))


def aim(name):
    """Turn of a fork so its groove points at the tube exit."""
    x, _ = f.wr.ends(f.C, name)[0]
    return degrees(atan2(IDLER_X[name] - x, BREAK_BACK - IDLER_Y))


def printed(state=0.0):
    """Every printed or hard part of the fixture in the hand frame. state = slide travel to the hand, 0 is RUN."""
    out = {}
    for n, s in zip(("saddle_neck", "saddle_base"), SADDLES):
        out[n] = place(saddle().moved(cq.Location(V(0, 0, PLANK_Z[1]))), s)
    for n, s in POSTS.items():
        out[n] = place(post().moved(cq.Location(V(0, 0, PLANK_Z[1]))), s)
    k, w = fork(), wheel()
    for n in LINES:
        for part, s, h in (("fork", k, 0.0), ("wheel", w, AXLE_H)):
            out[f"{part}_{n}"] = s.rotate(V(0, 0, 0), V(0, 0, 1), aim(n)).moved(cq.Location(V(IDLER_X[n], IDLER_Y + state, LINE_Z - IDLER_UP + h)))
    zp = CENTRE[2] - IDLER_UP
    for part, s, h in (("fork", k, 0.0), ("wheel", w, AXLE_H)):
        out[f"{part}_pull"] = place(s.rotate(V(0, 0, 0), V(0, 0, 1), 90).moved(cq.Location(V(0, 0, zp + h))), PULL_S)
    return out


def sled_wood():
    x0, x1, y0, y1 = PLANK
    plank = b.box(x0, x1, y0, y1, *PLANK_Z).cut(*(cyl(*p, PLANK_Z[0] - 1, PLANK_Z[1] + 1, PEG_HOLE) for p in PEGS), *(cyl(x, y, PLANK_Z[0] - 1, PLANK_Z[1] + 1, M3) for _, x, y in plank_holes()))
    out = {"plank": place(plank)}
    for n, (a, c, d, e) in TRACKS.items():
        out[n] = place(b.box(a, c, d, e, f.DESK, TRACK))
    for i, p in enumerate(MARBLES):
        out[f"marble_{i}"] = place(cq.Solid.makeSphere(MARBLE / 2, V(*p, TRACK + MARBLE / 2), angleDegrees1=-90, angleDegrees2=90))
    for i, p in enumerate(PEGS):
        out[f"peg_{i}"] = place(cyl(*p, TRACK, PLANK_Z[1] + 6, PEG_D))
    return out


def plank_holes():
    out = [(f"saddle {s:g}", s, y) for s in SADDLES for y in (-18.0, 18.0)]
    return out + [(n, s + x, y) for n, s in POSTS.items() for x in (-11, 11) for y in (-6, 6)]


def slide_wood(state=0.0):
    x0, x1, y0, y1 = SLIDE
    s = b.box(x0, x1, y0, y1, *SLIDE_Z).cut(cyl(*PIN_XY, SLIDE_Z[0] - 1, SLIDE_Z[1] + 1, rk.PIN_HOLE))
    out = {"slide": s.moved(cq.Location(V(0, state, 0))), "riser": b.box(x0, x1, *RISER_Y, SLIDE_Z[1], SLIDE_Z[1] + RISER).moved(cq.Location(V(0, state, 0)))}
    if not state:
        for i, (x, y) in enumerate(SEAT_BLOCKS):
            out[f"seat_block_{i}"] = b.box(x - 44.5, x + 44.5, y - 19, y + 19, f.BASE_TOP, f.BASE_TOP + 39.3)
        out["seat_strip"] = b.box(*SEAT_STRIP, f.BASE_TOP + 39.3, f.DECK_TOP)
        top = CENTRE[2] - IDLER_UP
        out["pull_arm"] = place(b.box(PULL_S + ARM[0], PULL_S + ARM[1], ARM[2], ARM[3], top - PLY, top))
        out["pull_block"] = place(b.box(PULL_S + ARM[0], PULL_S + ARM[0] + 38, -44.5, 44.5, f.DESK, top - PLY))
    return out


def bottle(above=109.0, below=75.0, r=R):
    return place(along(2 * r, -above, below, 0, CENTRE[2]))


def rack_parts(state=0.0):
    """What this borrows from the rack: rails, two glides, red pin. And two more glides at the rear edge."""
    import build
    keep = ("rail_left", "rail_right", "glide", "pull_pin")
    out = {}
    for n, _, _, on, s, loc in build.placed(state, 0.0):
        if n.startswith(keep):
            out[n] = s.val().moved(loc).moved(cq.Location(V(*f.SHIFT)))
    for i, (x, y) in enumerate(REAR_GLIDES):
        out[f"rear_glide_{i}"] = rk.glide().val().rotate(V(0, 0, 0), V(0, 0, 1), 90).moved(cq.Location(V(x, y, f.BASE_TOP)))
    return out


def seats():
    made, _ = f.wp.build(f.C)
    return {n: s for n, s in made.items() if n.startswith("breakout")}


def line_points(name, state=0.0):
    x, z = f.wr.ends(f.C, name)[0]
    return np.array([x, BREAK_BACK, z]), np.array([IDLER_X[name], IDLER_Y + state, LINE_Z])


def drill():
    """Holes from the left and motor edge of each new board, as in ../bench_fit/holes.csv."""
    out = [("sled plank", n, s - PLANK[0], v - PLANK[2], M3, "countersink below, M3 x 16 up into the saddle" if "saddle" in n else "M3 x 16 from below as a stud, post drops over it, nut on top") for n, s, v in plank_holes()]
    out += [("sled plank", "travel stop", s - PLANK[0], v - PLANK[2], PEG_HOLE, "loose round a 3 mm screw in the track") for s, v in PEGS]
    for (s, v), n in zip(PEGS, ("track_thumb", "track_little")):
        q = TRACKS[n]
        out.append((n, "M3 stop screw, head below", s - q[0], v - q[2], M3, "countersink below"))
    for n in LINES:
        a = radians(aim(n))
        for y in FORK_SCREWS:
            out.append(("riser", f"fork {n}", IDLER_X[n] - y * sin(a) - SLIDE[0], IDLER_Y + y * cos(a) - SLIDE[2], 2.5, "pilot 14 deep from above, M3 x 16"))
    out.append(("slide", "red pin", PIN_XY[0] - SLIDE[0], PIN_XY[1] - SLIDE[2], rk.PIN_HOLE, "same pin holes in the base as the rack"))
    base = f.BOARDS["base"]
    for x, y in REAR_GLIDES:
        out += [("base", "rear glide", x + k - base[0], y - base[2], rk.M2, "8 x 3.5 counterbore below") for k in (-9, 9)]
    out += [("base", "seat block", x + k - base[0], y - base[2], 4.5, "countersink below, 4 x 30 up into the block") for x, y in SEAT_BLOCKS for k in (-28, 28)]
    for r in f.rows(f.GRIP / "wrist/deck.csv"):
        if r["part"].startswith("breakout"):
            out.append(("seat strip", r["part"], float(r["hand_x"]) - SEAT_STRIP[0], float(r["hand_y"]) - SEAT_STRIP[2], 2.5, "pilot 10 deep from above, 4 x 16 pan head"))
    return out


def dimensions():
    c = xy(0)
    return {"status": "CAD and calculation only. Nothing built, loaded or measured.", "pull_heading_deg": round(HEADING, 2), "load_N": round(LOAD, 3),
            "bottle_axis_above_desk": CENTRE[2] - f.DESK, "bottle_centre_xy": [round(q, 1) for q in c],
            "plank": [PLANK[1] - PLANK[0], PLANK[3] - PLANK[2], THIN], "marble": MARBLE, "sled_free_travel": TRAVEL,
            "tracks": {n: {"size": [q[1] - q[0], q[3] - q[2], PLY], "corners_xy": [[round(p, 1) for p in xy(s, v)] for s, v in ((q[0], q[2]), (q[1], q[2]), (q[1], q[3]), (q[0], q[3]))]} for n, q in TRACKS.items()},
            "pull_idler_xy": [round(q, 1) for q in xy(PULL_S)], "pull_arm": [ARM[1] - ARM[0], ARM[3] - ARM[2], PLY], "pull_block_height": CENTRE[2] - IDLER_UP - PLY - f.DESK,
            "slide_board": [SLIDE[1] - SLIDE[0], SLIDE[3] - SLIDE[2], THIN], "riser": [SLIDE[1] - SLIDE[0], RISER_Y[1] - RISER_Y[0], RISER],
            "slide_behind_desk_end": round(BASE_REAR - SLIDE[2], 1), "weight_line_behind_desk_end": round(BASE_REAR - IDLER_Y + WHEEL_R, 1),
            "clamp_pads_xy": CLAMPS, "slack_travel": SLACK, "weights_above_shelf": HANG, "seat_strip": [SEAT_STRIP[1] - SEAT_STRIP[0], SEAT_STRIP[3] - SEAT_STRIP[2], PLY], "seat_block_height": 39.3}


PARTS = {"saddle": (saddle, 2), "post": (post, 2), "wheel": (wheel, len(LINES) + 1), "fork": (fork, len(LINES) + 1)}


def main():
    (HERE / "stl").mkdir(exist_ok=True)
    mass = {}
    for n, (make, q) in PARTS.items():
        s = make()
        if n != "fork":  # lying on the side, so no layer line crosses the load
            s = s.rotate(V(0, 0, 0), V(1, 0, 0) if n == "post" else V(0, 1, 0), 90)
        s = s.moved(cq.Location(V(0, 0, -s.BoundingBox().zmin)))
        cq.exporters.export(cq.Workplane(obj=s), str(HERE / f"stl/{n}.stl"), tolerance=0.02, angularTolerance=0.15)
        mass[n] = {"print": q, "solid_g_each": round(s.Volume() / 1000 * b.PETG, 1)}
    a = cq.Assembly(name="sideways_pull_fixture")
    for group, color in ((printed(), "orange"), (sled_wood(), "burlywood"), (slide_wood(), "burlywood"), ({"bottle_gauge": bottle()}, "lightblue")):
        for n, s in group.items():
            a.add(s, name=n, color=cq.Color(color))
    a.export(str(HERE / "fixture.step"))
    f.write_csv(HERE / "holes.csv", ["board", "use", "from_left_mm", "from_near_edge_mm", "diameter_mm", "note"], [[n, u, round(x, 1), round(y, 1), d, t] for n, u, x, y, d, t in drill()])
    rows = []
    for n in LINES:
        p, q = line_points(n)
        rows.append([n, *(round(v, 1) for v in (*p, *q)), round(aim(n), 1), round(float(np.linalg.norm(q - p)), 1), "upper" if LINES.index(n) % 2 == 0 else "lower"])
    f.write_csv(HERE / "lines.csv", ["line", "seat_x", "seat_y", "seat_z", "idler_x", "idler_y", "line_z", "fork_turn_deg", "bare_mm", "weight_row"], rows)
    (HERE / "dimensions.json").write_text(f.tidy(dimensions() | {"prints": mass}))
    print(json.dumps(dimensions() | {"prints": mass}, indent=1))


if __name__ == "__main__":
    main()
