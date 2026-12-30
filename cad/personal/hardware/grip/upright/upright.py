"""Line holding and release for the upright 530 g bottle fixture of ../bench_fit/static.py. Millimetres. No motor, no rack.

    python upright.py      writes routes.csv, holes.csv, wood.csv, four DXF drawings, interface.json and upright.step

Two frames. World is the one of static.py: z = 0 is the TOP of the new bed board, which takes the place of the desk there.
Stand frame S: X = hand Z, Y = hand Y, Z = minus hand X, so S leans back by TILT in the world. The seat board is parallel to S.
"""

import csv
import json
import sys
from math import atan2, cos, degrees, exp, hypot, radians, sin
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent / "bench_fit"), str(HERE.parent / "fixture")]

import cadquery as cq  # noqa: E402
import ezdxf  # noqa: E402
import fit as f  # noqa: E402
import fixture as fx  # noqa: E402  printed fork and wheel
import numpy as np  # noqa: E402
import static as st  # noqa: E402

V, b, G = f.V, f.b, 9.81
W = st.world(0)                       # S to world
PLY = 12.0
TILT = st.TILT

# ---- ten active lines, left to right seen from the hand's back, with the layer of their seat block
LINES = ("thumb_side", "index_flex", "thumb_flex", "index_assist", "little_assist", "ring_assist", "middle_assist", "little_flex", "ring_flex", "middle_flex")
SLACK = ("index_side", "middle_side", "ring_side", "little_side")  # manual spread locks. No tube, no weight
PITCH = 38.0
WHEEL_X = {n: (i - 4.5) * PITCH for i, n in enumerate(LINES)}
ROW = {n: "upper" if i % 2 == 0 else "lower" for i, n in enumerate(LINES)}  # height of the weight
TILES = {n: 3 if n.endswith("assist") else 4 if i < 3 else 2 for i, n in enumerate(LINES)}

# ---- seat board and blocks, in S
TILE = 24.0                           # footprint of a block, also the length of its hole
BORE_UP = {k: k * PLY - PLY / 2 for k in (2, 3, 4)}  # hole axis above the board, middle of the top tile
SEAT_TOP = -BORE_UP[3]                # assist seats sit on the hand axis
SEAT_DEEP, SEAT_D, LINE_D = 14.0, b.SEAT_D, b.STOP_D
MOUTH = {"upper": -300.0, "lower": -270.0}  # two staggered rows of blocks. This way round every tube passes beside or over the front row
FREE_FROM = -40.0                     # tubes run straight to here, behind upright and wrist comb
FAN_FROM = -100.0                     # the seats aim at this point
SEAT_BOARD = (-115.0, 115.0, -348.0, -246.0)
POST_X = 72.0

# ---- slide, bed
AXLE_Z = PLY + fx.AXLE_H              # the fork stands on the slide, the slide on the bed
R = fx.WHEEL_R
_ys = (AXLE_Z - W[2, 3] - W[2, 2] * -R) / W[2, 1]            # wheel under the straight assist line
AXLE_Y = round(float(W[1, 1] * _ys + W[1, 2] * -R + W[1, 3]), 1)
SLIDE = (-188.0, 188.0, AXLE_Y - 7.0, AXLE_Y + 98.0)
BED = (-225.0, 225.0, AXLE_Y + 9.0, 262.0)
DESK_EDGE = AXLE_Y + 52.0             # the bed overhangs the desk by 43
GUIDE = (189.0, 225.0, DESK_EDGE, DESK_EDGE + 110.0)
PIN = (0.0, AXLE_Y + 85.0, 6.5)       # M6 x 20 bolt, straight down through slide and bed
POST_Y = (-189.0, -100.0)
TRAVEL = POST_Y[0] - SLIDE[3]         # the slide runs forward against the two posts
CLAMPS = [(s * 207.0, DESK_EDGE + 16.0) for s in (-1, 1)]

# ---- weights and their catch frame, under the desk edge
HANG = 15.0
BOTTLE_D, BOTTLE_H = 65.0, 210.0      # 500 ml bottles, measure yours
UPPER_TOP = -90.0                     # top of the upper bottles, clear of a desk top up to 45 thick
CATCH = {"upper": UPPER_TOP - BOTTLE_H - HANG}
CATCH["lower"] = CATCH["upper"] - PLY - 18.0 - BOTTLE_H - HANG
FRAME = (-252.0, 252.0, 100.0)
SLOT = 12.0

FRICTION = {  # tube on braid, bare edge of the seat on braid, M3 axle, aiming error in deg
    "nominal": dict(tube=0.12, edge=0.25, axle=0.2, aim=0.0), "adverse": dict(tube=0.21, edge=0.40, axle=0.3, aim=3.0)}
CAP = {"main": 8.0, "thumb": 8.0, "assist": 5.0}  # N, highest pull anywhere on the line


def kind(n):
    return "assist" if n.endswith("assist") else "thumb" if n.startswith("thumb") else "main"


def world(p):
    p = np.asarray(p, float)
    return p @ W[:3, :3].T + W[:3, 3]


def to_world(shape):
    return shape.moved(cq.Location(V(*W[:3, 3]), V(1, 0, 0), TILT))


def port(n):
    """(X, Z) in S of the wrist port, and the y of the tube stop."""
    row = f.C["lines"][n]
    x, z = row["wrist_xz"]
    return z, -x, row["stop_y"]


# ---- routes
def seat(n):
    """Mouth of the seat, direction of the tube going in (away from the hand), and the yaw. All in S. The hole is parallel to the board."""
    x, _, _ = port(n)
    y = MOUTH[ROW[n]]
    ys = (AXLE_Y - W[1, 3] - W[1, 2] * -R) / W[1, 1]
    slope = (WHEEL_X[n] - x) / (FAN_FROM - ys)
    p = np.array([x + slope * (FAN_FROM - y), y, SEAT_TOP + BORE_UP[TILES[n]]])
    d = np.array([slope, -1.0, 0.0]) / hypot(slope, 1)
    return p, d, degrees(atan2(slope, 1))


def tube(n, count=241):
    """Centre line in S, from the stop at the wrist to the stop in the block. The free part is the cubic a slack rod takes."""
    x, z, stop = port(n)
    p, d, _ = seat(n)
    a, u = np.array([x, FREE_FROM, z]), np.array([0, -1.0, 0])
    L = float(np.linalg.norm(p - a))
    q = np.array([a, a + u * L / 3, p - d * L / 3, p])
    t = np.linspace(0, 1, count)[:, None]
    c = (1 - t) ** 3 * q[0] + 3 * t * (1 - t) ** 2 * q[1] + 3 * t**2 * (1 - t) * q[2] + t**3 * q[3]
    line = lambda s, e: s + np.linspace(0, 1, 40)[:, None] * (e - s)  # noqa: E731
    return np.vstack([line(np.array([x, stop, z]), a)[:-1], c, line(p, p + d * SEAT_DEEP)[1:]]), q


def bend(path):
    """Total turn in degrees and the tightest radius of a sampled line."""
    s = np.diff(path, axis=0)
    size = np.linalg.norm(s, axis=1)
    u = s / size[:, None]
    turn = np.arctan2(np.linalg.norm(np.cross(u[:-1], u[1:]), axis=1), (u[:-1] * u[1:]).sum(1))
    r = (size[:-1] + size[1:]) / 2 / np.maximum(turn, 1e-9)
    return degrees(turn.sum()), float(r.min())


def bare(n, state=0.0):
    """Block exit, tangent point on the wheel, where the line leaves it straight down, turn on the wheel, yaw of the fork. World."""
    p, d, _ = seat(n)
    e = world(p + d * TILE)
    o = np.array([WHEEL_X[n], AXLE_Y + state, AXLE_Z])
    way = np.array([o[0] - e[0], o[1] - e[1]])
    run = float(np.linalg.norm(way))
    u, drop = np.array([*way / run, 0.0]), e[2] - o[2]
    # u-z plane of the wheel. Tangent over the top: n = (sin a, cos a), line e + s (cos a, -sin a)
    reach = hypot(run, drop)
    a = atan2(drop, run) - np.arcsin(R / reach)
    touch = o + R * (sin(a) * u + np.array([0, 0, cos(a)]))
    return e, touch, o + R * u, 90.0 - degrees(a), degrees(atan2(way[0], -way[1]))


def aimed(n):
    """Fork yaw in RUN. The fork keeps it when the slide moves."""
    return bare(n)[4]


def edge_turn(n):
    """Angle between the hole in the block and the bare line."""
    e, touch, *_ = bare(n)
    d = W[:3, :3] @ seat(n)[1]
    u = (touch - e) / np.linalg.norm(touch - e)
    return degrees(np.arccos(np.clip(d @ u, -1, 1)))


def share(n, case):
    """Part of the weight's pull that reaches the wrist while the line creeps towards the weight. 1/share when it is dragged back."""
    k = FRICTION[case]
    wheel = 2 * sin(radians(bare(n)[3]) / 2) * k["axle"] * fx.AXLE / 2 / R
    return (1 - wheel) * exp(-k["edge"] * radians(edge_turn(n) + k["aim"]) - k["tube"] * radians(bend(tube(n)[0])[0]))


def most_grams(n):
    """Weight, bottle and cord included, that keeps the pull under the cap when the finger is pushed open against adverse friction."""
    return int(CAP[kind(n)] * share(n, "adverse") / G * 1000 // 5 * 5)


def given_up(n, travel=None):
    """Line the slide gives back when it runs forward."""
    travel = TRAVEL if travel is None else travel
    length = lambda s: float(np.linalg.norm(bare(n, s)[1] - bare(n, s)[0])) + R * radians(bare(n, s)[3])  # noqa: E731
    return length(0) - length(travel)


def routes():
    out = {}
    for i, n in enumerate(LINES, 1):
        path, _ = tube(n)
        turn, radius = bend(path)
        e, touch, off, wrap, yaw = bare(n)
        x, z, _ = port(n)
        m = world(seat(n)[0])
        length = float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum())
        out[n] = {"order": i, "hand_port_x": -z, "hand_port_z": x, "block_tiles": TILES[n], "block_row": "front" if MOUTH[ROW[n]] > -285 else "rear",
                  "mouth_x": float(m[0]), "mouth_y": float(m[1]), "mouth_z": float(m[2]), "block_yaw_deg": seat(n)[2], "tube_mm": length, "rough_cut_mm": int(np.ceil(length / 10) * 10 + 10),
                  "tube_turn_deg": turn, "min_radius_mm": radius, "edge_turn_deg": edge_turn(n), "bare_mm": float(np.linalg.norm(touch - e)),
                  "wheel_x": WHEEL_X[n], "wheel_y": AXLE_Y, "fork_yaw_deg": yaw, "wheel_turn_deg": wrap, "weight_row": ROW[n],
                  "share_nominal": share(n, "nominal"), "share_adverse": share(n, "adverse"), "most_grams": most_grams(n)}
    return out


def gaps():
    """Free space between every pair of lines from the wrist to the wheels, tubes 2.0 and bare line 0.5 thick. Smallest first, world frame."""
    from itertools import combinations
    from scipy.spatial import cKDTree
    pts, rad = {}, {}
    for n in LINES:
        t, (e, touch, off, *_) = tube(n)[0], bare(n)
        t = t[t[:, 1] < b.REAR]
        s = np.linspace(0, 1, 400)[:, None]
        fine = np.concatenate([p + np.linspace(0, 1, 6)[:-1, None] * (q - p) for p, q in zip(t, t[1:])])
        pts[n] = np.vstack([world(fine), e + s * (touch - e)])
        rad[n] = np.r_[np.full(len(fine), 1.0), np.full(len(s), 0.25)]
    out = []
    for m, n in combinations(LINES, 2):
        d, i = cKDTree(pts[m]).query(pts[n], k=8)
        free = d - rad[m][i] - rad[n][:, None]
        j = int(free.min(1).argmin())
        out.append((round(float(free.min()), 2), m, n, round(float(pts[n][j, 1]), 1)))
    return sorted(out)


# ---- solids, all in the world frame
def zcyl(x, y, z0, z1, d):
    return f.zcyl(x, y, z0, z1, d)


def block(n):
    """Stack of 24 x 24 x 12 plywood tiles with one stepped hole: 2.3 for the tube, 1.2 for the line."""
    p, d, yaw = seat(n)
    t, h = TILE / 2, TILES[n] * PLY
    s = b.box(-t, t, -TILE, 0, 0, h)
    z = BORE_UP[TILES[n]]
    s = s.cut(b.rod(SEAT_D, 0, z, -SEAT_DEEP, 1), b.rod(LINE_D, 0, z, -TILE - 1, 0))
    return to_world(s.rotate(V(0, 0, 0), V(0, 0, 1), yaw).moved(cq.Location(V(p[0], p[1], SEAT_TOP))))


def block_screw(n):
    """Centre of the block on the board, in S."""
    p, d, _ = seat(n)
    return p[0] + d[0] * TILE / 2, p[1] + d[1] * TILE / 2


POST_SCREWS = [(s * POST_X, y) for s in (-1, 1) for y in (-340.0, -258.0)]


def seat_board():
    x0, x1, y0, y1 = SEAT_BOARD
    s = b.box(x0, x1, y0, y1, SEAT_TOP - PLY, SEAT_TOP)
    holes = [zcyl(*block_screw(n), SEAT_TOP - PLY - 1, SEAT_TOP + 1, 4.5) for n in LINES] + [zcyl(x, y, SEAT_TOP - PLY - 1, SEAT_TOP + 1, 4.5) for x, y in POST_SCREWS]
    return to_world(s.cut(*holes))


def post_side(y):
    """World height of the underside of the seat board."""
    s = SEAT_TOP - PLY
    return float(W[2, 3] + W[2, 2] * s + W[2, 1] * (y - W[1, 3] - W[1, 2] * s) / W[1, 1])


def post(side):
    x = side * POST_X - 19
    y0, y1 = POST_Y
    wire = cq.Wire.makePolygon([V(x, y0, 0), V(x, y1, 0), V(x, y1, post_side(y1)), V(x, y0, post_side(y0))], close=True)
    return cq.Solid.extrudeLinear(wire, [], V(38, 0, 0))


def fork_screws(n, state=0.0):
    a = radians(aimed(n))
    return [(WHEEL_X[n] - sin(a) * y, AXLE_Y + state + cos(a) * y) for y in fx.FORK_SCREWS]


def slide(state=0.0):
    x0, x1, y0, y1 = SLIDE
    s = b.box(x0, x1, y0, y1, 0, PLY).cut(zcyl(*PIN[:2], -1, PLY + 1, PIN[2]))
    return s.moved(cq.Location(V(0, state, 0)))


BED_SCREWS = [("post", s * POST_X, y) for s in (-1, 1) for y in (-165.0, -124.0)]
BED_SCREWS += [("wedge", s * 81.0, y) for s in (-1, 1) for y in (120.0, 220.0)]
BED_SCREWS += [("shelf_leg", s * 126.0, y) for s in (-1, 1) for y in (190.0, 236.0)]
BED_SCREWS += [("guide", s * 212.0, y) for s in (-1, 1) for y in (GUIDE[2] + 42.0, GUIDE[3] - 10.0)]


def bed():
    x0, x1, y0, y1 = BED
    s = b.box(x0, x1, y0, y1, -PLY, 0)
    cuts = [zcyl(*PIN[:2], -PLY - 1, 1, PIN[2])] + [zcyl(x, y, -PLY - 1, 1, 4.5) for _, x, y in BED_SCREWS]
    for k in (-1, 1):  # room for the bar of each clamp
        cuts.append(b.box(*sorted((k * GUIDE[0], k * (x1 + 1))), y0 - 1, DESK_EDGE, -PLY - 1, 1))
    return s.cut(*cuts)


def weight_xy(n, state=0.0):
    return bare(n, state)[2][:2]


def catch_frame():
    x0, x1, d = FRAME
    y = float(np.mean([weight_xy(n)[1] for n in LINES]))
    y0, y1, out = y - d / 2, y + d / 2, {}
    for row in ("upper", "lower"):
        s = b.box(x0, x1, y0, y1, CATCH[row] - PLY, CATCH[row])
        if row == "upper":
            s = s.cut(*(b.box(weight_xy(n)[0] - SLOT / 2, weight_xy(n)[0] + SLOT / 2, y0 - 1, y + 20, CATCH[row] - PLY - 1, CATCH[row] + 1) for n in LINES if ROW[n] == "lower"))
        out[f"catch_{row}"] = s
    for k, a in (("left", x0), ("right", x1 - 38)):
        out[f"catch_side_{k}"] = b.box(a, a + 38, y - 44.5, y + 44.5, CATCH["lower"], CATCH["upper"] - PLY)
    return out


def weights(state=0.0):
    """RUN only. After release they stand on the catch boards."""
    out = {}
    for n in LINES:
        x, y = weight_xy(n)
        z = CATCH[ROW[n]] + (HANG if not state else 0)
        out[f"weight_{n}"] = zcyl(x, y, z, z + BOTTLE_H, BOTTLE_D)
    return out


def fixed():
    out = {"bed": bed(), "seat_board": seat_board(), "post_left": post(-1), "post_right": post(1)}
    for k, n in ((-1, "left"), (1, "right")):
        out[f"guide_{n}"] = b.box(*sorted((k * GUIDE[0], k * GUIDE[1])), GUIDE[2], GUIDE[3], 0, PLY)
    return out | {f"block_{n}": block(n) for n in LINES}


def moving(state=0.0):
    out = {"slide": slide(state)}
    k, w = fx.fork(), fx.wheel()
    for n in LINES:
        for part, s, h in (("fork", k, 0.0), ("wheel", w, fx.AXLE_H)):
            out[f"{part}_{n}"] = s.rotate(V(0, 0, 0), V(0, 0, 1), aimed(n)).moved(cq.Location(V(WHEEL_X[n], AXLE_Y + state, PLY + h)))
    return out


def pin():
    x, y, _ = PIN
    return zcyl(x, y, PLY - 20, PLY, 6.0).fuse(zcyl(x, y, PLY, PLY + 4, 11.5))


def stand():
    """static.py as it is, with the wrist parts that go with the turned hand."""
    out = {n: s for n, s in st.solids().items() if n not in ("base", "upright")}
    out |= {"stand_base": st.placed(b.base()), "upright_slotted": st.placed(f.wp.upright()), "wrist_comb": st.placed(f.wp.wrist_comb(f.C), 90), "sheath_adapter": st.placed(b.adapter(), 90)}
    return out | {f"cap_{t}": st.placed(b.turned(b.cap(), t), 90) for t in (0, 180)}


def tube_solid(n, d=2.0):
    path, q = tube(n)
    curve = cq.Edge.makeBezier([V(*p) for p in q])
    plane = cq.Plane(origin=tuple(q[0]), normal=(0, -1, 0))
    mid = cq.Workplane(plane).circle(d / 2).sweep(cq.Workplane(obj=cq.Wire.assembleEdges([curve]))).val()
    return to_world(mid.fuse(f.wp.bore(path[0], q[0], d), f.wp.bore(q[3], path[-1], d)).clean())


def line_solid(n, state=0.0, d=0.5):
    e, touch, off, *_ = bare(n, state)
    u = (touch - e) / np.linalg.norm(touch - e)
    low = CATCH[ROW[n]] + HANG + BOTTLE_H
    # ends 0.5 mm short of the wheel, which it touches by design
    return f.wp.bore(e, touch - u * 0.5, d).fuse(zcyl(off[0], off[1], low, AXLE_Z - 0.5, d)) if not state else f.wp.bore(e, touch - u * 0.5, d)


# ---- tables
def plan(p):
    """S to a drawing of the seat board: from its left edge and its rear edge."""
    return p[0] - SEAT_BOARD[0], p[1] - SEAT_BOARD[2]


def holes():
    out = []
    for use, x, y in BED_SCREWS:
        out.append(("bed", f"{'4x20' if use == 'guide' else '4x30'} up into {use}", x - BED[0], y - BED[2], 4.5, "countersink below"))
    out.append(("bed", "release pin", PIN[0] - BED[0], PIN[1] - BED[2], PIN[2], "drill together with the slide"))
    out.append(("slide", "release pin", PIN[0] - SLIDE[0], PIN[1] - SLIDE[2], PIN[2], "drill together with the bed"))
    for n in LINES:
        for x, y in fork_screws(n):
            out.append(("slide", f"M3x16 fork {n}", x - SLIDE[0], y - SLIDE[2], 2.5, "pilot 11 deep from above"))
    for n in LINES:
        out.append(("seat_board", f"4x25 up into block {n}", *plan(block_screw(n)), 4.5, "countersink below"))
    out += [("seat_board", "4x30 down into post", *plan(p), 4.5, "countersink above") for p in POST_SCREWS]
    return [(q, u, *(round(float(v), 1) for v in (x, y, d)), t) for q, u, x, y, d, t in out]


def wood():
    """piece, quantity, length, width, thickness, note. Everything not marked stud is 12 mm plywood."""
    s = f.BOARDS["sole"]
    up = catch_frame()["catch_side_left"].BoundingBox()
    return [("bed", 1, BED[3] - BED[2], BED[1] - BED[0], PLY, f"cut {BED[1] - GUIDE[0]:g} x {DESK_EDGE - BED[2]:g} out of both rear corners"),
            ("slide", 1, SLIDE[1] - SLIDE[0], SLIDE[3] - SLIDE[2], PLY, "sand and wax the underside"),
            ("seat_board", 1, SEAT_BOARD[1] - SEAT_BOARD[0], SEAT_BOARD[3] - SEAT_BOARD[2], PLY, ""),
            ("guide", 2, GUIDE[3] - GUIDE[2], GUIDE[1] - GUIDE[0], PLY, ""),
            ("tile strip", 9, 120.0, TILE, PLY, "glue stacks of 4, 3 and 2 layers, cut 3, 4 and 3 blocks off them"),
            ("catch", 2, FRAME[1] - FRAME[0], FRAME[2], PLY, "slots in the upper one"),
            ("sole, from static.py", 1, s[3] - s[2], s[1] - s[0], PLY, "a second sole, the flat bench keeps its own"),
            ("shelf, from static.py", 1, st.SHELF[0], st.SHELF[1], st.SHELF[2], "restraint is checked elsewhere"),
            ("post, stud", 2, round(post_side(POST_Y[1]), 1), 89.0, 38.0, f"top cut at {TILT:.1f} deg, short side {post_side(POST_Y[0]):.1f}"),
            ("catch side, stud", 2, round(up.zlen, 1), 89.0, 38.0, ""),
            ("wedge, stud, from static.py", 2, st.WEDGE_L, 80.0, 38.0, ""),
            ("shelf leg, stud, from static.py", 2, round(float(st.shelf_top()) - st.SHELF[2], 1), 89.0, 38.0, "")]


def summary():
    y = [weight_xy(n)[1] for n in LINES]
    return {
        "status": "CAD and calculation only. Nothing cut, printed, loaded or measured. Unpowered.",
        "world_frame": "as ../bench_fit/static.py, but z = 0 is the top of the bed board. The desk is at z = -12. X: hand Z, Y: to the fingertips, Z up.",
        "world_from_hand": np.round(st.world(90), 6).tolist(), "lines_left_to_right": list(LINES), "slack_lines": list(SLACK),
        "bed_x0_x1_y0_y1": [round(v, 1) for v in BED], "desk_edge_y": round(DESK_EDGE, 1), "clamp_pads_xy": [[round(v, 1) for v in c] for c in CLAMPS], "clamp_opening_mm": "24 plus the desk top",
        "seat_board_tilt_deg": round(TILT, 2), "axle_y_z_run": [AXLE_Y, AXLE_Z], "slide_travel_mm": round(TRAVEL, 1), "weights_above_catch_mm": HANG,
        "catch_tops_z": {k: round(v, 1) for k, v in CATCH.items()}, "weight_line_y": [round(float(min(y)), 1), round(float(max(y)), 1)],
        "shelf": {"unchanged_from": "../bench_fit/static.py", "gap_mm": st.GAP, "legs_stand_on": "the bed, four 4x30 from below", "restraint": "NOT checked here"},
        "friction_guess": FRICTION, "caps_N": CAP, "most_grams": {n: most_grams(n) for n in LINES},
        "share_reaching_the_wrist": {n: [round(share(n, "adverse"), 3), round(share(n, "nominal"), 3)] for n in LINES},
    }


def drawing(name, size, corners=()):
    """1:1 seen from above, origin at the left corner of the edge away from the hand."""
    doc = ezdxf.new()
    doc.units = ezdxf.units.MM
    for layer, color in (("CUT", 7), ("DRILL", 1), ("TEXT", 2), ("MARK", 8)):
        doc.layers.add(layer, color=color)
    m = doc.modelspace()
    m.add_lwpolyline(corners or [(0, 0), (size[0], 0), size, (0, size[1])], close=True, dxfattribs={"layer": "CUT"})
    for _, use, x, y, d, note in (h for h in holes() if h[0] == name):
        m.add_circle((x, y), d / 2, dxfattribs={"layer": "DRILL"})
        m.add_text(f"{use}, {note}", height=2, dxfattribs={"layer": "TEXT"}).set_placement((x + 4, y))
    if name == "seat_board":
        for n in LINES:
            p, d, yaw = seat(n)
            side = np.array([d[1], -d[0], 0]) * TILE / 2
            m.add_lwpolyline([plan(q) for q in (p - side, p + side, p + side + d * TILE, p - side + d * TILE)], close=True, dxfattribs={"layer": "MARK"})
    doc.saveas(HERE / f"{name}.dxf")


def outline(solid_name):
    if solid_name == "bed":
        w, h, a, c = BED[1] - BED[0], BED[3] - BED[2], BED[1] - GUIDE[0], DESK_EDGE - BED[2]
        return [(a, 0), (w - a, 0), (w - a, c), (w, c), (w, h), (0, h), (0, c), (a, c)]
    y = float(np.mean([weight_xy(n)[1] for n in LINES]))
    out, deep = [(0, 0)], FRAME[2] / 2 + 20
    for n in sorted((n for n in LINES if ROW[n] == "lower"), key=lambda n: weight_xy(n)[0]):
        x = weight_xy(n)[0] - FRAME[0]
        out += [(x - SLOT / 2, 0), (x - SLOT / 2, deep), (x + SLOT / 2, deep), (x + SLOT / 2, 0)]
    assert y < 0
    return out + [(FRAME[1] - FRAME[0], 0), (FRAME[1] - FRAME[0], FRAME[2]), (0, FRAME[2])]


def export():
    a = cq.Assembly(name="upright_fixture")
    tone = lambda *c: cq.Color(*c)  # noqa: E731
    for group, c in ((stand(), (0.8, 0.8, 0.82)), (fixed(), (0.75, 0.6, 0.4)), (moving(), (0.95, 0.55, 0.2)), (catch_frame(), (0.6, 0.45, 0.3)), (weights(), (0.55, 0.78, 0.92))):
        for n, s in group.items():
            a.add(s, name=n, color=tone(*c))
    a.add(pin(), name="release_pin", color=tone(0.8, 0.1, 0.1))
    for n in LINES:
        a.add(tube_solid(n), name=f"tube_{n}", color=tone(0.2, 0.5, 0.85))
    a.export(str(HERE / "upright.step"))


def main():
    r = {n: {k: round(v, 3 if k.startswith("share") else 1) if isinstance(v, float) else v for k, v in q.items()} for n, q in routes().items()}
    f.write_csv(HERE / "routes.csv", ["line", *r[LINES[0]]], [[n, *q.values()] for n, q in r.items()])
    f.write_csv(HERE / "holes.csv", ["board", "use", "from_left_mm", "from_rear_mm", "diameter_mm", "note"], holes())
    f.write_csv(HERE / "wood.csv", ["piece", "quantity", "length_mm", "width_mm", "thickness_mm", "note"], [[round(v, 1) if isinstance(v, float) else v for v in q] for q in wood()])
    (HERE / "interface.json").write_text(f.tidy(summary()))
    drawing("bed", None, outline("bed"))
    drawing("slide", (SLIDE[1] - SLIDE[0], SLIDE[3] - SLIDE[2]))
    drawing("seat_board", (SEAT_BOARD[1] - SEAT_BOARD[0], SEAT_BOARD[3] - SEAT_BOARD[2]))
    drawing("catch_upper", None, outline("catch_upper"))
    for n, q in r.items():
        print(n, {k: q[k] for k in ("mouth_x", "tube_mm", "tube_turn_deg", "min_radius_mm", "edge_turn_deg", "bare_mm", "wheel_turn_deg", "share_nominal", "share_adverse", "most_grams")})
    if "--step" in sys.argv or not (HERE / "upright.step").exists():
        export()


if __name__ == "__main__":
    main()
