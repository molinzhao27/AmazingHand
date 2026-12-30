"""One bench for the unpowered upright bottle test: ../upright and ../catch joined, with two slides instead of one. Millimetres.

    python station.py [--step]     writes cut.csv, fasteners.csv, holes.csv, superseded.csv, interface.json and the DXF drawings

Green knob: nine lines go slack, the thumb stays swung under at 36 deg. Red lever: those nine first, then the thumb, in one lift.
World frame of ../upright: z = 0 is the top of the bed, -X the thumb side, +Y to the fingertips.
Routes, wheels, blocks and tubes are those of ../upright. Shelf, fence and collar are those of ../catch.
"""

import sys
from math import asin, cos, degrees, radians, sin
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "upright"), str(HERE.parent / "catch")]

import catch as c  # noqa: E402
import cadquery as cq  # noqa: E402
import ezdxf  # noqa: E402
import numpy as np  # noqa: E402
import upright as u  # noqa: E402

f, st, fx, V, PLY = u.f, u.st, u.fx, u.V, u.PLY
THUMB, FINGERS = "thumb_side", tuple(n for n in u.LINES if n != "thumb_side")
LINES_OF = {"main": FINGERS, "thumb": (THUMB,)}
box = u.b.box

# ---- two slides on the old bed, a rail between them
FRONT, REAR = u.SLIDE[3], u.SLIDE[2]
SLIDES = {"main": (-138.0, 188.0, REAR, FRONT), "thumb": (-188.0, -151.0, REAR, FRONT)}
RAIL = (-150.0, -139.0, u.BED[2] + 0.8, u.POST_Y[0])        # 11 wide
RAIL_H = 11.5                                               # sanded 0.5 lower, the index fork passes over it
THUMB_STOP = (-170.0, -151.0, u.POST_Y[0], u.POST_Y[0] + 30)
TRAVEL = u.TRAVEL
PINS = {"main": (0.0, u.PIN[1]), "thumb": (u.WHEEL_X[THUMB], u.PIN[1])}
PIN_HOLE, PIN_IN_BED = u.PIN[2], 20.0 - PLY                 # M6 x 20: the slide is free once the pin is up by 8,
PIN_LEAST = 5.0                                             # or by 5 where the cord loop under the head holds it up

# ---- gantry over the pins, with the red lever lying on it
LEG_X, LEG_Y = (189.0, 227.0), (-250.0, -161.0)             # a stud on each guide, in front of the clamp pad
BEAM = (-227.0, 227.0, -275.0, -186.0)
BEAM_Z = (124.0, 162.0)                                     # stud lying flat, above the blocks
LEVER = (-290.0, 200.0, PINS["main"][1] - 19, PINS["main"][1] + 19)
LEVER_T, CORD_HOLE = 19.0, 8.0
HINGE = (180.0, PINS["main"][1])                            # a loose 4 x 60 screw. The lever tips about its own right end
HINGE_HOLE, HINGE_PLAY = 9.0, 6.0
TEST_BAR = (-165.0, 165.0, c.AXIS[1] + c.POST[3], c.AXIS[1] + c.POST[3] + 38, 165.0, 254.0)  # stud in front of the collar posts, takes the ten lines while the hand is off
GRIP_X = -260.0                                             # where the hand lifts
PLAY = {"main": (5.0, 2.0), "thumb": (35.0, 5.0)}           # slack of each cord with the lever down, and its tolerance
FULL_LIFT = radians(10.0)
KNOB = (30.0, 12.0)


# ---- release: what a lift does to the pins
def lift_at(which, theta):
    """Height gained by the lever over a pin."""
    return (LEVER[1] - PINS[which][0]) * sin(theta)


def pin_lift(theta=0.0, green=0.0, play=None):
    """Lift of both pins for a lever angle and a pull on the green knob."""
    p = {k: v[0] for k, v in PLAY.items()} | (play or {})
    return {k: max(0.0, max(lift_at(k, theta), green if k == "main" else 0.0) - p[k]) for k in PINS}


def angle_to(which, lift, play):
    return asin((lift + play) / (LEVER[1] - PINS[which][0]))


def hand_rise(theta):
    return (LEVER[1] - GRIP_X) * sin(theta)


# ---- solids
def slide(which, state=0.0):
    x0, x1, y0, y1 = SLIDES[which]
    return box(x0, x1, y0 + state, y1 + state, 0, PLY).cut(u.zcyl(PINS[which][0], PINS[which][1] + state, -1, PLY + 1, PIN_HOLE))


def moving(main=0.0, thumb=0.0):
    """Both slides with their wheels. 0 is held by the pin, TRAVEL is released."""
    at = {"main": main, "thumb": thumb}
    out = {f"slide_{k}": slide(k, s) for k, s in at.items()}
    for k, s in at.items():
        old = u.moving(s)
        out |= {f"{p}_{n}": old[f"{p}_{n}"] for n in LINES_OF[k] for p in ("fork", "wheel")}
    return out


def pins(lift=None):
    x = lift or {}
    return {f"pin_{k}": u.zcyl(*p, PLY - 20 + x.get(k, 0), PLY + x.get(k, 0), 6.0).fuse(u.zcyl(*p, PLY + x.get(k, 0), PLY + 4 + x.get(k, 0), 11.5)) for k, p in PINS.items()}


def bed():
    x0, x1, y0, y1 = u.BED
    s = box(x0, x1, y0, y1, -PLY, 0)
    cuts = [u.zcyl(*p, -PLY - 1, 1, PIN_HOLE) for p in PINS.values()]
    cuts += [u.zcyl(q["head"][0], q["head"][1], -PLY - 1, 1, 4.5) for q in SCREWS if q["through"] == "bed"]
    cuts += [box(*sorted((k * u.GUIDE[0], k * (x1 + 1))), y0 - 1, u.DESK_EDGE, -PLY - 1, 1) for k in (-1, 1)]
    return s.cut(*cuts)


def lever(theta=0.0):
    x0, x1, y0, y1 = LEVER
    s = box(x0, x1, y0, y1, BEAM_Z[1], BEAM_Z[1] + LEVER_T)
    s = s.cut(*(u.zcyl(*p, BEAM_Z[1] - 1, BEAM_Z[1] + LEVER_T + 1, CORD_HOLE) for p in PINS.values()), u.zcyl(*HINGE, BEAM_Z[1] - 1, BEAM_Z[1] + LEVER_T + 1, HINGE_HOLE))
    return s.rotate(V(x1, 0, BEAM_Z[1]), V(x1, 1, BEAM_Z[1]), degrees(theta))


def gantry(theta=0.0):
    z0, z1 = BEAM_Z
    out = {f"gantry_leg_{n}": box(*sorted((k * LEG_X[0], k * LEG_X[1])), *LEG_Y, PLY, z0) for k, n in ((-1, "left"), (1, "right"))}
    out["beam"] = box(*BEAM, z0, z1).cut(*(u.zcyl(*p, z0 - 1, z1 + 1, CORD_HOLE) for p in PINS.values()))
    out["red_lever"] = lever(theta)
    z = z1 + LEVER_T + lift_at("main", theta) + 0.2
    if not theta:
        out["green_knob"] = box(-KNOB[0] / 2, KNOB[0] / 2, PINS["main"][1] - KNOB[0] / 2, PINS["main"][1] + KNOB[0] / 2, z, z + KNOB[1])
    return out


def bottle_catch(raised=True, collar=True, height=c.BOTTLE_H):
    """../catch under names that cannot be mistaken for the catch of the weights."""
    return {f"bottle_{n}": s for n, s in c.solids(raised, height=height, collar=collar).items()}


def weight_catch():
    return {n.replace("catch", "weight_catch"): s for n, s in u.catch_frame().items()}


def stand():
    return {n: s for n, s in u.stand().items() if n not in ("shelf", "leg_left", "leg_right", "bottle")}


def fixed():
    out = u.fixed() | {"bed": bed(), "rail": box(*RAIL, 0, RAIL_H), "thumb_stop": box(*THUMB_STOP, 0, PLY)}
    return out


LANDED = 18.5                                               # the weights stand on their boards after this much of the stroke


def weights(main=0.0, thumb=0.0):
    a, d = u.weights(min(main, LANDED)), u.weights(min(thumb, LANDED))
    return {f"weight_{n}": (d if n == THUMB else a)[f"weight_{n}"] for n in u.LINES}


def everything(main=0.0, thumb=0.0, raised=True, theta=0.0, collar=True):
    lifted = {k: 25.0 for k, s in (("main", main), ("thumb", thumb)) if s}
    held = {k: v for k, v in pins(lifted).items() if k[4:] not in lifted}   # a pulled pin hangs on its cord
    return stand() | fixed() | moving(main, thumb) | held | gantry(theta) | bottle_catch(raised, collar) | weight_catch() | weights(main, thumb)


# ---- every wood screw and every M3 of the wooden parts, once
LENGTH = {"4x16 pan": 16, "4x20 csk": 20, "4x25 csk": 25, "4x30 csk": 30, "4x50 csk": 50, "4x60 csk": 60, "M3x12 button": 12, "M3x20 button": 20, "nail 3x30": 30}
SCREWS = []


def screw(kind, head, way, through, into, step, note=""):
    SCREWS.append({"kind": kind, "head": np.round(np.asarray(head, float), 3), "way": np.asarray(way, float), "through": through, "into": into, "step": step, "note": note})


def _screws():
    up, down = (0, 0, 1), (0, 0, -1)
    n = W3 = u.W[:3, :3]
    side = ((-1, "left"), (1, "right"))
    for k, s in side:
        for y in (120.0, 220.0):
            screw("4x30 csk", (k * 81, y, -PLY), up, "bed", f"wedge_{s}", 1)
        for y in (-165.0, -124.0):
            screw("4x30 csk", (k * u.POST_X, y, -PLY), up, "bed", f"post_{s}", 1)
        for y in (u.GUIDE[2] + 42, u.GUIDE[3] - 10):
            screw("4x50 csk", (k * 212, y, -PLY), up, "bed", f"gantry_leg_{s}", 1, "passes through the guide, holds guide and leg")
        for y in (190.0, 236.0):
            screw("4x30 csk", (k * 126, y, -PLY), up, "bed", f"bottle_leg_{s}", 1)
    for y in (-305.0, -255.0, -205.0):
        screw("4x20 csk", ((RAIL[0] + RAIL[1]) / 2, y, -PLY), up, "bed", "rail", 1, "glue as well")
    for y in (-181.0, -167.0):
        screw("4x20 csk", (-160.5, y, -PLY), up, "bed", "thumb_stop", 1)
    for q in u.LINES:
        screw("4x25 csk", u.world([*u.block_screw(q), u.SEAT_TOP - PLY]), n @ up, "seat_board", f"block_{q}", 2, "glue after aiming")
    for x, y in u.POST_SCREWS:
        screw("4x30 csk", u.world([x, y, u.SEAT_TOP]), W3 @ down, "seat_board", "post_left" if x < 0 else "post_right", 3, "glue as well")
    S, floor = st.world(0), f.STAND_FLOOR
    at = lambda x, y, z: (S @ [x, y, z, 1])[:3]  # noqa: E731
    for k, s in side:
        for y in (-90.0, 10.0):
            screw("4x30 csk", at(k * 81, y, floor), W3 @ down, "sole", f"wedge_{s}", 4)
    for x in (-52.0, 52.0):
        for y in (u.b.BASE_Y[0] + 8, u.b.BASE_Y[1] - 8):
            screw("4x16 pan", at(x, y, floor + u.b.BASE_T), W3 @ down, "stand_base", "sole", 5, "before the printed upright goes on")
    # sub-assembly: shelf, fences, stop
    ax, ay = c.AXIS
    z, i = c.SHELF_Z, c.inside()
    for x in (ax - i - c.FENCE_T / 2, ax + i + c.FENCE_T / 2):
        for y in (180.0, 250.0):
            screw("4x30 csk", (x, y, z - PLY), up, "bottle_shelf", "bottle_fence_left" if x < ax else "bottle_fence_right", 6)
    for x in (ax - 10, ax + 10):
        screw("4x20 csk", (x, ay + i + 9, z - PLY), up, "bottle_shelf", "bottle_front_stop", 6)
    for k, s in side:
        for y, zz, q in ((ay - i - PLY / 2, z + 16.5, "rear"), (ay + i + PLY / 2, z + 23.2, "front")):
            screw("4x30 csk", (ax + k * (i + c.FENCE_T), y, zz), (-k, 0, 0), f"bottle_fence_{s}", f"bottle_fence_{q}", 6)
    for k, s in side:
        for zz in (30.0, 90.0):
            screw("4x30 csk", (k * c.POST[1], ay, zz), (-k, 0, 0), f"bottle_post_{s}", f"bottle_leg_{s}", 7)
        for y in (190.0, 236.0):
            screw("4x30 csk", (k * 130, y, z), down, "bottle_shelf", f"bottle_leg_{s}", 8)
        for y in (ay - 15, ay + 15):
            screw("4x25 csk", (k * c.POST[1], y, c.collar_z() - 9.5), (-k, 0, 0), f"bottle_post_{s}", f"bottle_cleat_{s}", 9)
        screw("nail 3x30", (k * 135.5, ay, c.collar_z() + PLY), down, "bottle_collar", f"bottle_cleat_{s}", 12, "loose in the collar, 3.5 hole")
    for q in u.LINES:
        a = radians(u.aimed(q))
        for x, y in u.fork_screws(q):
            screw("M3x12 button", (x, y, PLY + fx.FORK[3]), down, f"fork_{q}", "slide_thumb" if q == THUMB else "slide_main", 10, "before its wheel")
        across = np.array([cos(a), sin(a), 0])
        screw("M3x20 button", np.array([u.WHEEL_X[q], u.AXLE_Y, u.AXLE_Z]) + across * fx.FORK[2] / 2, -across, f"wheel_{q}", f"fork_{q}", 10, "axle. Fit forks from the thumb side on, each axle before the next fork")
    for k, s in side:
        for y in (-238.0, -200.0):
            screw("4x60 csk", (k * 208, y, BEAM_Z[1]), down, "beam", f"gantry_leg_{s}", 11)
    screw("4x60 csk", (*HINGE, BEAM_Z[1] + LEVER_T + HINGE_PLAY), down, "red_lever", "beam", 12, f"loose hinge, head and washer {HINGE_PLAY:g} above the lever")
    y = float(np.mean([u.weight_xy(q)[1] for q in u.LINES]))
    for k, s in side:
        for dy in (-25.0, 25.0):
            screw("4x30 csk", (k * (u.FRAME[1] - 19), y + dy, u.CATCH["upper"]), down, "weight_catch_upper", f"weight_catch_side_{s}", 13)
            screw("4x30 csk", (k * (u.FRAME[1] - 19), y + dy, u.CATCH["lower"] - PLY), up, "weight_catch_lower", f"weight_catch_side_{s}", 13)


_screws()
# when each solid arrives. The driver only has to miss what is already there
ARRIVES = {"bed": 1, "wedge": 1, "post": 1, "guide": 1, "gantry_leg": 1, "bottle_leg": 1, "rail": 1, "thumb_stop": 1, "block": 2, "seat_board": 2, "sole": 4, "stand_base": 5, "upright_slotted": 5.5,
           "wrist_comb": 5.5, "sheath": 5.5, "cap": 5.5, "bottle_shelf": 6, "bottle_fence": 6, "bottle_front": 6, "bottle_post": 7, "bottle_cleat": 9, "slide": 10, "fork": 10, "wheel": 10.5, "beam": 11,
           "pin": 12, "red_lever": 12, "green_knob": 12, "bottle_plate": 12, "bottle_ladder": 12, "bottle_collar": 12, "bottle_strip": 12, "weight_catch": 13, "weight": 14}


def arrives(name):
    return ARRIVES[max((k for k in ARRIVES if name.startswith(k)), key=len)]


# ---- cutting list. Every wooden piece of the station, once
def cut_list():
    """id, piece, quantity, length, width, thickness, stock, where from, note"""
    side = c.LEG
    s = f.BOARDS["sole"]
    i, h = c.inside(), c.plate_half()
    w = lambda q: (q[1] - q[0], q[3] - q[2])  # noqa: E731
    return [
        ("A1", "bed", 1, u.BED[3] - u.BED[2], u.BED[1] - u.BED[0], 12, "ply 12", "changed", f"cut {u.BED[1] - u.GUIDE[0]:g} x {u.DESK_EDGE - u.BED[2]:g} out of both rear corners. New holes"),
        ("A2", "main slide", 1, *w(SLIDES["main"]), 12, "ply 12", "new", "nine forks. Wax the underside and both ends"),
        ("A3", "thumb slide", 1, SLIDES["thumb"][3] - SLIDES["thumb"][2], SLIDES["thumb"][1] - SLIDES["thumb"][0], 12, "ply 12", "new", "one fork. Wax the underside and both long edges"),
        ("A4", "rail between the slides", 1, RAIL[3] - RAIL[2], RAIL[1] - RAIL[0], RAIL_H, "ply 12", "new", "sand it 0.5 thinner than the slides, the index fork passes over it"),
        ("A5", "thumb stop", 1, THUMB_STOP[3] - THUMB_STOP[2], THUMB_STOP[1] - THUMB_STOP[0], 12, "ply 12", "new", ""),
        ("A6", "guide", 2, u.GUIDE[3] - u.GUIDE[2], u.GUIDE[1] - u.GUIDE[0], 12, "ply 12", "upright", ""),
        ("A7", "seat board", 1, u.SEAT_BOARD[1] - u.SEAT_BOARD[0], u.SEAT_BOARD[3] - u.SEAT_BOARD[2], 12, "ply 12", "upright", ""),
        ("A8", "tile strip", 9, 120, u.TILE, 12, "ply 12", "upright", "glue stacks of 4, 3 and 2 layers, cut 3, 4 and 3 blocks off them"),
        ("A9", "sole", 1, s[3] - s[2], s[1] - s[0], 12, "ply 12", "upright", "a second sole, the flat bench keeps its own"),
        ("B1", "weight catch board", 2, u.FRAME[1] - u.FRAME[0], u.FRAME[2], 12, "ply 12", "upright", "slots in the upper one"),
        ("C1", "bottle shelf", 1, c.SHELF[1] - c.SHELF[0], c.SHELF[3] - c.SHELF[2], 12, "ply 12", "catch", "the only shelf"),
        ("C2", "collar", 1, 290, 114, 12, "ply 12", "catch", "64 hole"),
        ("C3", "collar post", 2, c.POST_TOP, c.POST[3] - c.POST[2], 12, "ply 12", "catch", ""),
        ("C4", "rear fence", 1, 2 * i, round(c.FENCE_H - 5, 1), 12, "ply 12", "catch", ""),
        ("C5", "front fence", 1, 2 * i, round(c.FENCE_H - 18, 1), 12, "ply 12", "catch", ""),
        ("C6", "front stop", 1, 40, 18, 11.5, "ply 12", "catch", "sand to 11.5 thick"),
        ("D1", "green knob", 1, KNOB[0], KNOB[0], KNOB[1], "ply 12", "new", "3 hole in the middle. Paint it green"),
        ("C7", "plate", 1, 2 * h, 2 * h, 6, "ply 6", "catch", "wax the edges"),
        ("C8", "puck", 4, 10, 6, 6, "ply 6", "catch", "glue under the plate corners"),
        ("C9", "reading strip", 2, 80, 20, 6, "ply 6", "catch", "glue on the collar, trim one"),
        ("A10", "seat board post", 2, round(u.post_side(u.POST_Y[1]), 1), 89, 38, "stud", "upright", f"top cut at {u.TILT:.1f} deg, short side {u.post_side(u.POST_Y[0]):.1f}"),
        ("A11", "wedge", 2, st.WEDGE_L, 80, 38, "stud", "upright", f"both from one 265 long piece, slanted cut from 0 to {st.WEDGE_L * np.tan(radians(u.TILT)):.0f}"),
        ("B2", "weight catch side", 2, round(u.CATCH["upper"] - PLY - u.CATCH["lower"], 1), 89, 38, "stud", "upright", ""),
        ("C10", "bottle shelf leg", 2, round(side, 1), 89, 38, "stud", "catch", "139.9 - 0.3 - plate - puck - shelf, measured"),
        ("D2", "gantry leg", 2, BEAM_Z[0] - PLY, 89, 38, "stud", "new", "stands on the guide"),
        ("D3", "gantry beam", 1, BEAM[1] - BEAM[0], 89, 38, "stud", "new", "lies flat"),
        ("T1", "test bar", 1, TEST_BAR[1] - TEST_BAR[0], 89, 38, "stud", "new", "leftover. Takes the ten lines while the hand is off"),
        ("D4", "red lever", 1, LEVER[1] - LEVER[0], LEVER[3] - LEVER[2], LEVER_T, "batten 19x38", "new", "paint it red"),
        ("C11", "side fence", 2, 2 * i + PLY + 18, round(c.FENCE_H, 1), c.FENCE_T, "batten 19x38", "catch", "rip to height"),
        ("C12", "cleat", 2, 60, 19, 19, "batten 19x38", "catch", "split one 60 long piece"),
    ]


SUPERSEDED = [  # what must not be cut or counted again
    ("upright/bed.dxf", "bed", "A1", "holes for rail, thumb stop, second pin and gantry are missing"),
    ("upright/slide.dxf", "single slide 376 x 105", "A2 + A3", "lets go of the thumb together with the fingers"),
    ("upright/holes.csv", "all holes", "holes.csv", "fork pilots were measured from the single slide"),
    ("upright/wood.csv", "shelf 290 x 89 and legs 127.9", "C1 + C10", "too high under the lowering plate"),
    ("upright/wood.csv", "everything else", "cut.csv", "same pieces, already in this list"),
    ("upright/README.md", "four 4 x 20 guide screws", "4 x 50", "now reach the gantry legs as well"),
    ("upright/README.md", "twenty M3 x 16 fork screws", "M3 x 12", "16 ends level with the underside of a 12 mm slide and scrapes in thinner ply"),
    ("catch/parts.csv", "all wood", "C1 to C12", "same pieces, already in this list"),
    ("bench_fit/static.py", "shelf, legs", "C1 + C10", "first idea without a lowering plate"),
]


# ---- one 610 x 1220 sheet of 12 mm ply, 3 per cut, found by nest_search.py: id, x, y, size x, size y
SHEET = (610.0, 1220.0)
NEST = [
    ("A1", 0, 0, 582.8, 450), ("A9", 0, 453, 267, 200), ("B1", 0, 656, 100, 504), ("A2", 270, 453, 326, 105), ("A7", 270, 561, 230, 102), ("C1", 103, 666, 290, 140),
    ("B1", 103, 809, 504, 100), ("C3", 103, 912, 365, 60), ("C3", 103, 975, 365, 60), ("C2", 471, 912, 114, 290), ("A8", 103, 1038, 24, 120), ("A8", 396, 666, 24, 120),
    ("A8", 0, 1163, 120, 24), ("A8", 130, 1038, 24, 120), ("A3", 423, 666, 105, 37), ("A8", 585.8, 0, 24, 120), ("A6", 531, 561, 36, 110), ("A8", 585.8, 123, 24, 120),
    ("A8", 0, 1190, 120, 24), ("A4", 531, 674, 11, 131), ("C5", 585.8, 246, 10.3, 85), ("A6", 157, 1038, 36, 110), ("C4", 503, 561, 23.3, 85), ("A8", 570, 561, 24, 120),
    ("A8", 545, 684, 24, 120), ("D1", 572, 684, 30, 30), ("C6", 585.8, 334, 18, 40), ("A5", 123, 1161, 19, 30),
]


def small_parts():
    n = len(u.LINES)
    return [("M6x20 bolt", 2, "release pins. One cord looped round each shank, tight under the head"), ("M6 washer", 2, "one on top of the thumb cord, one spare"), ("M5 washer", 1, "under the head of the hinge screw"),
            ("2 mm braided cord", 1, "0.6 m, two pin cords of about 250 with knots"), ("printed fork", n, "same file as ../fixture/stl/fork.stl. Move them over if you have them"),
            ("printed wheel", n, "same file as ../fixture/stl/wheel.stl"), ("PTFE tube 2 x 1", 1, "3.1 m, cuts in ../upright/routes.csv"), ("0.5 mm braid", n, "one line each, from the hand kit"),
            ("500 ml bottle with sand", n, "weighed, cord included"), ("clamp", 2, "opens to 24 plus the desk top"), ("index card", 15, "ladder and go card, ../catch/gauges.pdf")]


def fastener_rows():
    out = {}
    for q in SCREWS:
        k = out.setdefault(q["kind"], {})
        key = "axle" if q["through"].startswith("wheel") else f"{q['through'].split('_thumb')[0] if q['through'].startswith('fork') else q['through']}"
        key = "fork" if q["through"].startswith("fork") else key
        k[key] = k.get(key, 0) + 1
    return [(k, sum(v.values()), " + ".join(f"{a.replace('_', ' ')} {b}" for a, b in v.items())) for k, v in sorted(out.items())]


# ---- drawings: a plate, its lower left corner, and two directions in its plane
def plates():
    x, y = np.eye(3)[:2]
    W3, z = u.W[:3, :3], np.eye(3)[2]
    flat = lambda r: (np.array([r[0], r[2], 0.0]), x, y, r[1] - r[0], r[3] - r[2])  # noqa: E731
    sy = c.AXIS[1]
    s = st.world(0)
    b0 = f.BOARDS["sole"]
    return {
        "bed": flat(u.BED), "main_slide": flat(SLIDES["main"]), "thumb_slide": flat(SLIDES["thumb"]),
        "seat_board": (u.world([u.SEAT_BOARD[0], u.SEAT_BOARD[2], u.SEAT_TOP]), W3 @ x, W3 @ y, u.SEAT_BOARD[1] - u.SEAT_BOARD[0], u.SEAT_BOARD[3] - u.SEAT_BOARD[2]),
        "sole": ((s @ [b0[0], b0[2], b0[4], 1])[:3], W3 @ x, W3 @ y, b0[1] - b0[0], b0[3] - b0[2]),
        "bottle_shelf": flat((c.SHELF[0], c.SHELF[1], sy + c.SHELF[2], sy + c.SHELF[3])), "collar": flat((-145, 145, sy - 50, sy + 64)),
        "collar_post": (np.array([0, sy + c.POST[2], 0]), y, z, 60.0, c.POST_TOP), "beam": flat(BEAM), "red_lever": flat(LEVER),
        "weight_catch_upper": flat((u.FRAME[0], u.FRAME[1], _wy() - 50, _wy() + 50)), "weight_catch_lower": flat((u.FRAME[0], u.FRAME[1], _wy() - 50, _wy() + 50)),
        "side_fence": (np.array([0, c.AXIS[1] - c.inside() - PLY, c.SHELF_Z]), y, z, 2 * c.inside() + PLY + 18, c.FENCE_H),
    }


def _wy():
    return float(np.mean([u.weight_xy(q)[1] for q in u.LINES]))


NAME = {"slide_main": "main_slide", "slide_thumb": "thumb_slide", "bottle_collar": "collar", "bottle_post_left": "collar_post", "bottle_fence_left": "side_fence"}


def holes():
    """plate, use, from left, from rear or bottom, diameter, note. Seen from above with the hand end up."""
    p, out = plates(), []

    def add(plate, use, at, d, note):
        o, a, b, *_ = p[plate]
        q = np.asarray(at, float) - o
        out.append((plate, use, round(float(q @ a), 1) + 0.0, round(float(q @ b), 1) + 0.0, d, note))
    for q in SCREWS:
        t = NAME.get(q["through"], q["through"])
        if t in p and q["kind"] != "4x16 pan":
            d = {"nail 3x30": 3.5}.get(q["kind"], HINGE_HOLE if t == "red_lever" else 4.5)
            below = float(q["way"] @ np.cross(p[t][1], p[t][2])) > 0.5
            sink = "" if "nail" in q["kind"] or t == "red_lever" else ", countersink outside" if t in ("collar_post", "side_fence") else f", countersink {'below' if below else 'above'}"
            add(t, f"{q['kind'].split()[0]} into {q['into'].replace('_left', '').replace('_right', '').replace('_', ' ')}", q["head"], d, "through" + sink)
        i = NAME.get(q["into"], q["into"])
        if q["kind"].startswith("M3x12"):
            add(i, f"{q['through'].replace('_', ' ')}", q["head"], 2.5, "pilot 8 deep from above")
        elif i == "sole" and q["kind"] == "4x16 pan":
            add(i, "stand base", q["head"], 2.5, "pilot 10 deep from above")
    for k, (x, y) in PINS.items():
        for plate in ("bed", f"{k}_slide"):
            add(plate, f"{k} pin", (x, y, 0), PIN_HOLE, "drill slide and bed together")
        add("beam", f"{k} pin cord", (x, y, 0), CORD_HOLE, "through, round both edges")
        add("red_lever", f"{k} pin cord", (x, y, 0), CORD_HOLE, "through, round both edges")
    add("collar", "cap", (*c.AXIS, 0), 2 * c.HOLE, "hole saw")
    return out


def outline(plate):
    o, a, b, w, h = plates()[plate]
    if plate == "bed":
        return u.outline("bed")
    if plate == "weight_catch_upper":
        return u.outline("catch_upper")
    return [(0, 0), (w, 0), (w, h), (0, h)]


def sheet():
    """Cutting layout of the plywood sheet."""
    doc = ezdxf.new()
    doc.units = ezdxf.units.MM
    doc.layers.add("SHEET", color=8), doc.layers.add("CUT", color=7), doc.layers.add("TEXT", color=2)
    m, names = doc.modelspace(), {q[0]: q[1] for q in cut_list()}
    for i, x, y, a, b in [("SHEET", 0, 0, *SHEET), *NEST]:
        m.add_lwpolyline([(x, y), (x + a, y), (x + a, y + b), (x, y + b)], close=True, dxfattribs={"layer": "SHEET" if i == "SHEET" else "CUT"})
        if i in names:
            m.add_text(f"{i} {names[i]}", height=5, rotation=90 if b > a else 0, dxfattribs={"layer": "TEXT"}).set_placement((x + (8 if b > a else 3), y + 3))
    doc.saveas(HERE / "sheet.dxf")


def drawing(plate):
    """1:1 DXF."""
    doc = ezdxf.new()
    doc.units = ezdxf.units.MM
    for layer, color in (("CUT", 7), ("DRILL", 1), ("TEXT", 2), ("MARK", 8)):
        doc.layers.add(layer, color=color)
    m = doc.modelspace()
    m.add_lwpolyline(outline(plate), close=True, dxfattribs={"layer": "CUT"})
    m.add_text(f"STATION {plate.replace('_', ' ')}. Hand end up, seen from above", height=4, dxfattribs={"layer": "TEXT"}).set_placement((0, -9))
    for _, use, x, y, d, note in (h for h in holes() if h[0] == plate):
        m.add_circle((x, y), d / 2, dxfattribs={"layer": "DRILL"})
        m.add_text(f"{use}, {note}", height=2, dxfattribs={"layer": "TEXT"}).set_placement((x + 5, y))
    if plate == "seat_board":
        for n in u.LINES:
            p, d, _ = u.seat(n)
            s = np.array([d[1], -d[0], 0]) * u.TILE / 2
            m.add_lwpolyline([u.plan(q) for q in (p - s, p + s, p + s + d * u.TILE, p - s + d * u.TILE)], close=True, dxfattribs={"layer": "MARK"})
    if plate == "bed":
        for r in (RAIL, THUMB_STOP, *SLIDES.values()):
            q = [(r[0] - u.BED[0], r[2] - u.BED[2]), (r[1] - u.BED[0], r[2] - u.BED[2]), (r[1] - u.BED[0], r[3] - u.BED[2]), (r[0] - u.BED[0], r[3] - u.BED[2])]
            m.add_lwpolyline(q, close=True, dxfattribs={"layer": "MARK"})
    doc.saveas(HERE / f"{plate}.dxf")


DRAWN = ("bed", "main_slide", "thumb_slide", "seat_board", "sole", "bottle_shelf", "collar", "beam", "red_lever", "weight_catch_upper")


def interface():
    return {
        "status": "CAD and calculation only. Nothing cut, printed, loaded or measured. Unpowered. No bottle load is authorised, 530 g least of all.",
        "frame": "world frame of ../upright", "slides_x0_x1_y0_y1_held": {k: np.round(v, 1).tolist() for k, v in SLIDES.items()}, "lines": {k: list(v) for k, v in LINES_OF.items()},
        "travel_mm": round(TRAVEL, 1), "pins_xy": {k: np.round(v, 1).tolist() for k, v in PINS.items()},
        "handles": {"green knob": "main pin only", "red lever": "main pin, then thumb pin. No handle pulls the thumb pin alone"},
        "cord_slack_mm": {k: {"set": a, "tolerance": b} for k, (a, b) in PLAY.items()}, "lever_lift_at_the_grip_mm": round(hand_rise(FULL_LIFT)),
        "thumb_return": "The thumb is pulled to its 36 deg seat by its own weight only. The return elastic must give way to that weight and must still open the slack line. Not modelled here",
        "bottle_axis_xy": np.round(c.AXIS, 2).tolist(), "plate_top_raised_lowered_z": [round(c.DOWN_Z + 3, 2), round(c.DOWN_Z, 2)], "weights": "weights.json"}


def new_parts():
    a = cq.Assembly(name="station_new_parts")
    tone = {"slide": (0.95, 0.75, 0.45), "red": (0.85, 0.15, 0.1), "green": (0.2, 0.6, 0.3), "pin": (0.8, 0.1, 0.1)}
    g = gantry() | pins() | {k: v for k, v in moving().items() if k.startswith("slide")} | {k: v for k, v in fixed().items() if k in ("bed", "rail", "thumb_stop") or k.startswith("guide")}
    for n, s in g.items():
        a.add(s, name=n, color=cq.Color(*tone.get(n.split("_")[0], (0.75, 0.6, 0.4))))
    a.export(str(HERE / "new_parts.step"))


def main():
    f.write_csv(HERE / "cut.csv", ["id", "piece", "quantity", "length_mm", "width_mm", "thickness_mm", "stock", "from", "note"], [[round(v, 1) if isinstance(v, float) else v for v in q] for q in cut_list()])
    f.write_csv(HERE / "fasteners.csv", ["item", "quantity", "where"], fastener_rows() + small_parts())
    f.write_csv(HERE / "holes.csv", ["plate", "use", "from_left_mm", "from_rear_or_bottom_mm", "diameter_mm", "note"], holes())
    f.write_csv(HERE / "superseded.csv", ["do_not_use", "what", "use_instead", "why"], SUPERSEDED)
    (HERE / "interface.json").write_text(f.tidy(interface()))
    for n in DRAWN:
        drawing(n)
    sheet()
    if "--step" in sys.argv:
        new_parts()
    for q in fastener_rows():
        print(*q)


if __name__ == "__main__":
    main()
