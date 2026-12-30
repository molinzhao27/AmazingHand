"""Rack, comb deck and hand stand on one bench: three flat boards and eight wood blocks. Millimetres. Unpowered.

    python fit.py      writes lines.csv, holes.csv, blocks.csv, three DXF drawings and interface.json

Hand frame as in ../wrist: +X little side, +Y to the fingertips, +Z back of the hand, wrist face y = 0.
Every rack, tube and stand number is read from the files of those folders. Only the wood is new.
"""

import csv
import json
import os
import re
import sys
from math import acos, atan2, degrees, pi
from pathlib import Path

HERE = Path(__file__).resolve().parent
GRIP, HW, PERSONAL = HERE.parent, HERE.parents[1], HERE.parents[2]
os.environ.setdefault("HAND_OUT", str(PERSONAL / "out"))  # read-only part cache, point it at a checkout that has one
for _k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "VECLIB_MAXIMUM_THREADS"):
    os.environ.setdefault(_k, "1")
sys.path[:0] = [str(HERE), *(str(GRIP / d) for d in ("rack", "wrist", "equalizer")), str(PERSONAL)]

import cadquery as cq  # noqa: E402
import ezdxf  # noqa: E402
import numpy as np  # noqa: E402
from cadquery.occ_impl.shapes import setThreads  # noqa: E402

setThreads(1)  # one thread per process, so three checks use three cores

import build as rack_build  # noqa: E402  ../rack
import parts as wp  # noqa: E402  ../wrist
import rack as rk  # noqa: E402
import route as wr  # noqa: E402

b = wp.b  # hardware/bench
V = cq.Vector


def rows(path):
    with path.open() as f:
        return list(csv.DictReader(f))


PORTS = {r["line"]: r for r in rows(GRIP / "rack/ports.csv")}
OLD = {r["tube"]: r for r in rows(GRIP / "wrist/lines.csv")}
WRIST = json.loads((GRIP / "wrist/interface.json").read_text())
EQ = json.loads((GRIP / "equalizer/interface.json").read_text())
TARGET = json.loads((GRIP / "target.json").read_text())
C = wr.load()

# ---- the rack in the hand frame. The equalizer faces go on the plane the tube lengths were drawn from
SHIFT = np.array([C["rack"]["x_offset"], WRIST["rack"]["tube_exit_face_y"] - float(PORTS["index_flex"]["front_face_y_mm"]),
                  -rk.LINE_Z - C["rack"]["line_below_hand_axis"]])
AXIS = b.AXIS_H + b.BASE_T  # hand axis above the underside of the printed stand

# ---- wood
BOARD = rk.BASE_T
STAND_FLOOR = -AXIS
DESK = STAND_FLOOR - BOARD
BASE_TOP, DECK_TOP = float(SHIFT[2]), WRIST["deck"]["top"]
STUD = (38.0, 89.0)  # a 2x4 offcut, cut across. The cut length is the height
FRONT = WRIST["deck"]["must_end_before_y"]
BOARDS = {  # x0, x1, y0, y1, top
    "base": (rk.BASE_XY[0], rk.BASE_XY[1], rk.BASE_XY[2] + SHIFT[1], FRONT, BASE_TOP),
    "deck": (-135.0, 135.0, -222.0, FRONT, DECK_TOP),
    "sole": (-100.0, 100.0, -175.0, 92.0, STAND_FLOOR),
}
REAR_Y, MID_Y = -196.0 + SHIFT[1], 241.0 + SHIFT[1]
BLOCKS = {}  # name: x, y of the centre, size x, size y, bottom, top
for _s, _n in ((-1, "left"), (1, "right")):
    BLOCKS[f"A_rear_{_n}"] = (_s * 145.0, REAR_Y, STUD[1], STUD[0], DESK, BASE_TOP - BOARD)
    BLOCKS[f"A_middle_{_n}"] = (_s * 145.0, MID_Y, STUD[1], STUD[0], DESK, BASE_TOP - BOARD)
    BLOCKS[f"B_front_{_n}"] = (_s * 66.0, FRONT - STUD[1] / 2, *STUD, STAND_FLOOR, BASE_TOP - BOARD)
    BLOCKS[f"C_deck_{_n}"] = (_s * 105.0, -135.5, *STUD, BASE_TOP, DECK_TOP - BOARD)

# ---- screws: 4 x 30 countersunk between boards and blocks, 4 x 16 pan head for the combs and the printed stand
CSK = dict(d=4.0, length=30.0, head=8.0, clear=4.5)
PAN = dict(d=4.0, length=16.0, head=8.0, head_h=3.0, pilot=2.5, pilot_deep=10.0)
SCREWS = []  # board or part under the head, wood it bites, x, y, z of the head face, direction, kind


def _pair(board, into, x, ys, z, way):
    for s, n in ((-1, "left"), (1, "right")):
        SCREWS.extend((board, f"{into}_{n}", s * x, y, z, way, "csk") for y in ys)


for _x in (116.5, 176.0):  # between the tubes, so they stay in reach
    _pair("base", "A_rear", _x, (REAR_Y,), BASE_TOP, -1)
    _pair("base", "A_middle", _x, (MID_Y,), BASE_TOP, -1)
_pair("base", "B_front", 66.0, (-150.0, -105.0), BASE_TOP, -1)
_pair("sole", "B_front", 66.0, (-160.0, -95.0), DESK, 1)
_pair("base", "C_deck", 105.0, (-150.0, -120.0), BASE_TOP - BOARD, 1)
_pair("deck", "C_deck", 105.0, (-168.0, -103.0), DECK_TOP, -1)
SCREWS += [(r["part"], "deck", float(r["hand_x"]), float(r["hand_y"]), DECK_TOP + wp.FOOT_T, -1, "pan")
           for r in rows(GRIP / "wrist/deck.csv") if r["part"].startswith("comb")]
SCREWS += [("stand_base", "sole", x, y, STAND_FLOOR + b.BASE_T, -1, "pan") for x in (-52.0, 52.0) for y in (b.BASE_Y[0] + 8, b.BASE_Y[1] - 8)]

CLAMPS = [(-179.0, REAR_Y), (-179.0, MID_Y)]  # pad centres on top of the base, over the blocks. Or the same on the right


def box(x0, x1, y0, y1, z0, z1):
    return b.box(x0, x1, y0, y1, z0, z1)


def zcyl(x, y, z0, z1, d):
    z0, z1 = sorted((z0, z1))
    return cq.Solid.makeCylinder(d / 2, z1 - z0, V(x, y, z0))


def holes():
    """Every hole in the three boards: board, use, x, y, diameter, note. The 36 old rack holes keep their places."""
    out = []
    for use, x, y, d in rk.base_holes():
        out.append(("base", use, x + SHIFT[0], y + SHIFT[1], d, "through" if d > 5 else f"through, {rk.CBORE[0]:g} x {rk.CBORE[1]:g} counterbore below"))
    for board, into, x, y, _, way, kind in SCREWS:
        if kind == "csk":
            out.append((board, f"screw to {into}", x, y, CSK["clear"], f"through, countersink {'above' if way < 0 else 'below'}"))
        else:
            out.append((into, f"pilot for {board}", x, y, PAN["pilot"], f"{PAN['pilot_deep']:g} deep from above"))
    return out


def board(name):
    x0, x1, y0, y1, top = BOARDS[name]
    s, cuts = box(x0, x1, y0, y1, top - BOARD, top), []
    for where, _, x, y, d, note in holes():
        if where != name:
            continue
        if "deep" in note and "through" not in note:
            cuts.append(zcyl(x, y, top - PAN["pilot_deep"], top + 1, d))
            continue
        cuts.append(zcyl(x, y, top - BOARD - 1, top + 1, d))
        if "counterbore" in note:
            cuts.append(zcyl(x, y, top - BOARD - 1, top - BOARD + rk.CBORE[1], rk.CBORE[0]))
        if "countersink" in note:
            h, r = CSK["head"] / 2 + 0.25, CSK["head"] / 2 + 0.25
            z, way = (top, V(0, 0, -1)) if "above" in note else (top - BOARD, V(0, 0, 1))
            cuts.append(cq.Solid.makeCone(r, 0, h, V(x, y, z), way))
    return s.cut(*cuts)


def block(name):
    x, y, w, l, z0, z1 = BLOCKS[name]
    return box(x - w / 2, x + w / 2, y - l / 2, y + l / 2, z0, z1)


def screw(row):
    _, _, x, y, z, way, kind = row
    if kind == "csk":
        shank = zcyl(x, y, z, z + way * CSK["length"], CSK["d"])
        return shank.fuse(cq.Solid.makeCone(CSK["head"] / 2, 0, CSK["head"] / 2, V(x, y, z), V(0, 0, way)))
    return zcyl(x, y, z, z + way * PAN["length"], PAN["d"]).fuse(zcyl(x, y, z, z - way * PAN["head_h"], PAN["head"]))


def rack_solids(state=0.0, phi=75.0, moving_only=False):
    """The rack on the bench. Its box for each equalizer is replaced by the real unit. moving_only leaves the sled and its load."""
    import equalizer as eq
    out, unit = {}, eq.place(0.0)
    at = lambda s, x=0, y=0, z=0: s.moved(cq.Location(V(*(SHIFT + [x, y, z]))))  # noqa: E731
    for name, _, _, on_sled, s, loc in rack_build.placed(state, phi):
        if moving_only and not on_sled:
            continue
        if name != "base" and not re.fullmatch(r"equalizer_\d+", name):
            out[name] = at(s.val().moved(loc))
    for q in [] if moving_only else rk.LANES:
        if q["channel"] in rk.LONG:
            cx, m = rk.eq_place(q)
            for n, s in unit.items():
                out[f"equalizer_{q['lane']}_{n}"] = at(s if m > 0 else eq.mirrored(s), cx, rk.EQ_Y0, rk.DECK_Z + rk.EQ_LIFT)
    return out


def wood():
    return {**{n: board(n) for n in BOARDS}, **{n: block(n) for n in BLOCKS}}


def seat_y(name):
    return float(PORTS[name]["sheath_end_y_mm"]) + SHIFT[1]


def face_y(name):
    return float(PORTS[name]["front_face_y_mm"]) + SHIFT[1]


def path(name, step=0.25):
    lo, hi = seat_y(name), C["lines"][name]["stop_y"]
    return wr.at(C, name, np.linspace(lo, hi, round((hi - lo) / step) + 1))


def tubes():
    """New tube table. Bends come from the unchanged fan, lengths from the real seat of each line."""
    bend, out = wr.table(C), {}
    for name, row in bend.items():
        p = PORTS[name]
        here = np.array([float(p["x_mm"]), float(p["z_mm"])]) + SHIFT[[0, 2]]
        if not np.allclose(here, wr.ends(C, name)[0], atol=1e-6) or not np.allclose(
                [float(p["wrist_x_mm"]), float(p["wrist_z_mm"]), float(p["wrist_stop_y_hand_mm"])], [*C["lines"][name]["wrist_xz"], row["stop_y"]]):
            raise ValueError(f"{name}: ports.csv and wrist/inputs.json disagree")
        length = float(np.linalg.norm(np.diff(path(name), axis=0), axis=1).sum())
        scale = length / row["tube_mm"]
        out[name] = {
            "order": row["order"], "command": row["command"], "lane": int(p["lane"]), "seated_in": p["seated_in"],
            "rack_x": round(float(here[0]), 2), "above_desk": round(float(here[1]) - DESK, 1), "seat_end_y": seat_y(name), "face_y": face_y(name),
            "seat_depth": round(face_y(name) - seat_y(name), 2), "straight_after_face": round(wr.stations(C)["fan_start"] - face_y(name), 2),
            "wrist_x": row["wrist_xz"][0], "wrist_z": row["wrist_xz"][1], "stop_y": row["stop_y"],
            "tube_mm": round(length, 1), "change_mm": round(length - row["tube_mm"], 2) + 0.0, "rough_cut_mm": int(OLD[name]["rough_cut_mm"]),
            "wrap_deg": round(row["wrap_deg"], 1), "min_radius_mm": round(row["min_radius_mm"]),
            "hand_share_nominal": row["hand_share_nominal"], "hand_share_adverse": row["hand_share_adverse"],
            "squash_mm_nominal": round(row["squash_mm_nominal"] * scale, 3), "squash_mm_adverse": round(row["squash_mm_adverse"] * scale, 3)}
    return out


def tube_solid(name, last=None):
    return wp.tube_solid(C, name, first=seat_y(name), last=last)


def insertion_bow(depth):
    """Sideways bow that shortens a tube by `depth` between the rack face and the rear comb, and its tightest radius."""
    span = (WRIST["combs_y"]["rear"] - wp.COMB_T / 2) - max(face_y(n) for n in PORTS)
    bow = 2 * np.sqrt(depth * span) / pi
    return dict(free_span_mm=round(float(span), 1), bow_mm=round(float(bow), 1), least_radius_mm=round(float(1 / (bow / 2 * (2 * pi / span) ** 2)), 1))


# ---- gravity
DOWN = np.array(TARGET["axis_down"]) / np.linalg.norm(TARGET["axis_down"])


def about_x(a):
    c, s = np.cos(np.radians(a)), np.sin(np.radians(a))
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def off_target(turn=0.0, tilt=0.0):
    """Angle between real gravity and the bottle axis. `turn` is the hand on its square bolts, `tilt` lifts the finger end."""
    world = about_x(tilt) @ b.about_y(turn)[:3, :3]
    return degrees(acos(np.clip((world @ DOWN) @ [0, 0, -1], -1, 1)))


def best_tilt(turn=90.0):
    d = b.about_y(turn)[:3, :3] @ DOWN
    return degrees(atan2(-d[1], -d[2]))


def gravity():
    tilt = best_tilt()
    return {"target_axis_down_hand": DOWN.round(4).tolist(),
            "flat_bench": {"gravity_in_hand_frame": [0, 0, -1], "off_target_deg": round(off_target(), 1), "matches": False},
            "little_side_down_on_the_stand": {"hand_turn_deg": 90, "off_target_deg": round(off_target(90), 1), "tube_fan": "collides, see ../wrist"},
            "separate_static_fixture": {"hand_turn_deg": 90, "finger_end_up_deg": round(tilt, 2), "off_target_deg": round(off_target(90, tilt), 2)}}


# ---- files
def tidy(data):
    return re.sub(r"\[\s+([-\d.,\s]+?)\s+\]", lambda m: "[" + " ".join(m[1].split()) + "]", json.dumps(data, indent=1)) + "\n"


def write_csv(path, head, data):
    with path.open("w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(head)
        w.writerows(data)


def hole_rows():
    out = []
    for name, use, x, y, d, note in holes():
        x0, _, y0, _, _ = BOARDS[name]
        out.append([name, use, *(round(v, 2) + 0.0 for v in (x, y, x - x0, y - y0, d)), note])
    return out


def block_rows():
    out = []
    for name, (x, y, w, l, z0, z1) in BLOCKS.items():
        x0, _, y0, _, _ = BOARDS["base"]
        out.append([name, round(z1 - z0, 2), w, l, *(round(v, 2) for v in (x - w / 2, x + w / 2, y - l / 2, y + l / 2, x - w / 2 - x0, x + w / 2 - x0, y - l / 2 - y0, y + l / 2 - y0))])
    return out


def drawing(name):
    """1:1, origin at the left corner of the motor end, seen from above."""
    x0, x1, y0, y1, _ = BOARDS[name]
    doc = ezdxf.new()
    doc.units = ezdxf.units.MM
    for layer, color in (("CUT", 7), ("DRILL", 1), ("SINK_ABOVE", 3), ("SINK_BELOW", 5), ("PILOT", 6), ("BLOCKS", 8), ("TEXT", 2)):
        doc.layers.add(layer, color=color)
    m = doc.modelspace()
    rect = lambda q, layer: m.add_lwpolyline([(q[0], q[2]), (q[1], q[2]), (q[1], q[3]), (q[0], q[3])], close=True, dxfattribs={"layer": layer})  # noqa: E731
    rect((0, x1 - x0, 0, y1 - y0), "CUT")
    for _, use, _, _, x, y, d, note in (r for r in hole_rows() if r[0] == name):
        m.add_circle((x, y), d / 2, dxfattribs={"layer": "DRILL" if "through" in note else "PILOT"})
        if "counter" in note:
            m.add_circle((x, y), (rk.CBORE[0] if "bore" in note else CSK["head"] + 0.5) / 2, dxfattribs={"layer": "SINK_ABOVE" if "above" in note else "SINK_BELOW"})
        m.add_text(use, height=2.5, dxfattribs={"layer": "TEXT"}).set_placement((x + 6, y))
    top = BOARDS[name][4]
    for n, (x, y, w, l, z0, z1) in BLOCKS.items():
        if z0 == top or z1 == top - BOARD:
            rect((x - w / 2 - x0, x + w / 2 - x0, y - l / 2 - y0, y + l / 2 - y0), "BLOCKS")
            m.add_text(n, height=4, dxfattribs={"layer": "TEXT"}).set_placement((x - w / 2 - x0 + 2, y - l / 2 - y0 + 2))
    doc.saveas(HERE / f"{name}.dxf")


def interface():
    return {
        "status": "CAD and calculation only. Nothing cut, printed, loaded or powered.",
        "frame": C["frame"].split(" rack_xz")[0], "hand_from_rack_mm": (SHIFT.round(3) + 0.0).tolist(),
        "heights_above_desk": {"hand_axis": -DESK, "drum_line": -DESK, "sole_top": BOARD, "base_top": BASE_TOP - DESK, "deck_top": round(DECK_TOP - DESK, 2)},
        "height_rule": {"A": f"{AXIS - rk.LINE_Z:g} + sole thickness - base thickness", "B": f"{AXIS - rk.LINE_Z:g} - base thickness",
                        "C": f"{DECK_TOP - BASE_TOP:g} - deck thickness"},
        "port_planes_y": {"equalizer_face": face_y("index_flex"), "rack_port_face": face_y("thumb_side"),
                          "equalizer_tube_end": seat_y("index_flex"), "rack_port_tube_end": seat_y("thumb_side")},
        "boards_x0_x1_y0_y1_top": {n: [round(float(v), 2) for v in q] for n, q in BOARDS.items()}, "board_thickness": BOARD,
        "blocks": "blocks.csv", "holes": "holes.csv", "tubes": "lines.csv", "clamp_pads_xy": [[x, round(float(y), 1)] for x, y in CLAMPS],
        "insertion_bow": {k: insertion_bow(d) for k, d in (("equalizer", 8.0), ("rack_port", 10.0))},
        "gravity": gravity(),
    }


def main():
    t = tubes()
    write_csv(HERE / "lines.csv", ["tube", *next(iter(t.values()))], [[n, *v.values()] for n, v in t.items()])
    write_csv(HERE / "holes.csv", ["board", "use", "hand_x", "hand_y", "from_left_mm", "from_motor_end_mm", "diameter_mm", "note"], hole_rows())
    write_csv(HERE / "blocks.csv", ["block", "cut_height_mm", "size_x", "size_y", "hand_x0", "hand_x1", "hand_y0", "hand_y1",
                                    "base_from_left_0", "base_from_left_1", "base_from_motor_end_0", "base_from_motor_end_1"], block_rows())
    for n in BOARDS:
        drawing(n)
    (HERE / "interface.json").write_text(tidy(interface()))
    print("rack to hand", SHIFT, "desk", DESK, *(f"\n{n:14s} {v['seat_end_y']:.1f} {v['tube_mm']} {v['change_mm']:+.2f} {v['wrap_deg']}" for n, v in t.items()))
    print(json.dumps(interface()["gravity"], indent=1), interface()["insertion_bow"])


if __name__ == "__main__":
    main()
