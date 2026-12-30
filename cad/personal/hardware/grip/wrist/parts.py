"""Printable parts for the fourteen-tube wrist. The adapter, caps and base of hardware/bench stay as they are.

    python parts.py                          stl/, step/, interface.json, lines.csv, deck.csv, deck.dxf
    python parts.py --inputs other.json --out folder

    upright_slotted    replaces stand_upright: same mounts, open at the top so the four middle tubes lift out
    wrist_comb         holds the four assist tubes straight behind the upright, on its two lower screws
    comb_*             keep the fan in order on the deck
    breakout_left/right  tube seats at the rack exits, for pulling the lines by hand without the rack
"""

import argparse
import csv
import json
import re
import sys
from pathlib import Path

import cadquery as cq
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parents[2]), str(HERE)]  # cad/personal
import route as r  # noqa: E402
from hardware.bench import bench as b  # noqa: E402

V = cq.Vector
SLOT = 5.2  # half width, 1.6 mm short of the screw head recess
WRIST_T, COMB_T, SEAT_T = 5.0, 5.2, 14.0
FOOT_W, FOOT_T, FOOT_L, FOOT_HOLE = 14.0, 4.5, 23.0, 4.5
SEAT_D, LINE_D = b.SEAT_D, b.STOP_D
BOARD_T = 12.0
FACE_UP = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], float)  # hand +Y is up on the printer


def one(shape):
    s = shape.clean().Solids()
    if len(s) != 1 or not s[0].isValid():
        raise ValueError(f"expected one valid solid, got {len(s)}")
    return s[0]


def bore(p, q, d):
    p, q = np.asarray(p, float), np.asarray(q, float)
    return cq.Solid.makeCylinder(d / 2, float(np.linalg.norm(q - p)), V(*p), V(*(q - p)))


def upright(c=None):
    y0, y1, s = b.REAR - b.UP_T, b.REAR, SLOT
    slot = b.box(-s, s, y0 - 1, y1 + 1, 0, b.CORE + 1)
    e = 0.8  # bevels where the tubes pass over the edge
    for x in (-1, 1):
        for y, way in ((y0, 1), (y1, -1)):
            tri = [V(x * (s - 0.1), y - way, 0), V(x * (s + e + 1), y - way, 0), V(x * (s - 0.1), y + way * (e + 0.1), 0)]
            slot = slot.fuse(cq.Solid.extrudeLinear(cq.Wire.makePolygon(tri, close=True), [], V(0, 0, b.CORE + 1)))
    return one(b.upright().cut(slot))


def wrist_names(c):
    """Tubes that run through the window of the adapter."""
    return [n for n, v in c["lines"].items() if abs(v["wrist_xz"][0]) < b.WINDOW[0] / 2]


def wrist_comb(c):
    """Drawn for the hand palm down. It turns with the hand on the square screw pattern."""
    y1 = b.REAR - b.UP_T
    y0, d = y1 - WRIST_T, c["combs"]["wrist_bore"]
    xz = [c["lines"][n]["wrist_xz"] for n in wrist_names(c)]
    top = max(z for _, z in xz) + d / 2 + 1.3
    p = cq.Workplane(obj=b.box(-b.CORE, b.CORE, y0, y1, -b.CORE, top)).edges("|Y").chamfer(1.2).val()
    cuts = [b.rod(b.CLEAR, x, -b.STAND_BOLT, y0 - 1, y1 + 1) for x in (-b.STAND_BOLT, b.STAND_BOLT)]
    for x, z in xz:
        cuts += [b.rod(d, x, z, y0 - 1, y1 + 1), b.cone(d + 0.6, d, x, z, y0, y0 + 0.3), b.cone(d, d + 0.6, x, z, y1 - 0.3, y1)]
    return one(p.cut(*cuts))


def foot(x, face, floor, way=1):
    """Flat foot with a rib on each side, from the bar face at y = face. way = 1 points to the hand, -1 to the rack."""
    lo, hi, w = x - FOOT_W / 2, x + FOOT_W / 2, 1.8
    y = lambda d: face + way * d  # noqa: E731
    out = [b.box(lo, hi, *sorted((y(-1), y(FOOT_L))), floor, floor + FOOT_T)]
    for e in (lo, hi - w):
        tri = [V(e, y(-1), floor + 1), V(e, y(FOOT_L), floor + 1), V(e, y(FOOT_L), floor + FOOT_T), V(e, y(9), floor + 8.0), V(e, y(-1), floor + 8.0)]
        out.append(cq.Solid.extrudeLinear(cq.Wire.makePolygon(tri, close=True), [], V(w, 0, 0)))
    return out


def foot_hole(x, face, floor, way=1):
    y = face + way * 14.0
    return x, y, cq.Solid.makeCylinder(FOOT_HOLE / 2, 30, V(x, y, floor - 5))


def feet_way(c, which):
    """Feet point to the hand, where the fan is narrower. The last comb turns them round to leave room for tools."""
    return -1 if which == list(c["combs"]["at"])[-1] else 1


def comb(c, which):
    y, floor, d = r.stations(c)[which], r.deck_z(c), c["combs"]["bore"]
    q = {n: r.at(c, n, [y])[0] for n in c["lines"]}
    lean = {n: r.slope(c, n, y) for n in q}
    # A slanted hole is wider on the faces of the bar.
    reach = {n: abs(lean[n][0]) * COMB_T / 2 + d / 2 * np.hypot(1, lean[n][0]) for n in q}
    x0 = min(q[n][0] - reach[n] for n in q) - 1.6
    x1 = max(q[n][0] + reach[n] for n in q) + 1.6
    low = {n: q[n][2] - abs(lean[n][2]) * COMB_T / 2 - floor for n in q}  # hole centre above the deck
    if min(low.values()) < r.OD / 2 + 0.4:
        raise ValueError(f"{which} comb: a tube would rub on the deck. Move the comb to the rack or raise the drum line.")
    top = max(q[n][2] + d / 2 + abs(lean[n][2]) * COMB_T / 2 for n in q) + 1.6
    lo, hi, way = y - COMB_T / 2, y + COMB_T / 2, feet_way(c, which)
    face = hi if way > 0 else lo
    # The feet stay outside the tubes over their whole length.
    beside = [r.at(c, n, np.linspace(*sorted((face, face + way * FOOT_L)), 20)) for n in q]
    f0 = min(x0, min(v[:, 0].min() for v in beside) - r.OD / 2 - 2) - FOOT_W
    f1 = max(x1, max(v[:, 0].max() for v in beside) + r.OD / 2 + 2) + FOOT_W
    solids, cuts, holes = [b.box(f0, f1, lo, hi, floor, floor + 8.0), b.box(x0, x1, lo, hi, floor, top)], [], []
    for x in (f0 + FOOT_W / 2, f1 - FOOT_W / 2):
        solids += foot(x, face, floor, way)
        hx, hy, h = foot_hole(x, face, floor, way)
        cuts.append(h), holes.append((hx, hy))
    for n in q:
        cuts.append(bore(q[n] - lean[n] * 9, q[n] + lean[n] * 9, d))
        if low[n] - d / 2 < 1.0:  # too little plastic below: leave it open and let the deck close it
            cuts.append(b.box(q[n][0] - reach[n], q[n][0] + reach[n], lo - 1, hi + 1, floor - 1, q[n][2]))
    return one(solids[0].fuse(*solids[1:]).cut(*cuts)), holes


def breakout(c, side):
    """Seats at the rack exits. Two halves, split at the rack centre, so each fits the bed."""
    y, floor = r.stations(c)["rack"], r.deck_z(c)
    q = {n: r.ends(c, n)[0] for n in c["lines"]}
    middle = c["rack"]["x_offset"]
    q = {n: p for n, p in q.items() if (p[0] < middle) == (side == "left")}
    xs = sorted(p[0] for p in q.values())
    x0, x1 = xs[0] - 8, xs[-1] + 8
    top = max(p[1] for p in q.values()) + SEAT_D / 2 + 1.8
    back = y - SEAT_T
    solids, cuts, holes = [b.box(x0, x1, back, y, floor, top)], [], []
    # Feet go in the widest spaces, one in each half of the bar.
    spaces = [(h - l, (l + h) / 2) for l, h in zip(xs, xs[1:])]
    mid = (x0 + x1) / 2
    for part in ([s for s in spaces if s[1] <= mid], [s for s in spaces if s[1] > mid]):
        wide, x = max(part, key=lambda s: (round(s[0], 3), abs(s[1] - mid)))
        if wide < FOOT_W + r.OD + 1:
            raise ValueError("No space for a foot between the tubes")
        solids += foot(x, y, floor)
        hx, hy, h = foot_hole(x, y, floor)
        cuts.append(h), holes.append((hx, hy))
    depth = c["rack"]["socket_depth"]
    for x, z in q.values():
        cuts += [b.rod(SEAT_D, x, z, y - depth, y + 1), b.cone(SEAT_D, SEAT_D + 0.8, x, z, y - 0.4, y),
                 b.rod(LINE_D, x, z, back - 1, y), b.cone(LINE_D + 1.6, LINE_D, x, z, back, back + 0.8)]
    return one(solids[0].fuse(*solids[1:]).cut(*cuts)), holes


def build(c):
    """name -> solid in the hand frame, and the deck holes of each part."""
    made, holes = {"upright_slotted": upright(), "wrist_comb": wrist_comb(c)}, {}
    for which in c["combs"]["at"]:
        made[f"comb_{which}"], holes[f"comb_{which}"] = comb(c, which)
    for side in ("left", "right"):
        made[f"breakout_{side}"], holes[f"breakout_{side}"] = breakout(c, side)
    return made, holes


def tube_solid(c, name, d=r.OD, first=None, last=None):
    """The fan is exactly a cubic Bezier curve with straight ends."""
    p, L = r.stations(c), c["fan"]["length"] / 3
    y = (first or p["rack"] - c["rack"]["socket_depth"], p["fan_start"], p["fan_end"], last or c["lines"][name]["stop_y"])
    q = r.at(c, name, y)
    curve = cq.Edge.makeBezier([V(*q[1]), V(*(q[1] + [0, L, 0])), V(*(q[2] - [0, L, 0])), V(*q[2])])
    middle = cq.Workplane("XZ", origin=tuple(q[1])).circle(d / 2).sweep(cq.Workplane(obj=cq.Wire.assembleEdges([curve]))).val()
    return one(middle.fuse(bore(q[0], q[1], d), bore(q[2], q[3], d)))


def deck(c, holes):
    """Test board under the combs and breakout. The rack board can take its place at the same height."""
    p = r.stations(c)
    x = max(abs(h[0]) for hs in holes.values() for h in hs) + 40
    return dict(x0=-x, x1=x, y0=p["rack"] - SEAT_T - 8, y1=p[list(c["combs"]["at"])[-1]] + COMB_T / 2 + 2, top=r.deck_z(c))


def tidy(data):
    return re.sub(r"\[\s+([-\d.,\s]+?)\s+\]", lambda m: "[" + " ".join(m[1].split()) + "]", json.dumps(data, indent=1)) + "\n"


def print_turn(c, name):
    """The upright and a comb with its feet to the rack stand on their hand side, the rest on their rack side."""
    turned = name == "upright_slotted" or (name.startswith("comb_") and feet_way(c, name[5:]) < 0)
    return b.TURN if turned else FACE_UP


def write(c, out):
    for d in ("stl", "step"):
        (out / d).mkdir(parents=True, exist_ok=True)
    made, holes = build(c)
    base = b.adapter(), b.cap()
    assembly, info = cq.Assembly(name="wrist_14"), {}
    for name, s in made.items():
        q, back = b.print_pose(s, print_turn(c, name))
        cq.exporters.export(cq.Workplane(obj=q), str(out / f"stl/{name}.stl"), tolerance=0.02, angularTolerance=0.15)
        box = q.BoundingBox()
        info[name] = {"stl": f"stl/{name}.stl", "print_size_mm": [round(v, 2) for v in (box.xlen, box.ylen, box.zlen)],
                      "solid_petg_g": round(s.Volume() / 1000 * b.PETG, 1), "T_hand_from_stl": (np.round(back, 6) + 0.0).tolist()}
        assembly.add(s, name=name, color=cq.Color(0.95, 0.55, 0.2))
    for name, s in (("sheath_adapter", base[0]), ("sheath_cap_little", base[1]), ("sheath_cap_thumb", b.turned(base[1], 180)), ("stand_base", b.base())):
        assembly.add(s, name=name, color=cq.Color(0.8, 0.8, 0.82))
    dk = deck(c, holes)
    board = b.box(dk["x0"], dk["x1"], dk["y0"], dk["y1"], dk["top"] - BOARD_T, dk["top"])
    drill = [(part, x, y) for part, hs in holes.items() for x, y in hs]
    board = board.cut(*[cq.Solid.makeCylinder(2.25, 40, V(x, y, dk["top"] - 30)) for _, x, y in drill])
    assembly.add(board, name="deck_reference", color=cq.Color(0.75, 0.62, 0.45))
    for n in c["lines"]:
        tube = tube_solid(c, n)
        assembly.add(tube, name="tube_" + n, color=cq.Color(0.2, 0.5, 0.85) if "assist" in n else cq.Color(0.9, 0.9, 0.95))
    assembly.export(str(out / "step/wrist_14.step"))
    cq.exporters.exportDXF(cq.Workplane("XY").rect(dk["x1"] - dk["x0"], dk["y1"] - dk["y0"]).extrude(1).translate(
        ((dk["x0"] + dk["x1"]) / 2, (dk["y0"] + dk["y1"]) / 2, 0)).faces(">Z").workplane(origin=(0, 0, 1)).pushPoints(
        [(x, y) for _, x, y in drill]).hole(4.5).faces(">Z").wires(), str(out / "deck.dxf"))
    with (out / "deck.csv").open("w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["part", "hole_mm", "hand_x", "hand_y", "from_left_mm", "from_rack_end_mm"])
        for part, x, y in drill:
            w.writerow([part, FOOT_HOLE, round(x, 2), round(y, 2), round(x - dk["x0"], 2), round(y - dk["y0"], 2)])
    rows = r.table(c)
    with (out / "lines.csv").open("w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow("order tube command rack_x rack_z wrist_x wrist_z stop_y tube_mm rough_cut_mm bends wrap_deg min_radius_mm "
                   "hand_share_nominal hand_share_adverse squash_mm_nominal squash_mm_adverse".split())
        for n, v in rows.items():
            w.writerow([v["order"], n, v["command"], *v["rack_xz"], *v["wrist_xz"], v["stop_y"], round(v["tube_mm"], 1),
                        int(np.ceil(v["tube_mm"] / 10) * 10 + 10), v["bends"], round(v["wrap_deg"], 1), round(v["min_radius_mm"]),
                        *(v[k] for k in ("hand_share_nominal", "hand_share_adverse", "squash_mm_nominal", "squash_mm_adverse"))])
    p = r.stations(c)
    interface = {
        "status": "CAD and calculation only. Nothing printed or loaded. Unpowered.",
        "frame": c["frame"], "hand_turn_deg": c["turn_deg"],
        "unchanged": {"parts": ["../../bench/stl/sheath_adapter.stl", "../../bench/stl/sheath_cap.stl (2)", "../../bench/stl/stand_base.stl"],
                      "palm_face": "y = 0, four M3x10 at x = +/-18, z = +/-8", "ten_ports": "x = +/-24, stop y = -2.5", "stand_screws": "20 mm square"},
        "replaces": {"upright_slotted": "../../bench/stl/stand_upright.stl"},
        "assist_window": {"tubes": wrist_names(c), "xz": [c["lines"][n]["wrist_xz"] for n in wrist_names(c)], "stop_y": 8.7,
                          "stop_and_clamp": "in the palm heel, not here", "tube": "bare 2 x 1 mm PTFE only"},
        "rack": {"tube_exit_face_y": p["rack"], "socket_depth": c["rack"]["socket_depth"], "direction_out": [0, 1, 0],
                 "exit_xz_from_drum_line": {n: c["lines"][n]["rack_xz"] for n in rows},
                 "drum_line_below_hand_axis": c["rack"]["line_below_hand_axis"], "mount_face_z": r.deck_z(c),
                 "mount_face_above_desk": round(b.AXIS_H + b.BASE_T + r.deck_z(c), 2)},
        "deck": {**{k: round(v, 2) for k, v in dk.items()}, "must_end_before_y": round(dk["y1"], 2), "holes": "deck.csv"},
        "combs_y": {k: round(p[k], 2) for k in c["combs"]["at"]} | {"wrist": b.REAR - b.UP_T - WRIST_T / 2},
        "screws": {"stand, lower two": "M3x25 through wrist_comb", "stand, upper two": "M3x20",
                   "deck": f"{len(drill)} x M4x25 with washer and nut"},
        "parts": info, "tubes": rows,
    }
    (out / "interface.json").write_text(tidy(interface))
    return made, holes, dk


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--inputs", type=Path, default=HERE / "inputs.json")
    ap.add_argument("--out", type=Path, default=HERE)
    a = ap.parse_args()
    made, holes, dk = write(r.load(a.inputs), a.out)
    for n, s in made.items():
        q = s.BoundingBox()
        print(n, [round(v, 1) for v in (q.xlen, q.ylen, q.zlen)], round(s.Volume() / 1000 * b.PETG, 1), "g solid", holes.get(n, ""))
    print("deck", dk)


if __name__ == "__main__":
    main()
