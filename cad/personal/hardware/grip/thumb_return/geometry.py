"""Geometry of the thumb swing, read from the released hand. Writes geometry.json, about 15 s.

    python geometry.py        needs the read-only part cache, found as in ../glove/geometry.py

Everything later reads geometry.json only. mm, N, degrees, N mm. Positive swing and positive torque move the thumb OUT.
"""

import hashlib
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
GRIP, CAD = HERE.parent, HERE.parents[2]
sys.dont_write_bytecode = True
sys.path[:0] = [str(HERE), str(CAD)]
import manifold3d as mf  # noqa: E402
import numpy as np  # noqa: E402
import trimesh as tm  # noqa: E402
from geometry_link import skin  # noqa: E402

from hardware.frames import Kinematics  # noqa: E402
from hardware.thumb import module as M  # noqa: E402
from hardware.thumb.check import manifold, mesh  # noqa: E402
from hardware.wear.travel import evaluate  # noqa: E402
from rig import apply  # noqa: E402

G = 9.80665
FOAM = 0.12e-3  # g/mm3, assumed. The two thumb pads weigh 0.05 g together
SWING = np.arange(0.0, 36.1, 3.0)
DOWN = {"bench, palm down": (0, 0, -1), "palm up": (0, 0, 1), "upright station": None, "fingers up": (0, -1, 0),
        "fingers down": (0, 1, 0), "thumb up": (1, 0, 0), "thumb down": (-1, 0, 0)}
BAR_Y = M.REAR + 1.2            # floor of the rear notch the cord loops around
HEIGHTS = np.arange(6.0, 66.0, 4.0)
SOURCES = ("hardware/thumb/module.py", "hardware/interfaces.json", "hardware/dynamics/links.json", "hardware/grip/kit/print/palm_14.stl",
           "hardware/grip/thumb/stl/thumb_carrier.stl", "hardware/grip/upright/interface.json")


def line_table(h):
    """Taut path over the rounded guide rims: leverage, travel, and the turn between the wrist and the hinge crossing."""
    rows, start = [], None
    for q in SWING:
        pose = {**h.rest, "thumb": np.r_[q, h.rest["thumb"][1:]]}
        L, arm, turn, _ = evaluate(h, pose, "thumb_side")
        _, bend, _, _ = evaluate(h, pose, "thumb_flex")
        start = L if start is None else start
        rows.append([q, start - L, arm[0], turn[0], bend[0]])
    return np.array(rows)


def masses():
    """(grams, centre in the hand at rest) of all that swings: links, base, carrier, steel, pads."""
    kin, out = skin.KIN, []
    world, d = kin.world(kin.rest), kin.specs["thumb"]
    for p in json.loads((CAD / "hardware/dynamics/links.json").read_text())["thumb"]["parts"].values():
        c, j = np.array(p["centre_mm"]), p["group"]
        frame = d.frame if j == 0 else world[13 + j]
        out.append((p["volume_mm3"] * p["density_kg_m3"] * 1e-6, apply(frame, c - [0, d.lengths[0] if j == 2 else 0, 0])))
    for n in ("proximal", "distal"):
        m = tm.load(GRIP / f"contact_pads/stl/pad_thumb_{n}.stl")
        out.append((m.volume * FOAM, m.center_mass))
    return out


def gravity_table():
    side, parts = skin.KIN.interfaces["thumb"], masses()
    up = np.array(json.loads((GRIP / "upright/interface.json").read_text())["world_from_hand"])[2, :3]
    pivot, axis = np.array(side["pivot"]), np.array(side["axis"])
    total = sum(m for m, _ in parts)
    coin = skin.KIN.world(skin.KIN.rest)[15][:3, 3]  # a coin taped over the thumb's end joint
    out, lever = {k: [] for k in DOWN}, []
    for q in SWING:
        c = apply(skin.KIN.side("thumb", q), sum(m * c for m, c in parts) / total) - pivot
        lever.append(axis @ np.cross(apply(skin.KIN.side("thumb", q), coin) - pivot, DOWN["bench, palm down"]))
        for k, v in DOWN.items():
            out[k].append(total * G * 1e-3 * axis @ np.cross(c, -up if v is None else v))
    return {"grams": total, "any_way_up_Nmm": total * G * 1e-3 * float(np.linalg.norm(np.cross(axis, c))), "outward_Nmm": out,
            "coin_lever_palm_down_mm": lever}


def girth_table():
    """Shortest tape around palm and thumb base at each height. A tight glove follows it, a loose one does not."""
    rows = []
    for q in SWING:
        T = skin.KIN.transforms({**skin.KIN.rest, "thumb": np.r_[q, skin.KIN.rest["thumb"][1:]]})
        placed = [m.copy().apply_transform(T[b]) for b, m in skin.bodies().items()]
        rows.append([skin.girth(np.concatenate([c for m in placed if len(c := skin.cut(m, y))])) for y in HEIGHTS])
    return np.array(rows)


def cord_fit():
    """Do two strands of this size pass the CURRENT kit parts, from the rear bar to the clamp, over the whole swing?"""
    parts = json.loads((GRIP / "kit/parts.json").read_text())["parts"]
    palm = tm.load(GRIP / "kit/print/palm_14.stl")
    palm.apply_transform(parts["palm_10"]["print_to_hand"])
    solids = {}
    for k, m in (("palm", palm), ("carrier", tm.load(GRIP / "thumb/stl/thumb_carrier.stl"))):
        m.merge_vertices()
        solids[k] = manifold(m)
    joint, out = M.frames()[0], {}
    for size in (1.0, 1.2, 2.2):  # the last one is far too thick and has to be caught
        r, worst = M.R_TONGUE + size / 2 + 0.02, 0.0
        for q in np.linspace(0, M.Q_MAX, 7):
            turn = np.linspace(0, np.radians(q), 7)[1:] if q else []
            back = M.swing(q, np.eye(4))[:3, :3].T
            carrier = solids["carrier"].transform(M.swing(q, joint)[:3])
            for s in (-1, 1):
                x = s * (size / 2 + 0.01)
                p = [[s * M.CORD_X, BAR_Y, M.CORD_Z], [s * M.CORD_X, -5, M.CORD_Z], [x, 0, r]]
                p += [[x, r * np.sin(t), r * np.cos(t)] for t in turn]
                p.append(np.array([x, 0, 0]) + np.array([0, M.CLAMP_Y - 1.1, r]) @ back)
                path = apply(joint, np.array(p))
                for a, b in zip(path, path[1:]):
                    rod = manifold(mesh(M.rod(a, b, size / 2 - 0.05)))
                    worst = max(worst, (rod ^ solids["palm"]).volume(), (rod ^ carrier).volume())
        out[f"{size} mm"] = {"arm_mm": M.R_TONGUE + size / 2, "worst_overlap_mm3": worst}
    return out


def lines():
    return line_table(Kinematics(skin.LINES))


def main():
    with ProcessPoolExecutor(3) as pool:
        jobs = [pool.submit(f) for f in (lines, girth_table, cord_fit)]
        gravity, (line, girth, cord) = gravity_table(), (j.result() for j in jobs)
    data = {
        "status": "CAD geometry only. Nothing measured.",
        "sources_sha256": {p: hashlib.sha256((CAD / p).read_bytes()).hexdigest() for p in SOURCES},
        "swing_deg": SWING, "line_in_mm": line[:, 1], "line_arm_mm": line[:, 2], "line_turn_deg": line[:, 3], "bend_line_arm_mm": line[:, 4],
        "gravity": gravity, "girth": {"height_mm": HEIGHTS, "by_swing_mm": girth},
        "cord": {"fit": cord, "bar_to_clamp_mm": M.CLAMP_Y - BAR_Y, "hole_half_spacing_mm": M.CORD_X, "rest_gap_deg": M.REST_GAP},
    }
    (HERE / "geometry.json").write_text(json.dumps(data, default=lambda v: v.tolist(), indent=1) + "\n")
    print(json.dumps(data["cord"], default=float), {k: np.round(v, 2).tolist() for k, v in data["gravity"]["outward_Nmm"].items()})


if __name__ == "__main__":
    main()
