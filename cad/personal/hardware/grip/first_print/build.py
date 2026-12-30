"""Cut the first unpowered index trial out of the integrated hand. Millimetres.

    cd cad/personal && export HAND_OUT=/path/to/out      # existing build cache, only read
    python -m hardware.grip.first_print.build            # stl/, manifest.json, about 10 s

Every joint, tunnel and wall comes from grip/kit/assembly.py make(). New here are only the clamp
foot below y = 60 and the cut face of the coupon.

lip_coupon   the first 27 mm of the new index proximal link, with its thinnest walls
index_foot   the palm's index knuckle, screw-lock bore and assist eyelet, on a clamp foot
"""

import hashlib
import json
from pathlib import Path

import manifold3d as mf
import numpy as np
import trimesh as tm

from hardware.assist.geometry import Assist
from hardware.frames import ASM, LINKS, write
from hardware.grip.kit import assembly as kit
from hardware.grip.knuckles.hand import PERSONAL, manifold, mesh
from hardware.knuckles import module as km
from hardware.trials import trials as t

HERE = Path(__file__).resolve().parent
LINKS_USED = ("index_base", "index_proximal", "index_middle", "index_distal")
COUPON_Y = 27.0  # from the MCP pin: past the knot pocket and most of the tail hole
CROP_X = -58.0, -17.45  # palm material kept for the index knuckle, without the bar to the middle finger
# Bores through the foot. The assist and cord lines pass 2.5 mm apart there, so both are narrower
# than the palm's 2.6 mm ports and the cord tail is led a little away.
BORES = {"flex": 2.6, "side": 2.6, "assist": 1.8, "return": 1.8}
TAIL_AT = (-17.6, -11.2)  # x, z of the cord tail in the middle of the foot plate


def solid_of(shape):
    vs, fs = shape.tessellate(0.02, 0.1)
    m = tm.Trimesh([v.toTuple() for v in vs], fs)
    m.merge_vertices()
    m.update_faces(m.nondegenerate_faces())
    return manifold(m)


def block(x, y, z):
    lo, size = [min(i) for i in (x, y, z)], [abs(i[1] - i[0]) for i in (x, y, z)]
    return mf.Manifold.cube(size).translate(lo)


def biggest(solid, crumbs=0.05):
    """The one real piece. Slivers from touching faces may go, nothing larger."""
    parts = sorted(solid.decompose(), key=lambda s: -s.volume())
    if any(p.volume() > crumbs for p in parts[1:]):
        raise ValueError(f"loose pieces {[round(p.volume(), 3) for p in parts]}")
    # Vertices nearer than an STL can store would otherwise leave holes in the file.
    return parts[0].simplify(1e-3)


def knuckle(palm):
    """The palm's own index knuckle above the foot, nothing redrawn."""
    cut = manifold(palm) ^ block(CROP_X, (t.CUT, 120), (-40, 40))
    return max(cut.decompose(), key=lambda s: s.volume())


def lines(k=None, assist=None):
    """Straight axes through the foot, each as two points in the hand frame."""
    k, assist = k or km.build("index"), assist or Assist()
    old = t.foot_lines(k)
    route = assist.routes(assist.h.rest)["index_assist"]
    x, z = TAIL_AT
    mouth = old["return"][1]
    out = {"flex": old["flex"], "side": old["side"], "assist": route[1:3]}
    # Leaves the knuckle at the clamp, then aims at its own hole.
    start = mouth + (old["return"][0] - mouth) / np.linalg.norm(old["return"][0] - mouth) * 6.5
    middle = np.array([x, t.CUT - t.FOOT_T / 2, z])
    out["return"] = np.array([middle + (middle - start) * 0.6, start])
    return out


def foot(palm, runs):
    import cadquery as cq
    from palm import box, rod

    top = knuckle(palm)
    m = mesh(top)

    def limits(y):
        s = m.section([0, 1, 0], [0, y + 0.02, 0]).vertices
        return (s[:, 0].min(), s[:, 0].max()), (s[:, 2].min(), s[:, 2].max())

    (x0, x1), (z0, z1) = t.FOOT_X, t.FOOT_Z
    plate = box((x0 + x1) / 2, t.CUT - t.FOOT_T / 2 + 0.005, (z0 + z1) / 2, x1 - x0, t.FOOT_T + 0.01, z1 - z0)
    plate = cq.Workplane(obj=plate).edges("|Y").fillet(5).val()
    collar = cq.Solid.makeLoft([t.octagon(*limits(t.CUT), t.CUT - 0.5, (3.0, 1.2, 4.0), 1.9),
                                t.octagon(*limits(t.CUT + t.COLLAR), t.CUT + t.COLLAR, (0, 0, 0), 1.6)], True)
    groove = box((x0 + x1) / 2, t.CUT, t.EDGE_Z, x1 - x0 + 2, 0.8, 0.8).cut(collar)
    lower = solid_of(plate.cut(groove).fuse(collar).clean())
    tools = []
    for name, (a, b) in runs.items():
        d, bore = (b - a) / (b - a)[1], BORES[name]
        at = lambda y: a + d * (y - a[1])
        tools.append(solid_of(rod(at(t.CUT - t.FOOT_T - 1), at(t.CUT + t.COLLAR + 0.5), bore)))
        for y, r0, r1 in ((t.CUT - t.FOOT_T, bore / 2 + 0.6, bore / 2), (t.CUT - 0.6, bore / 2, bore / 2 + 0.6)):
            tools.append(solid_of(cq.Solid.makeCone(r0, r1, 0.6, cq.Vector(*at(y)), cq.Vector(0, 1, 0))))
    lower = lower - mf.Manifold.batch_boolean(tools, mf.OpType.Add)
    return biggest(lower + top)


def link_frame(assist):
    return assist.h.neutral[LINKS["index"][0]]


def coupon(proximal, assist):
    F = link_frame(assist)
    keep = block((-20, 20), (-20, COUPON_Y), (-20, 20)).transform(F[:3])
    return biggest(manifold(proximal) ^ keep)


def print_frames():
    """Print-to-hand turns already used for these parts, so layers run the same way."""
    hand = json.loads((ASM / "hand_10.json").read_text())["parts"]
    tip = json.loads((HERE.parent / "distal/parts.json").read_text())["parts"]
    out = {n: np.array((tip if n == "index_distal" else hand)[n]["print_to_hand"]) for n in LINKS_USED}
    out["lip_coupon"] = out["index_proximal"]
    out["index_foot"] = np.array(hand["palm_10"]["print_to_hand"])
    return out


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()[:16]


def shapes():
    """name -> mesh in the hand frame at rest, taken from the integrated assembly."""
    parts, a = kit.make(True), Assist()
    out = {n: parts[n][2] for n in LINKS_USED}
    out["lip_coupon"] = mesh(coupon(parts["index_proximal"][2], a))
    out["index_foot"] = mesh(foot(parts["palm_10"][2], lines(assist=a)))
    return out, parts


def main():
    (HERE / "stl").mkdir(exist_ok=True)
    made, _ = shapes()
    rows = {}
    for name, back in print_frames().items():
        m = made[name].copy()
        turn = np.linalg.inv(back)
        turn[:3, 3] = 0
        b = m.copy().apply_transform(turn).bounds
        turn[:3, 3] = -np.r_[b.mean(0)[:2], b[0, 2]]
        m.apply_transform(turn)
        path = HERE / "stl" / f"{name}.stl"
        m.export(path)
        again = tm.load_mesh(path)
        if not again.is_volume or again.body_count != 1 or abs(again.volume - m.volume) > 0.05:
            raise ValueError(f"{name} is not one closed solid")
        down = (again.face_normals[:, 2] < -0.999) & (again.triangles_center[:, 2] < 0.02)
        rows[name] = {"stl": f"stl/{name}.stl", "sha256_16": digest(path), "volume_mm3": round(float(again.volume), 1),
                      "size_mm": again.extents.round(2), "bed_contact_mm2": round(float(again.area_faces[down].sum()), 1),
                      "print_to_hand": np.linalg.inv(turn)}
        print(name, rows[name]["volume_mm3"], rows[name]["size_mm"], rows[name]["bed_contact_mm2"], flush=True)
    write(HERE / "manifest.json", {
        "units": "mm", "status": "CAD only, nothing printed",
        "source": "hardware/grip/kit/assembly.py make(seated=True)", "palm_cut_y": t.CUT, "coupon_cut_y": COUPON_Y,
        "foot_bores_mm": BORES, "parts": rows})


if __name__ == "__main__":
    main()
