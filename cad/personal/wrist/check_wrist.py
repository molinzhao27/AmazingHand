"""Check the adapter against the real Talon meshes. Read-only on the arm project.

python -B check_wrist.py /path/to/deskarm      (cadquery, manifold3d, trimesh, scipy)
"""

import json
import sys
import time
from pathlib import Path

import cadquery as cq
import manifold3d as m3
import numpy as np
import trimesh as tm

import make_wrist as w

ARM = Path(sys.argv[1]).resolve()
sys.path.insert(0, str(ARM))
sys.dont_write_bytecode = True
from deskarm import geometry as g  # noqa: E402

TALON = ARM / "talon"
report, failed, clock = {}, [], [time.time()]


def record(name, ok, **values):
    report[name] = {"pass": bool(ok), **values}
    if not ok:
        failed.append(name)
    print("ok  " if ok else "FAIL", name, values, f"{time.time() - clock[-1]:.1f}s", flush=True)
    clock.append(time.time())


def solid(mesh):
    s = m3.Manifold(m3.Mesh(mesh.vertices.astype(np.float32), mesh.faces.astype(np.uint32)))
    assert s.status() == m3.Error.NoError, s.status()
    return s


def from_cq(shape):
    v, f = shape.tessellate(0.01, 0.1)
    mesh = tm.Trimesh([p.toTuple() for p in v], f)
    mesh.merge_vertices()
    return solid(mesh)


def rod(d, x1, x2, y, z, axis="X"):
    """Cylinder from x1 to x2 along X, or along Y with (y, z) meaning (x, z)."""
    c = m3.Manifold.cylinder(x2 - x1, d / 2, d / 2, 48)
    if axis == "X":
        return c.rotate([0, 90, 0]).translate([x1, y, z])
    return c.rotate([-90, 0, 0]).translate([y, x1, z])


def overlap(a, b):
    return (a ^ b).volume()


def move(s, t):
    return s.transform(np.asarray(t)[:3])


# ---- Arm parts, each in its own body frame
SKIP = {"36_cradle", "J6_HX-35H", "J6_horn", "38_round_tip_TPU", "claw_tie"}
arm = {"hand": [], "wrist": [], "fore": []}
hand_seen = {}
for p in json.loads((TALON / "sim/parts.json").read_text()):
    if p["body"] not in arm:
        continue
    pose = np.array(p["pose"])
    if p["name"] in SKIP or (p["body"] == "hand" and pose[0, 3] > 100):
        continue  # claw and the six J6 pieces
    mesh = tm.load(TALON / p["file"]).apply_transform(pose)
    mesh.merge_vertices()
    try:
        s = solid(mesh)
    except AssertionError:
        s = solid(mesh.convex_hull)  # multi-body screw head compounds
        print("  hull used for", p["name"])
    arm[p["body"]].append((p["name"], s))
    if p["body"] == "hand":
        hand_seen.setdefault(p["name"], []).append(s)
print({k: sorted({n for n, _ in v}) for k, v in arm.items()})

made = w.parts()
A, B, stub = (from_cq(made[k]) for k in ("A_talon_base", "B_palm_plate", "palm_stub"))
cup, band = hand_seen["12_roll_cup"][0], hand_seen["29_band"][0]

# ---- Datums and frame
bb = band.bounding_box()
record(
    "datums_match_source",
    abs(g.ECC - w.ECC) < 1e-6 and abs(bb[3] - w.MATE) < 0.01,
    ecc=g.ECC, band_distal_x=round(bb[3], 3), band_half_y=round(bb[4], 3), band_half_z=round(bb[5], 3),
)
T = w.HAND_TO_TALON
record("transform_right_handed", abs(np.linalg.det(T[:3, :3]) - 1) < 1e-12, det=float(np.linalg.det(T[:3, :3])))
record("crease_within_110", w.CREASE <= 110, crease_from_J4=w.CREASE)

# ---- Seating: a 0.05 mm slice either side of the joint
def section_area(s, x):
    return s.rotate([0, -90, 0]).slice(x).area()


slab = m3.Manifold.cube([0.05, 200, 200]).translate([w.MATE, -100, -100])
contact = overlap(A ^ slab, band.translate([0.05, 0, 0])) / 0.05
record("base_seats_on_band", contact > 250, contact_mm2=round(contact, 1))

# ---- Interference in the assembled pose
pairs = {}
new = {"A": A, "B": B, "stub": stub}
for n, s in new.items():
    for name, other in arm["hand"] + arm["wrist"]:
        v = overlap(s, other)
        if v > 1e-3:
            pairs[f"{n}/{name}"] = round(v, 4)
for a, b in (("A", "B"), ("B", "stub"), ("A", "stub")):
    v = overlap(new[a], new[b])
    if v > 0.05:
        pairs[f"{a}/{b}"] = round(v, 4)
record("no_static_interference", not pairs, overlaps_mm3=pairs)

# ---- The four original M3x25: clear through A and 29, thread into 12
seat = w.MATE + w.TIE_WEB
worst, bite, depth = 0, [], []
for y, z in w.TIES:
    shank = rod(3.0, seat - 25, seat, y, z)
    head = rod(5.7, seat + 0.001, seat + 1.65, y, z)
    worst = max(worst, overlap(shank, A), overlap(shank, band), overlap(head, A), overlap(head, B))
    ring = overlap(shank, cup)
    bite.append(round(68.0 - (seat - 25), 2))
    # Depth of the open pilot below the 68 mm face, on the real mesh.
    d = next((k for k in np.arange(0.25, 20, 0.25) if overlap(rod(2.0, 68 - k, 68, y, z), cup) > 1e-3), 20)
    depth.append(round(float(d - 0.25), 2))
    assert ring > 1, "screw does not meet the pilot"
record(
    "original_tie_screws_fit", worst < 1e-3 and min(depth) > max(bite),
    overlap_mm3=round(worst, 5), thread_in_cup_mm=bite, open_pilot_depth_mm=depth,
)
v = max(overlap(rod(5.7, seat + 0.01, seat + 80, y, z), A) for y, z in w.TIES)
v2 = max(overlap(rod(24, seat + 80, seat + 190, y, z), A) for y, z in w.TIES)
record("tie_driver_access_with_B_off", v < 1e-3 and v2 < 1e-3)

# ---- Palm screws M3x10 through B, then side screws M3x10 with nuts in A
ps = w.PLATE + w.HEAD_H
bad = 0
for y, z in w.palm_points():
    bad = max(bad, overlap(rod(3.0, ps, ps + 10, y, z), B), overlap(rod(5.7, ps - 80, ps - 0.01, y, z), B))
    bad = max(bad, overlap(rod(5.7, ps - 1.65, ps - 0.01, y, z), A))
record("palm_screws_and_driver", bad < 1e-3, reach_into_palm_mm=round(ps + 10 - w.CREASE, 2))
ss = w.BOSS_Y + w.FIT + w.SIDE_WEB
bad = 0
rest = A + B + stub + band + cup
for sign in (-1, 1):
    for z in (-w.SIDE_Z, w.SIDE_Z):
        def along(a, b, d):
            lo, hi = sorted((w.ECC + sign * a, w.ECC + sign * b))
            return rod(d, lo, hi, w.SIDE_X, z, "Y")
        bad = max(bad, overlap(along(ss - 10, ss, 3.0), rest), overlap(along(ss + 0.01, ss + 80, 5.7), rest))
        nut = m3.Manifold.cylinder(2.4, 5.5 / np.sqrt(3), 5.5 / np.sqrt(3), 6).rotate([-90, 0, 0])
        y0 = w.ECC + sign * (w.HOLLOW_Y + w.NUT_H) - (2.4 if sign > 0 else 0)
        bad = max(bad, overlap(nut.translate([w.SIDE_X, y0, z]), A))
tail = w.HOLLOW_Y + w.NUT_H - (ss - 10) # screw passes the nut seat by this much
record("side_screws_nuts_and_driver", bad < 1e-3 and tail >= 2.4, overlap_mm3=round(bad, 5),
       engagement_past_nut_seat_mm=round(tail, 2), gap_between_screw_tips_mm=round(2 * (ss - 10), 2))

# ---- B slides off along +X. Turned half a turn it must refuse to seat.
slide = max(overlap(B.translate([d, 0, 0]), A) for d in np.arange(0.05, 14, 0.5))
flip = overlap(B.translate([0, -w.ECC, 0]).rotate([180, 0, 0]).translate([0, w.ECC, 0]), A)
record("removal_path_and_key", slide < 0.05 and flip > 1, slide_mm3=round(slide, 4), reversed_mm3=round(flip, 2))

# ---- Electrical core: a 5264 plug (9.2 x 4.7) passes with the side screws out
core = m3.Manifold.cube([w.CREASE - w.MATE + 2, 4.7, 9.2]).translate([w.MATE - 1, w.ECC - 2.35, -4.6])
record("bus_plug_passes_core", overlap(core, A + B + stub) < 1e-3)

# ---- Tendon lanes: 2 mm sheath from the stop back along the cup
stop = w.CREASE - 1.5
hand_all = [s for _, s in arm["hand"]] + [A, B]
bad = max(overlap(rod(2.0, 32.0, stop, y, z), s) for y, z in w.lanes() for s in hand_all)
bad2 = max(overlap(rod(1.0, stop, w.CREASE + 10, y, z), s) for y, z in w.lanes() for s in (B, stub))
heads = [rod(5.7, ps - 1.65, ps, y, z) for y, z in w.palm_points()]
bad3 = max(overlap(rod(2.0, 32.0, stop, y, z), h) for y, z in w.lanes() for h in heads)
record("tendon_lanes_clear", max(bad, bad2, bad3) < 1e-3, sheath_mm3=round(bad, 5), tendon_mm3=round(bad2, 5))

# ---- Motion: roll and pitch over the full software window
def roll(a):
    return g.translate(y=g.ECC) @ g.rotate("x", a) @ g.translate(y=-g.ECC)


rolls = np.linspace(g.LOW[4], g.HIGH[4], 25)
pitches = np.linspace(g.LOW[3], g.HIGH[3], 20)
# Convex hulls enclose the parts, so these gaps can only be under-reported.
wrist = [s.hull() if n != "08_wrist" else s for n, s in arm["wrist"]]
body = (A + B + stub).hull()
gap = min(move(body, roll(r)).min_gap(o, 60) for r in rolls for o in wrist)
record("roll_sweep_vs_wrist", gap > 2, min_gap_mm=round(gap, 2), poses=len(rolls))
sheath = m3.Manifold.batch_boolean([rod(2.0, 32.0, 80, y, z) for y, z in w.lanes()], m3.OpType.Add)
gap = min(move(sheath, roll(r)).min_gap(o, 40) for r in rolls for o in wrist)
record("roll_sweep_sheath_beside_cup", gap > 1, min_gap_mm=round(gap, 2), sheath_from_x=32)
fore = [s.hull().translate([-g.FORE, 0, 0]) for _, s in arm["fore"]]
gap = min(
    move(body, g.rotate("y", -p) @ roll(r)).min_gap(o, 60) for p in pitches for r in rolls[::3] for o in fore
)
record("pitch_roll_sweep_vs_forearm", gap > 5, min_gap_mm=round(gap, 2), poses=len(pitches) * len(rolls[::3]))

# ---- Files on disk
for f in sorted((w.HERE / "stl").glob("*.stl")):
    mesh = tm.load(f)
    record(f"stl_{f.stem}", mesh.is_watertight and mesh.body_count == 1 and abs(mesh.bounds[0][2]) < 1e-3,
           size_mm=mesh.extents.round(2).tolist(), volume_cm3=round(mesh.volume / 1000, 2))
back = cq.importers.importStep(str(w.HERE / "step/wrist_adapter_hand_frame.step")).val().BoundingBox()
record("assembly_step_in_hand_frame", abs(back.ymax) < 0.01 and abs(back.xmax - 30) < 0.01 and abs(back.zmax - (w.ECC + 25.3)) < 0.01,
       y=[round(back.ymin, 2), round(back.ymax, 2)], x=[round(back.xmin, 2), round(back.xmax, 2)], z=[round(back.zmin, 2), round(back.zmax, 2)])

# ---- What the arm can carry: same static shoulder moment as the claw plus a 20 g cube at full reach
sys.path.insert(0, str(ARM))
import mujoco as mj  # noqa: E402

m = mj.MjModel.from_xml_path(str(TALON / "sim/deskarm.xml"))
hand, hook = m.body("hand"), m.body("hook")
kept = 49.0 + sum(s.volume() / 1000 * 1.24 for n in ("12_roll_cup", "29_band", "23_collar") for s in hand_seen[n])
kept_x = 48.0
total = (hand.mass[0] + hook.mass[0]) * 1000
moment = 1000 * (hand.mass[0] * hand.ipos[0] + hook.mass[0] * hook.ipos[0]) * 1000 - kept * kept_x
removed = total - kept
reach = g.UPPER + g.FORE
adapter = (A.volume() + B.volume()) / 1000 * 1.27 + 12
com = w.CREASE + 75  # assumed hand centre of mass, 75 mm past the crease
target = removed * reach + moment + 20 * (reach + g.TIP)
budget = (target - adapter * (reach + 93)) / (reach + com)
report["mass_estimate_g"] = {
    "claw_and_J6_removed": round(removed), "adapter_solid_petg_plus_screws": round(adapter),
    "hand_budget_for_same_shoulder_moment": round(budget),
    "assumes": "arm horizontal, hand centre of mass 75 mm past crease, claw compared with a 20 g cube",
}
print(report["mass_estimate_g"])
report["sheath_roll_chord_mm"] = round(float(2 * np.hypot(w.LANE_X, w.LANE_Z[-1]) * np.sin(g.HIGH[4] / 2)), 1)
print("sheath end travel, neutral to 84 deg:", report["sheath_roll_chord_mm"], "mm")
(w.HERE / "check_report.json").write_text(json.dumps(report, indent=2) + "\n")
print("FAILED:" if failed else "all checks passed", failed or "")
sys.exit(bool(failed))
