"""Write stl/, step/, assembly.glb and drive.json.   python build_drive.py   (about 15 s)"""

import json
from concurrent.futures import ProcessPoolExecutor
from functools import cache

import cadquery as cq
import numpy as np
import trimesh

import drive as d

OUT = d.HERE
BAY = d.PITCH * 4 + 2 * (d.SIDE + d.FLANGE_W)  # width of one bank and its rack
COLORS = {"deck": (70, 78, 90), "cover": (225, 228, 232), "rack": (120, 128, 140), "spool": (240, 150, 40),
          "stop": (50, 130, 215), "servo": (40, 42, 46), "horn": (250, 250, 245), "steel": (170, 175, 182), "line": (215, 25, 40)}


@cache
def mesh_of(shape, turn=0.15):
    v, t = shape.val().tessellate(0.02, turn)
    m = trimesh.Trimesh(np.array([p.toTuple() for p in v]), np.array(t), process=True)
    m.merge_vertices()
    return m


def move(x=0, y=0, z=0, rot_z=0):
    a = trimesh.transformations.rotation_matrix(np.deg2rad(rot_z), (0, 0, 1))
    a[:3, 3] = x, y, z
    return a


def servo_mesh():
    """scs0009.stl in the channel frame: mesh -Y is the output axis, mesh +Z is the long end."""
    m = trimesh.load(d.MESHES / "scs0009.stl")
    m.apply_scale(1000)
    a = np.eye(4)
    a[:3, :3] = [[-1, 0, 0], [0, 0, -1], [0, -1, 0]]
    a[2, 3] = d.CASE_TOP - (-m.bounds[0][1] - d.SPLINE_L)
    m.apply_transform(a)
    return m


def horn_mesh():
    m = trimesh.load(d.MESHES / "custom_servo_horn.stl")
    m.apply_scale(1000)
    return m


def tube(points, r, sections=10):
    segs = [trimesh.creation.cylinder(r, segment=(p, q), sections=sections) for p, q in zip(points, points[1:])
            if np.linalg.norm(np.subtract(p, q)) > 1e-6]
    return trimesh.util.concatenate(segs)


# name: (solid in its installed frame, printed upside down, quantity in the full kit, in the first print, note)
PRINTED = {
    "spool": (d.spool, True, 10, 1, "top flange on the bed, horn pocket up"),
    "sheath_stop": (d.stop, True, 10, 1, "sheath slot on the bed, nut slot up"),
    "deck_5ch": (lambda: d.deck(5), False, 2, 0, "servo side on the bed"),
    "cover_A_curls": (lambda: d.cover(d.BANKS["A"]), False, 1, 0, "text up"),
    "cover_B_splays": (lambda: d.cover(d.BANKS["B"]), False, 1, 0, "text up"),
    "rack_bay": (lambda: d.rack(5), False, 2, 0, "base on the bed"),
    "test_deck_1ch": (lambda: d.deck(1), False, 0, 1, "servo side on the bed"),
    "test_cover_1ch": (lambda: d.cover(["index_curl"]), False, 0, 1, "text up"),
    "test_stand_1ch": (lambda: d.rack(1), False, 0, 1, "base on the bed"),
    "fit_coupon": (d.coupon, False, 0, 1, "print first"),
}


@cache
def solid(name):
    return PRINTED[name][0]()


def exits():
    rows = []
    for b, (bank, names) in enumerate(d.BANKS.items()):
        x0 = (b - 1) * BAY + d.SIDE + d.FLANGE_W
        for k, name in enumerate(names):
            x, z = x0 + d.PITCH * k, -d.DESK_Z
            nose = d.SHOULDER + d.STOP_L + d.NOSE_L
            rows.append({
                "channel": name, "bank": bank, "slot": k + 1, "servo_axis_xy": [x, 0.0],
                "sheath_seat_xyz": [x + d.R_PITCH, d.SHOULDER + d.LEDGE, round(z + d.LINE_Z, 3)],
                "tendon_exit_xyz": [x + d.R_PITCH, nose, round(z + d.LINE_Z, 3)],
                "direction": [0, 1, 0],
            })
    return rows


BOM = [
    # item, full kit, one channel, status, use
    ("Feetech SCS0009 servo", 10, 1, "same servo as the original hand", "drive"),
    ("AmazingHand reworked cross horn (one arm, M2 tap at 5 mm)", 10, 1, "original part, original rework", "drive"),
    ("M2x4 servo centre screw", 10, 1, "supplied with the servo (assembly guide p. 5)", "horn to spline"),
    ("2x7 servo self-tapper", 20, 2, "supplied with the servo (assembly guide p. 5)", "servo ears to deck"),
    ("M2x8 pan or cap head, head at most 4.0 wide", 10, 1, "buy", "spool to horn arm"),
    ("M2 nut", 10, 1, "same nut the original horn uses", "under the horn arm"),
    ("M3x20 socket head cap screw", 10, 1, "buy", "sheath stop take-up"),
    ("M3x16 socket or button head", 14, 3, "buy", "cover to deck"),
    ("M3x12 socket or button head", 8, 4, "buy", "bank to rack"),
    ("M3x25 screw", 2, 0, "buy, same size as the wrist uses", "rack bay to rack bay"),
    ("M3 nut, 5.5 across flats, 2.4 thick", 34, 8, "buy", "jack, cover, bank, rack"),
    ("M3 washer", 4, 0, "buy", "rack bay to rack bay"),
    ("Cable tie, 2.5 wide", 20, 2, "buy", "sheath clamp and wiring"),
    ("Braided line, 0.5 mm", "10 runs", "1 run", "buy, strength to be chosen", "tendon"),
    ("Sheath, 2.0 OD / 1.0 ID", "10 runs", "1 run", "buy, material to be chosen", "tendon"),
    ("Wood screw up to 4 mm, or a desk clamp on the 26 mm rear lip", 8, 2, "buy", "rack to desk"),
]

MEASURE = [
    {"what": "Horn hub outside diameter", "expected_mm": 2 * d.HUB_R, "ok_mm": [5.6, 6.0], "if_not": "HUB_R"},
    {"what": "Horn arm thickness at the hole", "expected_mm": d.ARM_T, "ok_mm": [1.3, 1.6], "if_not": "ARM_T"},
    {"what": "Hub height above the arm top", "expected_mm": d.HUB_TOP - d.ARM_T, "ok_mm": [0.3, 0.65], "if_not": "HUB_TOP"},
    {"what": "Hub length below the arm", "expected_mm": -d.HUB_BOTTOM, "ok_mm": [2.4, 2.8], "if_not": "HUB_BOTTOM"},
    {"what": "Arm hole centre to horn centre", "expected_mm": d.ARM_HOLE, "ok_mm": [4.85, 5.15], "if_not": "ARM_HOLE"},
    {"what": "Arm width at the hole, after trimming", "expected_mm": 2 * d.ARM_R, "ok_mm": [4.0, 4.4], "if_not": "ARM_R, or file the arm"},
    {"what": "Gap between horn and servo case with the M2x4 tight", "expected_mm": d.HORN_GAP, "ok_mm": [0.1, 0.6], "if_not": "HORN_GAP"},
    {"what": "Sheath outside diameter", "expected_mm": d.SHEATH_OD, "ok_mm": [1.9, 2.05], "if_not": "SHEATH_SLOT, use the coupon"},
    {"what": "Line diameter under light pull", "expected_mm": d.LINE_D, "ok_mm": [0.4, 0.6], "if_not": "LINE_D (moves the pitch radius)"},
    {"what": "Finished knot or crimp width", "expected_mm": 2.2, "ok_mm": [1.8, 3.2], "if_not": "retie, or add a washer up to 3.2"},
    {"what": "Line pulled in from 0 to 240 deg, at the sheath end", "expected_mm": round(d.throw(), 2), "ok_mm": [24.6, 25.7], "if_not": "check the knot and the line diameter"},
]


def assembly_scene():
    s = trimesh.Scene()

    def add(kind, name, mesh, *places):
        mesh = mesh.copy()
        mesh.visual = trimesh.visual.TextureVisuals(material=trimesh.visual.material.PBRMaterial(
            baseColorFactor=[*COLORS[kind], 255], metallicFactor=0.1, roughnessFactor=0.7))
        s.add_geometry(mesh, node_name=f"{name}_1", geom_name=name, transform=places[0])
        for i, a in enumerate(places[1:], 2):  # one mesh, many instances
            s.graph.update(frame_to=f"{name}_{i}", matrix=a, geometry=name)

    ch = [(e["servo_axis_xy"][0], 0, -d.DESK_Z) for e in exits()]
    bays = [(ch[0][0], 0, -d.DESK_Z), (ch[5][0], 0, -d.DESK_Z)]
    turn = d.spool_angle(0)
    on = [move(x, y, z + d.ARM_Z, turn) for x, y, z in ch]
    flat = [move(*c) for c in ch]
    add("deck", "deck_5ch", mesh_of(solid("deck_5ch")), *[move(*b) for b in bays])
    add("rack", "rack_bay", mesh_of(solid("rack_bay")), *[move(*b) for b in bays])
    add("cover", "cover_A_curls", mesh_of(solid("cover_A_curls")), move(*bays[0]))
    add("cover", "cover_B_splays", mesh_of(solid("cover_B_splays")), move(*bays[1]))
    add("servo", "scs0009", servo_mesh(), *flat)
    add("horn", "servo_horn", horn_mesh(), *on)
    add("spool", "spool", mesh_of(solid("spool")), *on)
    add("steel", "clamp_screw", mesh_of(d.clamp_hardware()), *on)
    add("steel", "jack_screw", mesh_of(d.jack_hardware()), *flat)
    add("stop", "sheath_stop", mesh_of(solid("sheath_stop")), *flat)
    add("line", "line", tube(d.line_path(0), d.LINE_D / 2), *flat)
    return s


def write_part(name):
    _, flip, full, first, note = PRINTED[name]
    cq.exporters.export(solid(name), str(OUT / f"step/{name}.step"))
    m = mesh_of(solid(name)).copy()
    if flip:
        m.apply_transform(trimesh.transformations.rotation_matrix(np.pi, (1, 0, 0)))
    m.apply_translation([*(-m.bounds.mean(axis=0)[:2]), -m.bounds[0][2]])
    m.export(OUT / f"stl/{name}.stl")
    return {"stl": f"stl/{name}.stl", "step": f"step/{name}.step", "qty_full_kit": full, "qty_first_print": first,
            "size_mm": [round(v, 2) for v in m.extents.tolist()], "solid_cm3": round(m.volume / 1000, 2), "orientation": note, "supports": False}


def write_step_assembly():
    a = cq.Assembly(name="one_channel")
    spin = cq.Location(cq.Vector(0, 0, d.ARM_Z), cq.Vector(0, 0, 1), d.spool_angle(0))
    for name, shape, loc, c in [
        ("deck", solid("test_deck_1ch"), None, "deck"), ("cover", solid("test_cover_1ch"), None, "cover"), ("stand", solid("test_stand_1ch"), None, "rack"),
        ("servo_envelope", d.servo(), None, "servo"), ("horn", d.horn(), spin, "horn"), ("spool", solid("spool"), spin, "spool"),
        ("clamp_screw_nut", d.clamp_hardware(), spin, "steel"), ("sheath_stop", solid("sheath_stop"), None, "stop"), ("jack_screw", d.jack_hardware(), None, "steel"),
    ]:
        a.add(shape, name=name, loc=loc or cq.Location(), color=cq.Color(*[v / 255 for v in COLORS[c]]))
    a.export(str(OUT / "step/assembly_one_channel.step"))


def write_glb():
    assembly_scene().export(OUT / "assembly.glb")


def main():
    for sub in ("stl", "step"):
        (OUT / sub).mkdir(exist_ok=True)
    with ProcessPoolExecutor(5) as pool:
        extra = [pool.submit(write_glb), pool.submit(write_step_assembly)]
        parts = dict(zip(PRINTED, pool.map(write_part, PRINTED)))
        for job in extra:
            job.result()

    anchor = d.on_circle(d.KNOT_R, d.ANCHOR_DEG)
    data = {
        "units": "mm, degrees, N",
        "status": "CAD checked. Nothing printed, assembled or loaded.",
        "frame": "Rack: origin on the desk midway between the bays, y = 0 on the servo axes, +Y to the hand, +Z up",
        "drive": {
            "pitch_radius": d.R_PITCH, "groove_floor_radius": d.FLOOR_R, "usable_deg": d.USE_DEG, "usable_throw": round(d.throw(), 3),
            "wrap_at_release_deg": d.PRE_DEG, "wrap_at_full_pull_deg": d.PRE_DEG + d.USE_DEG,
            "wrap_at_electrical_end_deg": d.PRE_DEG + d.USE_DEG + d.OVER_DEG,
            "servo_counts": {"released": d.counts(0), "full_pull": d.counts(d.USE_DEG), "sense": "rising count winds in; confirm at first power-up"},
            "arm_angle_released_deg": round((d.spool_angle(0) + d.ARM_DEG) % 360, 1), "spline_step_deg": 18,
            "anchor_in_spool_frame": [round(v, 3) for v in anchor], "takeup": d.TAKEUP,
            "line_pull_at_rated_torque": round(d.RATED_NM / d.R_PITCH * 1000, 1), "line_pull_at_stall": round(d.STALL_NM / d.R_PITCH * 1000, 1),
        },
        "rack": {
            "bays": 2, "bay_pitch": BAY, "overall": [2 * BAY, d.FRONT - d.BACK + d.CLAMP_LIP, round(-d.DESK_Z + d.DECK_TOP + d.COVER_T, 2)],
            "y_range_printed": [d.BACK - d.CLAMP_LIP, d.FRONT], "sheath_nose_y": [46.5, 46.5 + d.TAKEUP],
            "channel_pitch": d.PITCH, "exit_height": -d.DESK_Z + d.LINE_Z,
        },
        "channels": exits(),
        "exit_note": "At zero take-up. Take-up moves seat and exit by 0 to 8 mm along +Y.",
        "parts": parts,
        "bom": [dict(zip(("item", "qty_full_kit", "qty_one_channel", "source", "use"), row)) for row in BOM],
        "measure_before_final_print": MEASURE,
        "servo_source": "https://files.seeedstudio.com/products/Feetech/SCS0009-Specifications.pdf",
    }
    (OUT / "drive.json").write_text(json.dumps(data, indent=1) + "\n")
    print(json.dumps({k: (v["size_mm"], v["solid_cm3"]) for k, v in parts.items()}, indent=0))


if __name__ == "__main__":
    main()
