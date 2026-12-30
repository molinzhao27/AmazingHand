"""Trial index parts with the check cord fitted. Writes step/, stl/ and cad.json, about 1 min.

    python cad.py

Takes the approved index parts and only removes material, inside their outlines. Nothing in ../assembly changes.
Frame: digits/digit.py (MCP pin at the origin, +Y to the tip, +Z back of the hand, +X towards the middle finger).
"""

import json
from math import cos, pi, radians, sin, tan

import cadquery as cq
import numpy as np
from cadquery import Solid, Vector

from strap import BRAID, CHILD_DEG, CORD_X, DIP_FLOOR, DIP_Z, HERE, SPRING, Path3, digit, poses
from hardware.knuckles import module as K
from hardware.wear.lips import loaded
from mechanism import dimensions

NAME = "index"
SPEC = dimensions()[NAME]
D = digit.Dims(SPEC.lengths, SPEC.widths)
PATH = Path3(D)
HOLE = 1.1  # tunnels for 0.5 mm braid
RIB = 1.7  # the new groove runs from here to the edge of the tongue; the old centre groove ends at 1.0
POCKET_D, POCKET_X = 4.0, 4.2  # spring trough, open on the side of the proximal bone
KNOT_D, KNOT_DEEP = 1.8, 1.4  # counterbore in the base
SPARE = 0.6  # free room at each end of the spring's travel
SCREW_Y, SCREW_Z, RECESS_D, RECESS_DEEP = 85.2, 1.2, 4.2, 1.9  # M2x4 cheese head, winds and clamps the braid
SIDE_HOLE_Y = 81.6

rod, box = digit._rod, digit._box
at = lambda p, x=CORD_X: np.array([x, *p], float)


def flare(p, into):
    """Eased tunnel mouth. into: +1 if the tunnel runs towards the tip from here. Cones survive STEP, spheres may not."""
    x, y, z = map(float, p)
    return Solid.makeCone(1.0, HOLE / 2 - 0.05, 1.3, Vector(x, y - into * 0.3, z), Vector(0, into, 0))


def shoulder(j, floor):
    """Widen the tongue's exposed rim on the cord's side, down to `floor` from the pin."""
    a0, a1 = -90 + D.beta[j] + digit.STOP_GAP, 90 - digit.DORSAL_SPLIT - digit.EXT_STOP_GAP
    edge = D.t[j] / 2 + 0.5
    ring = digit._cyl_x(D.piv[j], D.R[j] + 1, RIB, edge).cut(digit._cyl_x(D.piv[j], floor, RIB - 1, edge + 1))
    return ring.cut(digit._sector(D.piv[j], a0, a1))


def funnel(mouth, end, x):
    """Tunnel from a bone mouth to the trough. It widens so the cord never rubs while the spring slides."""
    p, q = at(mouth), at(end, (CORD_X + x) / 2 + 0.3)
    v = Vector(*(q - p))
    return Solid.makeCone(HOLE / 2, 0.95, v.Length, Vector(*p), v)


def travel():
    """How far each spring hook moves along the bone from rest, over all joint angles. + is towards the PIP."""
    q0 = np.array(SPEC.rest, float)
    c = lambda j, a: PATH.crossing(j, a)[0]
    near = [c(0, q0[0]) - c(0, a) for a in (9.5, 90)]
    far = [c(1, a) + c(2, b) - c(1, q0[1]) - c(2, q0[2]) for a, b in ((0, 0), (100, 75))]
    return near, far


def layout():
    """Spring seat on the diagonal of the proximal bone, joints at rest."""
    a, b = (np.array(p) for p in PATH.bone_runs()[0])
    u = (b - a) / np.linalg.norm(b - a)
    near, far = travel()
    body = SPRING["free"] + 2 * SPRING["wire"]  # over the loops
    lo, hi = near[0] - SPARE, body + far[1] + SPARE
    room = np.linalg.norm(b - a)
    start = (room - (hi - lo)) / 2  # trough centred between the two mouths
    hook = start - lo  # near hook at rest, from mouth a
    return dict(a=a, b=b, u=u, room=room, trough=(start, start + hi - lo), hook=hook, body=body, near=near, far=far)


L = layout()


def tools():
    (a, b), (c, d) = PATH.bone_runs()
    r0, pip = D.line_r[0], D.piv[1]
    slot = digit._guide_y(D, 0)[0]
    rear = -K.SPECS[NAME].pivot + (4.9**2 - CORD_X**2) ** 0.5  # curved wall of the socket for the fixed plate
    p0, p1 = (L["a"] + L["u"] * s for s in L["trough"])
    trough = rod(at(p0, POCKET_X), at(p1, POCKET_X), POCKET_D)
    q0, q1 = L["a"] + L["u"] * (L["trough"][0] + 1), L["a"] + L["u"] * (L["trough"][1] - 1)
    n = np.array([-L["u"][1], L["u"][0]]) * POCKET_D / 2
    side = digit.Wire.makePolygon([Vector(POCKET_X, *map(float, v)) for v in (p0 - n, p1 - n, p1 + n, p0 + n)], close=True)
    trough = trough.fuse(Solid.extrudeLinear(side, [], Vector(10, 0, 0))).clean()
    inner = POCKET_X - POCKET_D / 2 + SPRING["od"] / 2  # the pull holds the spring against the inner wall
    entry = (D.piv[2] + DIP_Z * tan(radians(CHILD_DEG)), DIP_Z)
    end = (SIDE_HOLE_Y, SCREW_Z)
    face = D.W[2] / 2
    return {
        "base": [rod(at((slot + 1, -r0)), at((rear - 2, -r0)), HOLE), flare(at((slot, -r0)), -1),
                 rod(at((rear + KNOT_DEEP, -r0)), at((rear - 2, -r0)), KNOT_D)],
        "proximal": [shoulder(0, r0 - digit.CHANNEL_D / 2), flare(at(a), 1), flare(at(b), -1), trough,
                     funnel(a, q0, inner), funnel(b, q1, inner)],
        "middle": [shoulder(1, D.line_r[1] - digit.CHANNEL_D / 2), flare(at(c), 1), flare(at(d), -1), rod(at(c), at(d), HOLE)],
        "distal": [shoulder(2, DIP_FLOOR), flare(at(entry), 1), rod(at(entry), at(end), HOLE),
                   rod(at(end), at(end, 10), HOLE),
                   rod((face - RECESS_DEEP, SCREW_Y, SCREW_Z), (face + 3, SCREW_Y, SCREW_Z), RECESS_D),
                   box(face - 0.8, face + 3, SIDE_HOLE_Y - HOLE / 2, SCREW_Y, SCREW_Z - HOLE / 2, SCREW_Z + HOLE / 2),
                   rod((-0.6, SCREW_Y, SCREW_Z), (face, SCREW_Y, SCREW_Z), digit.SET_SCREW_PILOT)],
    }


def hardware():
    """Bought parts at rest, in each bone's straight frame."""
    inner = POCKET_X - POCKET_D / 2 + SPRING["od"] / 2
    s0 = L["a"] + L["u"] * L["hook"]
    s1 = s0 + L["u"] * L["body"]
    face = D.W[2] / 2 - RECESS_DEEP + BRAID
    rear = -K.SPECS[NAME].pivot + (4.9**2 - CORD_X**2) ** 0.5 + KNOT_DEEP
    screw = rod((face, SCREW_Y, SCREW_Z), (face + 1.3, SCREW_Y, SCREW_Z), 3.8).fuse(
        rod((face - 4, SCREW_Y, SCREW_Z), (face, SCREW_Y, SCREW_Z), 1.55))
    return {"spring": (1, rod(at(s0, inner), at(s1, inner), SPRING["od"])),
            "clamp_screw": (3, screw), "knot": (0, rod(at((rear - 1.4, -D.line_r[0])), at((rear, -D.line_r[0])), 1.5))}


def turn(p, q, upto):
    """Straight-frame point p of bone `upto` at joint angles q."""
    p = np.array(p, float)
    for j in reversed(range(upto)):
        y, z = p[1] - D.piv[j], p[2]
        a = radians(q[j])
        p = np.array([p[0], D.piv[j] + y * cos(a) + z * sin(a), -y * sin(a) + z * cos(a)])
    return p


def wrap(j, q):
    """Points of a dorsal crossing in the frame of the near bone, following the groove floor."""
    z, r = PATH.pip if j == 1 else PATH.dip
    p = np.array(PATH.exit(j, z))
    e = np.array(digit._turn((z * tan(radians(CHILD_DEG)), z), q[j]))
    if digit._span(p, e, r)[1] < r - 1e-9 or q[j] < 1e-6:
        pts = [p, e]
    else:
        ang = lambda v: np.arctan2(v[1], v[0])
        a = ang(p) - np.arccos(r / np.linalg.norm(p))
        b = ang(e) + np.arccos(min(1, r / np.linalg.norm(e)))
        n = max(3, int(abs(a - b) / radians(6)))
        pts = [p, *[np.array([cos(t), sin(t)]) * r for t in np.linspace(a, b, n)], e] if a > b else [p, e]
    return [at((D.piv[j] + v[0], v[1])) for v in pts]


def line(q):
    """The visible cord as two polylines, base to spring and spring to fingertip."""
    (a, b), (c, d) = PATH.bone_runs()
    q0 = np.array(SPEC.rest, float)
    s = lambda j, x: PATH.crossing(j, x)[0]
    inner = POCKET_X - POCKET_D / 2 + SPRING["od"] / 2
    near = L["hook"] + s(0, q0[0]) - s(0, q[0])
    far = L["hook"] + L["body"] + s(1, q[1]) + s(2, q[2]) - s(1, q0[1]) - s(2, q0[2])
    slot = digit._guide_y(D, 0)[0]
    first = [at((slot - 1.2, -D.line_r[0])), at((slot, -D.line_r[0])), turn(at(a), q, 1), turn(at(L["a"] + L["u"] * near, inner), q, 1)]
    second = [turn(at(L["a"] + L["u"] * far, inner), q, 1)]
    second += [turn(p, q, 1) for p in wrap(1, q)] + [turn(at(d), q, 2)] + [turn(p, q, 2) for p in wrap(2, q)][1:]
    second += [turn(at((SIDE_HOLE_Y, SCREW_Z)), q, 3)]
    return [first, second]


def tube(points, dia):
    out = None
    for p, q in zip(points, points[1:]):
        if np.linalg.norm(q - p) > 1e-6:
            s = rod(tuple(p), tuple(q), dia)
            out = s if out is None else out.fuse(s)
    return out


def pose(shape, q, bone):
    for j in reversed(range(bone)):
        shape = shape.rotate(Vector(0, D.piv[j], 0), Vector(1, D.piv[j], 0), -q[j])
    return shape


def section(shape, y):
    """Area and second moments of a bone's cross section."""
    f = shape.intersect(cq.Face.makePlane(40, 40, (0, y, 0), (0, 1, 0)))
    v = Solid.extrudeLinear(f.Faces()[0], Vector(0, 1, 0)) if len(f.Faces()) == 1 else cq.Compound.makeCompound(
        [Solid.extrudeLinear(k, Vector(0, 1, 0)) for k in f.Faces()])
    m = cq.Shape.matrixOfInertia(v)
    c = 1 / 12 * v.Volume()
    return np.array([v.Volume(), m[0][0] - c, m[2][2] - c])  # area, stiffness against finger bending, sideways


def build():
    old = digit.build_digit(SPEC.lengths, SPEC.widths, SPEC.rest, screw_side=-1, mouth=loaded)
    old["base"] = K._local(NAME)[2]
    new = dict(old)
    for k, cuts in tools().items():
        new[k] = digit._solid(k, old[k].cut(*cuts))
    return old, new


BONES = ("base", "proximal", "middle", "distal")


def bone_of(name):
    return int(name[3:]) if name.startswith("pin") else BONES.index(name)


def check(old, new):
    rows = {}
    for k in BONES:
        a, b = old[k], new[k]
        rows[k] = dict(volume_mm3=b.Volume(), removed_mm3=a.Volume() - b.Volume(), added_mm3=b.cut(a).Volume(), solids=len(b.Solids()))
    bits = hardware()
    clash = {}
    spring_len = {}
    cases = {**{k: v for k, v in poses().items() if k in ("rest", "straight", "curl", "fist")},
             "mcp_held": np.array([28, 90, 60.0]), "mcp_open_rest_bent": np.array([10, 100, 75.0]), "limit": np.array([90, 100, 75.0])}
    for name, q in cases.items():
        solids = {k: pose(s, q, bone_of(k)) for k, s in new.items()}
        cords = line(q)
        spring_len[name] = float(np.linalg.norm(cords[1][0] - cords[0][-1])) - L["body"]
        shapes = {"cord_a": tube(cords[0], BRAID - 0.06), "cord_b": tube(cords[1], BRAID - 0.06),
                  "spring": rod(tuple(cords[0][-1]), tuple(cords[1][0]), SPRING["od"] - 0.02),
                  **{k: pose(s, q, b) for k, (b, s) in bits.items() if k != "spring"}}
        for k, s in shapes.items():
            for p, o in solids.items():
                if k == "clamp_screw" and p == "distal":
                    continue  # its thread cuts into the 1.6 mm pilot
                v = s.intersect(o).Volume()
                if v > 1e-3:
                    clash[f"{name}: {k} in {p}"] = v
    g, fixed = K._local(NAME)[:2]  # knuckle plate and clevis, which the finger base swings on
    for swing in np.linspace(*g.k.limits, 6):
        for q in (poses()["rest"], poses()["fist"], poses()["straight"]):
            for k, s in {"knot": bits["knot"][1], "cord": tube(line(q)[0], BRAID)}.items():
                v = g.turn(s, swing).intersect(fixed).Volume()
                if v > 1e-3:
                    clash[f"swing {swing:.0f}: {k} in clevis"] = v
    gap = min(g.turn(bits["knot"][1], w).distance(fixed) for w in np.linspace(*g.k.limits, 6))
    mid = [float((L["a"] + L["u"] * s)[0]) for s in np.linspace(*L["trough"], 9)[1:-1]]
    kept = np.min([section(new["proximal"], y) / section(old["proximal"], y) for y in mid], axis=0)
    return dict(parts=rows, clash_mm3=clash, knot_to_clevis_mm=gap, spring_open_mm=spring_len,
                section_kept=dict(area=kept[0], finger_bending=kept[1], sideways_bending=kept[2]))


def walls():
    """Nominal walls left between the new cuts and what is already there."""
    inner = POCKET_X - POCKET_D / 2
    return dict(trough_to_centre_tunnels=inner - digit.CHANNEL_D / 2, tunnel_to_centre_tunnels=CORD_X - HOLE / 2 - digit.CHANNEL_D / 2,
                rib_between_grooves=RIB - digit.GROOVE_W / 2, groove_ledge_width=min(D.t) / 2 - RIB, dip_floor_to_pin_bore=DIP_FLOOR - digit.PIN_RUN_D / 2,
                base_under_knot=(digit._guide_y(D, 0)[0] - (-K.SPECS[NAME].pivot + (4.9**2 - CORD_X**2) ** 0.5 + KNOT_DEEP)))


def main():
    from build_hand import Part

    old, new = build()
    rep = check(old, new)
    bits = hardware()
    metal = {k: s for k, (b, s) in bits.items() if k != "knot"}
    lost = sum(r["removed_mm3"] for r in rep["parts"].values()) * 1.27e-3 * 0.9
    spring_g = pi / 4 * SPRING["wire"] ** 2 * pi * (SPRING["od"] - SPRING["wire"]) * (SPRING["free"] - 2 * 2.5) / SPRING["wire"] * 7.85e-3
    screw_g = metal["clamp_screw"].Volume() * 7.85e-3
    rep.update(walls_mm=walls(), spring=SPRING, trough_mm=L["trough"][1] - L["trough"][0],
               mass_g=dict(plastic_removed=lost, spring=spring_g, screw=screw_g, net=spring_g + screw_g - lost))
    (HERE / "step").mkdir(exist_ok=True)
    (HERE / "stl").mkdir(exist_ok=True)
    rep["mesh_closed"] = {}
    # The straight finger frame puts the fork tips in midair. Match the
    # sliced hand links on their flat sides, using the same rest frame.
    q = poses()["rest"]
    place = K._loc(np.asarray(SPEC.frame, float))
    parts = json.loads((HERE.parent / "assembly/hand_10.json").read_text())["parts"]
    rep["print_sizes_mm"] = {}
    for k in BONES:
        shape = pose(new[k], q, bone_of(k)).moved(place)
        mesh = Part(f"index_{k}_trial", "link", shape).mesh()
        mesh.apply_transform(np.linalg.inv(np.array(parts[f"index_{k}"]["print_to_hand"])))
        mesh.apply_translation([*-mesh.bounds.mean(0)[:2], -mesh.bounds[0, 2]])
        rep["mesh_closed"][k] = bool(mesh.is_volume and mesh.body_count == 1)
        rep["print_sizes_mm"][k] = mesh.extents.round(3).tolist()
        mesh.export(HERE / f"stl/index_{k}_trial.stl")
    a = cq.Assembly(name="index_check_cord_rest")
    colour = dict(base="#64817f", spring="#cd8841", clamp_screw="#a8b6ba", knot="#c0392b")
    for k, s in new.items():
        s = digit.step_link(s) if k in BONES[1:] else s
        a.add(pose(s, q, bone_of(k)), name=k, color=cq.Color(colour.get(k, "#85979b" if k.startswith("pin") else "#e2e3df")))
    for k, (b, s) in bits.items():
        a.add(pose(s, q, b), name=k, color=cq.Color(colour[k]))
    for i, pts in enumerate(line(q)):
        a.add(tube(pts, BRAID), name=f"cord_{i}", color=cq.Color("#c0392b"))
    a.export(str(HERE / "step/index_check_cord_rest.step"))
    back = cq.importers.importStep(str(HERE / "step/index_check_cord_rest.step")).val()
    rep["step_solids"] = len(back.Solids())
    want = [new[k].Volume() for k in BONES]
    rep["step_volume_error_mm3"] = max(min(abs(v.Volume() - w) for v in back.Solids()) for w in want)
    rep["checks"] = dict(
        only_removes_material=max(r["added_mm3"] for r in rep["parts"].values()) < 1e-3,
        one_solid_each=all(r["solids"] == 1 for r in rep["parts"].values()), meshes_closed=all(rep["mesh_closed"].values()),
        cord_and_spring_clear=not rep["clash_mm3"], step_reopens=back.isValid() and rep["step_volume_error_mm3"] < 0.5,
        spring_within_rating=max(rep["spring_open_mm"].values()) < SPRING["max_length"] - SPRING["free"])
    text = json.dumps(rep, indent=1, default=lambda v: v.tolist() if hasattr(v, "tolist") else str(v))
    (HERE / "cad.json").write_text(json.dumps(json.loads(text, parse_float=lambda x: round(float(x), 3)), indent=1) + "\n")
    print((HERE / "cad.json").read_text())
    assert all(rep["checks"].values())


if __name__ == "__main__":
    main()
