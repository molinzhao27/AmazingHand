"""Checks of the drive against the stock servo and horn meshes and the exported files.

python -m pytest -q test_drive.py          one process, or split with -k and run the groups side by side
Collisions use manifold3d on the CAD solids; test_files ties the STL and STEP files to those solids.
"""

import json
from functools import cache
from math import degrees, pi

import cadquery as cq
import manifold3d as m3
import numpy as np
import pytest
import trimesh
from shapely.geometry import Point, Polygon

import build_drive as b
import drive as d

DATA = json.loads((d.HERE / "drive.json").read_text())
HAND = json.loads((d.REPO / "cad/personal/assembly/hardware.json").read_text())
NAMES = sorted(DATA["parts"])


def man(mesh):
    out = m3.Manifold(m3.Mesh(np.asarray(mesh.vertices, np.float32), np.asarray(mesh.faces, np.uint32)))
    assert out.status() == m3.Error.NoError and out.volume() > 0
    return out


@cache
def part(name):
    shape = {"spool": d.spool, "stop": d.stop, "deck1": lambda: d.deck(1), "deck5": lambda: d.deck(5), "rack5": lambda: d.rack(5),
             "cover1": lambda: d.cover([""]), "cover5": lambda: d.cover([""] * 5), "clamp": d.clamp_hardware,
             "jack": d.jack_hardware, "envelope": d.servo}[name]()
    return man(b.mesh_of(shape))


@cache
def servo():
    return man(b.servo_mesh())


@cache
def horn():
    return man(b.horn_mesh())


def at(m, x=0, y=0, z=0, turn=0):
    return m.rotate((0, 0, turn)).translate((x, y, z))


def rod(p, q, r, n=32):
    return man(trimesh.creation.cylinder(r, segment=(p, q), sections=n))


def hit(a, c):
    return (a ^ c).volume()


def rotor(phi, x=0, lift=0):
    """Spool, stock horn, clamp screw and nut."""
    return [at(m, x, 0, d.ARM_Z + lift, d.spool_angle(phi)) for m in (part("spool"), horn(), part("clamp"))]


def no_spline(m):
    return m - rod((0, 0, d.CASE_TOP + 0.01), (0, 0, 20), 2.2)


# ---------------------------------------------------------------- printed files
@pytest.mark.parametrize("name", NAMES)
def test_files(name):
    row = DATA["parts"][name]
    m = trimesh.load(d.HERE / row["stl"])
    assert m.is_watertight and m.is_winding_consistent and m.body_count == 1
    assert abs(m.bounds[0][2]) < 1e-3 and max(m.extents[:2]) < 240 and m.extents[2] < 240
    s = cq.importers.importStep(str(d.HERE / row["step"]))
    assert len(s.solids().vals()) == 1 and s.val().isValid()
    assert m.volume == pytest.approx(s.val().Volume(), rel=0.004)
    assert np.allclose(sorted(m.extents), sorted(row["size_mm"]), atol=0.02)


def overhangs(m, layer=0.2):
    """[(z, reach, bridge?)]: how far new material stretches past the layer below, 45 deg growth allowed."""
    solid, out, below = man(m), [], None
    for z in np.arange(layer / 2, m.extents[2], layer):
        polys = [Polygon(p) for p in solid.slice(float(z)).to_polygons() if len(p) > 2]
        area = None
        for p in sorted(polys, key=lambda p: -p.area):  # even-odd fill
            area = p.buffer(0) if area is None else area.symmetric_difference(p.buffer(0))
        if below is not None:
            fresh = area.difference(below.buffer(layer * 1.05 + 0.02)).buffer(-0.02).buffer(0.02)
            for g in getattr(fresh, "geoms", [fresh]):
                if g.area < 0.05:
                    continue
                pts = [g.representative_point(), *(g.exterior.interpolate(t, normalized=True) for t in np.linspace(0, 1, 40))]
                grid = np.stack(np.meshgrid(*[np.linspace(g.bounds[i], g.bounds[i + 2], 25) for i in (0, 1)]), -1).reshape(-1, 2)
                pts += [q for q in map(Point, grid) if g.contains(q)]
                reach = max(below.distance(q) for q in pts)
                touch = g.buffer(layer * 1.05 + 0.1).intersection(below)
                out.append((round(float(z), 2), round(reach, 2), touch.convex_hull.buffer(0.1).intersection(g).area > 0.9 * g.area))
        below = area
    return out


@pytest.mark.parametrize("name", NAMES)
def test_prints_without_support(name):
    rows = overhangs(trimesh.load(d.HERE / DATA["parts"][name]["stl"]))
    bridges = [r for z, r, bridge in rows if bridge]
    ledges = [(z, r) for z, r, bridge in rows if not bridge]
    print(name, "longest bridge", 2 * max(bridges, default=0), "deepest ledge", max((r for _, r in ledges), default=0))
    assert 2 * max(bridges, default=0) <= 20.5
    assert all(r <= 1.0 for _, r in ledges), ledges


# ---------------------------------------------------------------- horn, servo and rotation
def test_repo_meshes_match_datasheet():
    s, h = b.servo_mesh(), b.horn_mesh()
    assert np.allclose(s.bounds, [[-6.05, -21.85, -18.4], [6.05, 10.65, d.CASE_TOP + d.SPLINE_L]], atol=0.06)
    assert np.allclose(h.bounds, [[-d.ARM_HOLE - d.ARM_R, -d.HUB_R, d.HUB_BOTTOM], [d.HUB_R, d.HUB_R, d.HUB_TOP]], atol=0.01)
    assert hit(part("envelope"), servo()) > 0.97 * servo().volume()  # the envelope really encloses the mesh


def test_horn_is_keyed():
    h, s = horn(), part("spool")
    assert hit(h, s) < 1e-3
    middle = h ^ rod((0, 0, 0.2), (0, 0, 1.0), 9)  # side walls only, the arm's top face is the seat
    assert s.min_gap(middle, 2) == pytest.approx(d.HORN_CLEAR, abs=0.03)
    free = max(a for a in np.arange(0, 12, 0.25) if hit(h.rotate((0, 0, a)), s) < 0.01)
    print("play with the clamp screw loose: +-", free, "deg")
    assert free < 4
    for a in (8, -8):  # the arm, not the screw, carries torque
        assert hit(h.rotate((0, 0, a)), s) > 0.3


def test_full_turn_clearance():
    """Nothing touches at any angle: the servo has no mechanical end stop."""
    fixed = {"deck": part("deck1"), "cover": part("cover1"), "servo": no_spline(servo()), "case": no_spline(part("envelope")), "stop": part("stop")}
    gaps = {k: 1.5 for k in fixed}
    for phi in range(0, 360, 8):
        for r in rotor(phi):
            for k, f in fixed.items():
                gaps[k] = min(gaps[k], r.min_gap(f, 1.5))  # searched up to 1.5
    print({k: round(v, 2) for k, v in gaps.items()})
    assert gaps["deck"] == pytest.approx(d.KEEPER_GAP, abs=0.02)
    assert gaps["cover"] > 0.2 and gaps["stop"] > 1
    assert min(gaps["servo"], gaps["case"]) > 0.15
    assert max(hit(r, part("cover1")) for r in rotor(0, lift=1.2)) > 0  # control: a lifted spool is caught


def test_horn_height_tolerance():
    for lift in (-d.HORN_GAP, 0.3):  # horn hub touching the case, and standing 0.5 off
        assert all(hit(r, f) < 1e-3 for r in rotor(120, lift=lift) for f in (part("deck1"), part("cover1"), no_spline(servo())))


# ---------------------------------------------------------------- line
def test_throw_and_angles():
    assert d.FLOOR_R + d.LINE_D / 2 == d.R_PITCH and d.throw() == pytest.approx(25.13, abs=0.01)
    assert d.wound_length(d.USE_DEG) - d.wound_length(0) == pytest.approx(d.throw(), abs=0.02)
    lo, hi = d.counts(0), d.counts(d.USE_DEG)
    tooth = 18 / 2 / d.ELEC_DEG * d.COUNTS  # worst horn clocking on a 20T spline
    assert lo - tooth > 0 and hi + tooth < d.COUNTS - 1
    need = {n: sum(j["flexor_travel_full_mm"] for j in v["tendon_model_at_2N"]) for n, v in HAND["digits"].items()}
    print("curl travel needed", {k: round(v, 1) for k, v in need.items()}, "available", round(d.throw(), 2))
    assert max(need.values()) < d.throw()


def test_no_overwrap():
    """Over the full electrical range the wrap never reaches its own anchor or the clamp screw hole."""
    wrap = d.PRE_DEG + d.USE_DEG + d.OVER_DEG
    c = (d.FLOOR_R**2 + d.ARM_HOLE**2 - (d.M2_CLEAR / 2) ** 2) / (2 * d.FLOOR_R * d.ARM_HOLE)
    half = degrees(np.arccos(c)) + degrees(d.LINE_D / 2 / d.R_PITCH)
    assert wrap < 360 - (d.ANCHOR_DEG - d.ARM_DEG) - half
    # the screw also stays inside the straight run where the line leaves the spool
    passing = np.deg2rad(d.spool_angle(d.USE_DEG + d.OVER_DEG) + d.ARM_DEG)
    assert d.ARM_HOLE * np.cos(passing) + 1.0 < d.FLOOR_R - 0.02
    assert d.PRE_DEG > 9  # released, the anchor stays behind the tangent point even at the worst spline tooth


def test_line_clear_and_kept():
    for phi in (-30, 0, 60, 120, 180, 240, 270):
        line = m3.Manifold.batch_boolean([man(b.tube([p, q], 0.235)) for p, q in zip(d.line_path(phi), d.line_path(phi)[1:])
                                          if np.linalg.norm(np.subtract(p, q)) > 1e-6], m3.OpType.Add)
        for f in (part("deck1"), part("cover1"), part("stop"), rotor(phi)[0], rotor(phi)[2]):
            assert hit(line, f) < 2e-3, phi
    assert d.KEEPER_GAP < d.LINE_D - 0.1  # a slack loop cannot leave the groove past either flange
    assert d.KNOT_HOLE < 1.8 and d.KNOT_POCKET > 3.2 and d.CBORE >= 1.0
    recesses = np.subtract(d.on_circle(d.KNOT_R, d.ANCHOR_DEG), (-d.ARM_HOLE, 0))
    assert np.hypot(*recesses) - d.KNOT_POCKET / 2 - 2.1 > 0.6  # printable wall between knot and screw head
    # the slack knot can lift, but the eyelet is a closed ring of plastic
    x, y = d.on_circle(d.KNOT_R, d.ANCHOR_DEG)
    ring = rod((x, y, d.TOP_Z + 0.5), (x, y, d.SPOOL_H - d.CBORE - 0.05), 1.7) - rod((x, y, 0), (x, y, 9), d.KNOT_HOLE / 2 + 0.02)
    assert hit(ring, part("spool")) > 0.995 * ring.volume()


# ---------------------------------------------------------------- sheath stop
def test_stop_travel():
    deck, cover, jack = part("deck1"), part("cover1"), part("jack")
    assert hit(jack, deck) < 1e-3 and hit(jack, cover) < 1e-3
    for t in np.linspace(0, d.TAKEUP, 5):
        s = at(part("stop"), y=t)
        assert hit(s, deck) < 1e-3 and hit(s, cover) < 1e-3 and hit(s, jack) < 1e-3, t
        assert s.min_gap(cover, 1) > 0.2
        end = d.SHOULDER + d.STOP_L + d.NOSE_L + t
        assert end - 5 > d.FRONT + 1  # tie groove stays outside the front wall
        sheath = rod((d.R_PITCH, d.SHOULDER + d.LEDGE + t + 0.01, d.LINE_Z), (d.R_PITCH, 90, d.LINE_Z), d.SHEATH_OD / 2)
        assert all(hit(sheath, f) < 0.02 for f in (deck, cover, jack, s))
        nut_front = 18.0 + d.M3_NUT_T + t
        assert d.SHOULDER < 18.0 + t and nut_front < d.SHOULDER + 20  # nut always on the thread
    assert hit(at(part("stop"), y=d.TAKEUP + 1), deck + jack) > 0  # control: past its travel
    push = rod((d.R_PITCH, 14, d.LINE_Z), (d.R_PITCH, 17.5, d.LINE_Z), d.SHEATH_OD / 2)
    assert hit(push, part("stop")) > 4  # the ledge blocks the sheath


def test_fastener_lengths():
    tip = lambda seat, length: seat - length
    arm = tip(d.SPOOL_H - d.CBORE, 8.0)
    assert -2.0 <= arm <= -1.6 and d.ARM_Z + arm > d.CASE_TOP + 0.8           # M2x8 fills the nut, clears the case
    t = tip(d.DECK_TOP + d.COVER_T, 16.0)
    assert 0 < t <= d.COVER_NUT_Z - 2.4                                         # M3x16 fills the nut, stays inside
    t = tip(d.FLANGE_T, 12.0)
    assert -10 < t <= -3 - 2.4                                                  # M3x12 bank screw
    assert 25 - 2 * d.FLANGE_W - 2 * 0.5 - 2.4 > 0                              # M3x25 bay joint with two washers
    assert 4.5 < 7 - d.EAR_T < 6.2                                              # 2x7 self-tapper in the ear pilots
    assert 1.3 + 0.0 < 4 and 4 - (0.5 + 0.8) >= 2.0                             # M2x4: thread left below the horn web


# ---------------------------------------------------------------- access
def test_access():
    deck, cover = part("deck1"), part("cover1")
    for z in np.arange(-40, 0.1, 4):                                            # servo comes in from below
        assert hit(at(servo(), z=z), deck) < 1e-3
    for up in np.arange(0, 16, 2):                                              # spool on its horn drops in from above
        assert all(hit(r, deck) < 1e-3 for r in rotor(0, lift=up))
    driver = rod((0, 0, d.ARM_Z + 1.35), (0, 0, 80), 2.2)                       # PH0 to the centre screw, cover on
    assert all(hit(driver, f) < 1e-3 for phi in (0, 240) for f in (deck, cover, rotor(phi)[0], rotor(phi)[2]))
    for phi in (0, 240):                                                        # knot and clamp screw show in the window
        x, y = d.on_circle(d.KNOT_R, d.spool_angle(phi) + d.ANCHOR_DEG)
        assert hit(rod((x, y, 17.3), (x, y, 40), 0.9), cover) < 1e-3
    for y in (d.EAR_FRONT, -d.EAR_BACK):                                        # ear screws from below, bank off its rack
        assert hit(rod((0, y, -70), (0, y, -d.EAR_T), 2.0), deck + servo()) < 0.7
    key = rod((d.R_PITCH, 36.6, d.JACK_Z), (d.R_PITCH, 120, d.JACK_Z), 1.5)     # 2.5 hex key to the jack screw
    assert all(hit(key, f) < 1e-3 for f in (deck, cover, part("stop"), at(part("stop"), y=8)))
    for u in np.arange(0, 24, 3):                                               # stop drops in with the cover off
        assert hit(at(part("stop"), y=4, z=u), deck) < 1e-3


def test_five_channel_bank_in_rack():
    deck, cover, rack = part("deck5"), part("cover5"), part("rack5")
    assert hit(deck, rack) < 1e-3 and hit(deck, cover) < 1e-3
    gap = 20.0
    for k, phi in enumerate((0, 60, 120, 180, 240)):
        x = d.PITCH * k
        moving = [*rotor(phi, x), at(part("jack"), x), at(part("stop"), x, 8.0 if k % 2 else 0)]
        assert all(hit(m, f) < 1e-3 for m in moving for f in (deck, cover, rack))
        s = at(servo(), x)
        assert hit(s, deck) < 1e-3 and s.min_gap(rack, 30) > 5
        if k < 4:
            gap = min(gap, s.min_gap(at(servo(), x + d.PITCH), 20))
    print("space between servos", round(gap, 1), "under servos", -18.4 - d.DESK_Z - d.BASE_T)
    assert gap > 9 and -18.4 - (d.DESK_Z + d.BASE_T) > 15
    for up in (5, 20, 45):                                                      # bank lifts straight out
        assert hit(at(deck, z=up), rack) < 1e-3
    for x, y in d.bank_screws(5) + d.cover_screws(5):
        z = 0.1 if (x, y) in d.bank_screws(5) else 0.5
        assert hit(rod((x, y, z), (x, y, 60), 1.6), deck + cover) < 1e-3


# ---------------------------------------------------------------- loads and JSON
def test_loads():
    """Hand calculations at rated torque and at stall, line straight off the spool. Not a strength test."""
    rated, stall = d.RATED_NM / d.R_PITCH * 1000, d.STALL_NM / d.R_PITCH * 1000
    knot = lambda f: f / (pi * 2.2 * (d.SPOOL_H - d.CBORE - d.TOP_Z))           # shear around the knot, MPa
    ledge = lambda f: f / (pi / 4 * (d.SHEATH_OD**2 - d.SHEATH_ID**2) - 0.9 * 0.5)
    jack = lambda f: f / (pi / 4 * 2.4**2)
    key = lambda t: t * 1000 / d.ARM_HOLE / (d.ARM_T * 3.0)                     # arm flank bearing
    rows = {k: [round(f(rated), 1), round(f(stall), 1)] for k, f in dict(knot=knot, ledge=ledge, jack=jack).items()}
    rows["arm"] = [round(key(d.RATED_NM), 1), round(key(d.STALL_NM), 1)]
    print("line N", round(rated, 1), round(stall, 1), "MPa", rows)
    assert all(r[0] < 10 and r[1] < 25 for r in rows.values())


def test_json():
    rows = DATA["channels"]
    assert [r["channel"] for r in rows] == d.BANKS["A"] + d.BANKS["B"] and len(rows) == 10
    nose = b.mesh_of(d.stop())
    for r in rows:
        x, y, z = np.subtract(r["tendon_exit_xyz"], [r["servo_axis_xy"][0], 0, -d.DESK_Z])
        assert x == pytest.approx(nose.bounds[:, 0].mean()) and y == pytest.approx(nose.bounds[1][1]) and z == pytest.approx(d.LINE_Z)
    assert np.allclose(np.diff([r["tendon_exit_xyz"][0] for r in rows]), [22] * 4 + [46] + [22] * 4)
    scene = trimesh.load(d.HERE / "assembly.glb")
    size = np.ptp(scene.bounds, axis=0)
    assert size[0] == pytest.approx(DATA["rack"]["overall"][0], abs=0.1)
    assert sum(n.startswith("spool") for n in scene.graph.nodes_geometry) == 10
    assert DATA["parts"]["spool"]["qty_full_kit"] == 10 and len(DATA["bom"]) == len(b.BOM)
