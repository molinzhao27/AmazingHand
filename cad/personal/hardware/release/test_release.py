"""Checks of the coupler: files, fits over the whole travel, capture, line path, forces, calibration rules.

python -m pytest -q test_release.py        about 15 s
Collisions use manifold3d on meshes of the CAD solids. test_files ties the STL and STEP files to those solids.
"""

import json
import tempfile
from functools import cache
from pathlib import Path

import cadquery as cq
import manifold3d as m3
import numpy as np
import pytest
import trimesh

import calibrate
import force
import release as r

FORCE = json.loads((r.HERE / "force.json").read_text())
DATA = json.loads((r.HERE / "release.json").read_text())
TMP = tempfile.TemporaryDirectory()
E = (0.0, 1.6, r.E_MAX)
EPS = 0.02                                       # mm3: faceting of round faces that touch


def man(shape):
    path = Path(TMP.name) / "s.stl"
    shape.exportStl(str(path), 0.01, 0.1)
    m = trimesh.load(path)
    out = m3.Manifold(m3.Mesh(np.asarray(m.vertices, np.float32), np.asarray(m.faces, np.uint32)))
    assert out.status() == m3.Error.NoError and out.volume() > 0
    return out


@cache
def own(side, e=1.6):
    """Parts of one shuttle in its own frame."""
    return {k: man(v) for k, v in r.shuttle(side, e).items()}


@cache
def shell(name):
    return man(r.base() if name == "base" else r.lid(False))


@cache
def outside(side):
    """Body and cap joined, in the module's orientation with the butt face at y = 0 and the line at AXIS_Z."""
    p = own(side)
    m = p[f"{side}_body"] + p[f"{side}_cap"]
    return (m if side == "hand" else m.rotate((0, 0, 180))).translate((0, 0, r.AXIS_Z))


def hit(a, b):
    return (a ^ b).volume()


# ---------------------------------------------------------------- printed files
@pytest.mark.parametrize("name", sorted(r.PRINTED))
def test_files(name):
    m = trimesh.load(r.HERE / f"stl/{name}.stl")
    assert m.is_watertight and m.is_winding_consistent and m.body_count == 1 and abs(m.bounds[0][2]) < 1e-3
    s = cq.importers.importStep(str(r.HERE / f"step/{name}.step"))
    assert len(s.solids().vals()) == 1 and s.val().isValid()
    assert m.volume == pytest.approx(r.printed(name).Volume(), rel=0.004)
    assert s.val().Volume() == pytest.approx(r.printed(name, False).Volume(), rel=1e-4)  # STEP lid has no lettering
    assert np.allclose(m.extents, DATA["parts"][name]["size_mm"], atol=0.02)


def test_interface_file_is_current():
    now = json.loads(json.dumps(r.interface()))
    assert {k: v for k, v in DATA.items() if k != "parts"} == {k: v for k, v in now.items() if k != "parts"}


# ---------------------------------------------------------------- fit and travel
def test_shuttles_run_the_whole_travel():
    for side, other in (("hand", 1), ("drive", -1)):
        for y in np.linspace(r.Y_IN, r.Y_OUT, 9):
            m = outside(side).translate((0, y, 0))
            assert hit(m, shell("base")) < EPS and hit(m, shell("lid")) < EPS, (side, y)
            raised = m.translate((0, 0, r.LID_GAP / 2))          # off the floor: real side and lid clearance
            if r.Y_IN < y < r.Y_OUT:
                assert raised.min_gap(shell("base"), 1) == pytest.approx(r.LID_GAP / 2, abs=0.02)
                assert raised.min_gap(shell("lid"), 1) > 0.1
        beyond = (r.Y_OUT + 0.5) if other > 0 else (r.Y_IN - 0.5)
        assert hit(outside(side).translate((0, beyond, 0)), shell("base")) > 1   # the end wall is a real stop


def test_travel_budget():
    assert r.TRAVEL >= r.STROKE + 9 and r.MARGIN_IN > 4
    assert r.tab_y(0) - r.tab_y(r.STROKE) == r.STROKE
    budget = json.loads((r.HERE.parent / "drum_test/report.json").read_text())["middle_flex"]
    assert budget["need_mm"] < r.STROKE
    assert budget["options"]["+-1430"]["line_mm_low_high"][1] < r.STROKE
    # a runaway servo at full pull still opens the joint before it meets the end wall
    left = {q["apart_mm"]: q["pull_n"] for q in FORCE["after_release"]}
    assert left[4.0] < 0.2 * FORCE["target_n"]


@pytest.mark.parametrize("e", E)
def test_joint_is_a_plain_butt(e):
    """Nothing crosses the joint, so nothing can hold it but the magnet."""
    h, d = own("hand"), own("drive", e)
    turned = {k: v.rotate((0, 0, 180)) for k, v in d.items()}
    for k, v in h.items():
        assert v.bounding_box()[1] > -1e-3, k
    for k, v in turned.items():
        assert v.bounding_box()[4] < 1e-3, k
    assert d["bolt"].bounding_box()[1] == pytest.approx(e, abs=1e-3)
    assert all(hit(a, b) < EPS for a in h.values() for b in turned.values())


@pytest.mark.parametrize("side", ("hand", "drive"))
def test_parts_fit_and_drop_in(side):
    for e in E if side == "drive" else (1.6,):
        p = own(side, e)
        names = [k for k in p if not k.endswith(("body", "cap"))]
        body, cap = p[f"{side}_body"], p[f"{side}_cap"]
        assert hit(body, cap) < EPS
        for k in names:
            assert hit(p[k], body) < EPS and hit(p[k], cap) < EPS, k
            for q in names:
                if q > k and {k, q} != {"bolt", "nut"}:
                    assert hit(p[k], p[q]) < EPS, (k, q)
        for k in [k for k in names if "_m2_" not in k]:          # everything loads straight down from above
            assert all(hit(p[k].translate((0, 0, z)), body) < EPS for z in np.linspace(0, 30, 31)), k
        assert all(hit(cap.translate((0, 0, z)), body) < EPS for z in np.linspace(0, 30, 31))


@pytest.mark.parametrize("side,name", (("hand", "magnet"), ("hand", "hand_pin"), ("drive", "drive_pin"), ("drive", "nut")))
def test_cannot_escape(side, name):
    p = own(side)
    around = p[f"{side}_body"] + p[f"{side}_cap"]
    for axis in range(3):
        for s in (-1, 1):
            step = [0, 0, 0]
            step[axis] = s * 0.6
            assert hit(p[name].translate(step), around) > 0.05, (name, step)


def test_setting_is_locked_by_the_cap():
    """The hexagon cannot turn with the cap on; it can with the cap off, in the hand."""
    for e in E:
        p = own("drive", e)
        for k in ("bolt", "nut"):
            turn = lambda a: p[k].rotate((0, a, 0))
            assert hit(turn(2), p["drive_cap"]) < EPS
            for a in (10, -10, 30):
                assert hit(turn(a), p["drive_cap"]) > 0.3
    need = r.HEAD_SLOT + r.WEB + r.NUT_M
    assert min(e + r.BOLT_K + r.BOLT_L for e in E) - (need - r.NUT_M) >= 4 * r.PITCH_M6  # at least 4 threads in the nut
    assert max(e + r.BOLT_K + r.BOLT_L for e in E) < need + 0.2 + r.TAIL                  # and the tail stays clear


def test_lid_holds_both_shuttles():
    for side, y in (("hand", 70.0), ("drive", 60.0)):
        m = outside(side).translate((0, y, 0))
        assert hit(m.translate((0, 0, r.LID_GAP + 0.5)), shell("lid")) > 5
        for turn in (90, 45):                                    # nor can one leave by turning in the slot
            spun = m.translate((0, -y, 0)).rotate((0, 0, turn)).translate((0, y, 3))
            assert hit(spun, shell("lid")) > 5
    top = {s: outside(s).bounding_box()[5] for s in ("hand", "drive")}
    assert top["hand"] == pytest.approx(r.TOTAL_H + r.TAB_UP, abs=0.01)
    assert top["drive"] < r.TOTAL_H - 0.9                        # the powered side never sticks out
    assert 2 * r.SLOT_X < 6


# ---------------------------------------------------------------- line and sheath
def test_line_is_straight_and_clear():
    wire = lambda a, b: man(r.cyl((0, a, r.AXIS_Z), (0, 1, 0), 0.4, b - a))      # 0.8 thick for a 0.5 line
    for yh, yd in ((r.Y_OUT, r.Y_OUT), (60, 60), (r.Y_IN, r.Y_IN), (r.Y_REST, r.Y_IN)):
        hand = wire(yh + r.HAND_PIN0 + r.PIN_SLOT + 3, r.LEN + 5)
        servo = wire(-5, yd - r.DRIVE_PIN0 - r.PIN_SLOT - 3)
        solids = [shell("base"), shell("lid"), outside("hand").translate((0, yh, 0)), outside("drive").translate((0, yd, 0))]
        assert all(hit(w, s) < EPS for w in (hand, servo) for s in solids), (yh, yd)
    for side, u0 in (("hand", r.HAND_PIN0), ("drive", r.DRIVE_PIN0)):            # tied eye and a 3 mm knot
        p = own(side)
        for s in r.eye(u0):
            assert all(hit(man(s), q) < EPS for q in (p[f"{side}_body"], p[f"{side}_cap"]))


def test_sheath_seat():
    y = r.LEN - r.SHEATH_DEPTH
    ring = r.cyl((0, y - 0.5, r.AXIS_Z), (0, 1, 0), 1.0, 0.5).cut(r.cyl((0, y - 1, r.AXIS_Z), (0, 1, 0), 0.5, 2))
    face = hit(man(ring), shell("base")) / 0.5
    assert face == pytest.approx(FORCE["loads"]["sheath_end"]["area_mm2"], abs=0.12)
    press = r.SHEATH_OD - r.SHEATH_HEIGHT
    assert 0.15 <= press <= 0.3 and r.SHEATH_ID - press > r.LINE_D + 0.2


# ---------------------------------------------------------------- forces
def test_field_solution():
    ratio = [q["maker_n"] / q["solution_n"] for q in FORCE["maker_check"]]
    assert 0.8 < min(ratio) and max(ratio) < 0.95 and np.std(ratio) < 0.04
    a, b = FORCE["mesh_check_1p8mm"].values()
    assert a == pytest.approx(b, rel=0.01)
    # bare magnet against the closed form for the field on the axis
    z, R, L = 1.0, r.MAG_D / 2, r.MAG_L
    want = force.BR_N45 / 2 * ((z + L) / np.hypot(R, z + L) - z / np.hypot(R, z))
    got = force.field(2.0, arm=(0.4, 0.4, 0.0, 0.0))[1]          # a speck of steel, far too small to matter
    assert got == pytest.approx(want, rel=0.03)
    assert force.field(1.8)[0] == pytest.approx(FORCE["mesh_check_1p8mm"]["h_0.2"], abs=0.002)  # force.json is current


def test_setting_range():
    s = FORCE["settings"]
    assert s[0]["low_n"] >= 10 and s[-1]["high_n"] <= 5          # 5 to 10 N can be set even at the ends of the band
    assert all(a["nominal_n"] > b["nominal_n"] for a, b in zip(s, s[1:]))
    assert 0.4 < FORCE["n_per_flat_at_target"] < 1.2
    small = max(force.field(g, arm=(5.5 * 0.525, 2.0, 1.3, 8.0))[0] for g in (0.8, 1.0))
    assert small < 0.6 * FORCE["target_n"] / FORCE["maker_over_solution"]  # why the armature is not M3
    assert 1.25 * 8 <= FORCE["target_n"] <= calibrate.CEILING < 20


def test_loads_and_tab():
    q = FORCE["loads"]
    assert q == json.loads(json.dumps(force.loads(FORCE["target_n"])))
    assert q["servo_stall_n"]["curl"] > 200
    for v in q["stall_on_drive_shuttle"].values():
        assert v["dowel_bending_mpa"] < 400 and v["plastic_under_dowel_mpa"] < 30
    assert q["tab"]["push_n_no_line_tension"] < 25 and q["tab"]["jams_above_friction"] > 0.6 and q["tab"]["root_mpa"] < 10


def test_side_by_side():
    pitch = DATA["envelope"]["rack_pitch"]
    assert pitch - r.WIDTH >= 3
    assert FORCE["loads"]["neighbour_magnet_n"]["28"]["along_line_max"] < 0.5


# ---------------------------------------------------------------- calibration rules
def rows(*pulls):
    return [(str(15 * (i % 3)), n) for i, n in enumerate(pulls)]


def test_calibration_rules():
    good = rows(*[10.2, 10.4, 10.1] * 4)
    assert not calibrate.judge(good, 8.0)[1]
    assert calibrate.judge(good, 8.5)[1]                          # too close to the working pull
    assert calibrate.judge(good, 8.0, weakest=19)[1]              # too close to the weakest part
    assert not calibrate.judge(good, 8.0, weakest=21)[1]
    assert calibrate.judge(good[:9], 8.0)[1]
    assert calibrate.judge([("0", n) for _, n in good], 8.0)[1]
    assert calibrate.judge(rows(*[10.1, 11.9, 9.0] * 4), 7.0)[1]  # scatter
    assert any("no usable window" in b for b in calibrate.judge(good, 10.0)[1])
    assert calibrate.judge([], 8.0)[1]


def test_band_covers_the_makers_diagram():
    (gap, n), = force.VENDOR_DIAGRAM.items()
    ratio = n / force.field(gap, (5.0, 5.0), force.BR_N42, force.PLATE)[0]
    assert force.LOW <= ratio + 0.01 and FORCE["settings"][0]["low_n"] == pytest.approx(force.LOW * force.field(r.LIP)[0], abs=0.06)


def test_calibration_measurements():
    import io

    assert calibrate.STROKE == r.STROKE
    for p in (-0.01, r.STROKE + 0.01, float("nan")):
        assert calibrate.judge([(p, 10.0)] + rows(*[10.0]*11), 8.0)[1]
    for bad in (float("inf"), float("nan"), -1.0, 0.0):
        assert calibrate.judge(rows(*[10.0]*11), bad)[1]
        assert calibrate.judge(rows(*[10.0]*11), 8, bad)[1]
        assert calibrate.judge(rows(*[10.0]*11, bad), 8)[1]
    assert calibrate.judge(rows(*[12.1]*11), 8, 29)[1]
    assert calibrate.judge(rows(*[10.0]*11), 8.001, 29)[1]
    assert calibrate.judge(rows(*[10.0]*11), 8, 19.999)[1]
    assert calibrate.judge([("0",10.0),("0.00",10.1)]*6, 8)[1]
    head = (r.HERE / "pulls_template.csv").read_text().splitlines()[0] + "\n"
    one = head + "a,6,1,0,10,\n"
    other = "b,6,1,18,10,\n"
    assert len(calibrate.read(io.StringIO(one+other), "a")) == 1
    for row in (other,"a,7,,18,10,\n","a,,,,10,\n","a,,nan,18,10,\n","a,,3.3,18,10,\n"):
        with pytest.raises(ValueError):
            calibrate.read(io.StringIO(one+row))


def test_nut_seats():
    mod = r.assembly(r.Y_REST, r.Y_REST)
    for i in (0, 1):
        pad = man(mod[f"seat_{i}"])
        assert pad.min_gap(man(mod[f"lid_nut_{i}"]), 2) == pytest.approx(0.46, abs=0.01)
        assert pad.min_gap(man(mod[f"lid_m3_{i}"]), 2) >= 0.34
        assert pad.min_gap(man(mod["base"]), 2) >= 0.18
        assert pad.bounding_box()[2] == 0
    assert DATA["parts"]["seat"]["qty"] == 2
