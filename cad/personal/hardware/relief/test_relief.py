"""Checks of the gang release against the real couplers, springs, shelf and sheaths. Rigid CAD bodies, no physics.

From cad/personal:  python -m pytest -q hardware/relief/test_relief.py
Collisions use manifold3d on meshes of the CAD solids.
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

from hardware.layout import paths as P
from hardware.release import release as r
from hardware.relief import relief as g
from hardware.splay import module as spring

DATA = json.loads((g.HERE / "relief.json").read_text())
TMP = tempfile.TemporaryDirectory()
EPS = 0.02                                       # mm3, faceting where round faces touch
TRAVEL = np.linspace(0, g.STROKE, 41)
JOINTS = np.linspace(r.Y_IN, r.Y_OUT, 9)         # hand half from the servo end wall to the hand end wall
NEAR = 5.0                                       # gaps are searched this far; a result of 5 means 5 or more


def man(shape):
    path = Path(TMP.name) / "s.stl"
    shape.exportStl(str(path), 0.01, 0.1)
    m = trimesh.load(path)
    out = m3.Manifold(m3.Mesh(np.asarray(m.vertices, np.float32), np.asarray(m.faces, np.uint32)))
    assert out.status() == m3.Error.NoError and out.volume() > 0
    return out


def join(parts):
    return m3.Manifold.batch_boolean([man(s) for s in parts], m3.OpType.Add)


def hit(a, b):
    return (a ^ b).volume()


@cache
def movers():
    return {k: man(v) for k, v in g.moving().items()}


@cache
def carriage():
    return m3.Manifold.batch_boolean(list(movers().values()), m3.OpType.Add)


@cache
def shuttle(side):
    """Outside of one shuttle with its butt face at y = 0, in the coupler's frame."""
    p = r.shuttle(side)
    return join([r.place(p[f"{side}_{n}"], side, 0) for n in ("body", "cap")])


@cache
def shell():
    """Base, lid with stop and all four screws of one coupler."""
    return join([s for n, s in g.coupler().items() if n in ("base", "lid") or "m3" in n])


@cache
def surroundings():
    shift = cq.Vector(0, 0, -P.plate_top)
    parts = [s for n, s in g.supports().items() if n == "shelf" or n.startswith("pillar")]
    for x, y in P.posts:                         # M4 heads of the pillar screws that stay
        if (abs(x), y) not in ((g.PILLAR_X, g.REAR_Y), (g.PILLAR_X, g.FRONT_Y)):
            parts.append(r.cyl((x, y, 0), (0, 0, 1), 4.5, 5))
    out = {"shelf_and_pillars": join(parts)}
    out["couplers"] = m3.Manifold.batch_boolean([shell().translate((x, g.Y0, 0)) for x in g.LANES.values()], m3.OpType.Add)
    z = P.springs_shim - spring.BASE
    one = join([*spring.assembly().values(), spring.lines()["finger_sheath"], spring.lines()["servo_sheath"]])
    out["springs_and_drawbars"] = m3.Manifold.batch_boolean(
        [one.translate((g.LANES[n], P.y_spring, z)) for n in P.splay], m3.OpType.Add)
    tubes = []
    for q in P.paths(np.linspace(P.y1 - 6, P.y1 + 60, 24), P.lift):
        for a, b in zip(q, q[1:]):
            d = b - a
            tubes.append(cq.Solid.makeCylinder(P.od / 2, float(np.linalg.norm(d)) + 0.05, cq.Vector(*a) + shift, cq.Vector(*d)))
    out["sheaths"] = join(tubes)
    return out


@pytest.mark.parametrize("name", sorted(g.PRINTED))
def test_files(name):
    m = trimesh.load(g.HERE / f"stl/{name}.stl")
    assert m.is_watertight and m.is_winding_consistent and m.body_count == 1 and abs(m.bounds[0][2]) < 1e-3
    assert m.volume == pytest.approx(g.printed(name).Volume(), rel=0.004)
    now = json.loads(json.dumps(g.interface()))
    assert {k: v for k, v in DATA.items() if k != "parts"} == {k: v for k, v in now.items() if k != "parts"}


def test_step_file():
    s = cq.importers.importStep(str(g.HERE / "step/gang_release.step")).solids().vals()
    assert len(s) == len(g.fixed()) + len(g.moving()) + 1 and all(q.isValid() for q in s)


AROUND = ("shelf_and_pillars", "couplers", "springs_and_drawbars", "sheaths")
FLOOR = {"rails": (0, 3, 3, 3), "bar": (3, 0.6, 3, 3)}   # least gap asked for, in the order of AROUND


@cache
def rails():
    return join(g.fixed().values())


def gaps():
    """Smallest air gap to each neighbour: rails where they stand, moving parts over the whole sweep."""
    out = {}
    for n in AROUND:
        out[f"rails_to_{n}_mm"] = round(rails().min_gap(surroundings()[n], NEAR), 2)
        out[f"bar_to_{n}_mm"] = round(min(carriage().translate((0, s, 0)).min_gap(surroundings()[n], NEAR) for s in TRAVEL), 2)
    keys = join([rearm_key(x) for x in g.LANES.values()])
    return out | {"rearm_key_to_parked_bar_mm": round(carriage().min_gap(keys, NEAR), 2)}


def test_whole_sweep_clears_the_neighbours():
    out = gaps()
    for i, n in enumerate(AROUND):
        assert hit(rails(), surroundings()[n]) < EPS, n
        assert out[f"rails_to_{n}_mm"] >= FLOOR["rails"][i] and out[f"bar_to_{n}_mm"] >= FLOOR["bar"][i], out
    assert out["rearm_key_to_parked_bar_mm"] > 1
    assert out == json.loads((g.HERE / "clearance.json").read_text())["gaps"]


def test_whole_sweep_clears_its_own_rails():
    # the latch finger is bent down for most of the stroke, so leave it out here and test it below
    y0, y1 = g.TOOTH - 14, g.FINGER_ROOT
    cutter = join([g.handed(r.box(-1, 7, y0, y1, g.RAIL_TOP - g.FINGER - 0.1, 40), k) for k in (-1, 1)])
    stiff = rails() - cutter
    for s in TRAVEL:
        for n, m in movers().items():
            assert hit(m.translate((0, s, 0)), stiff) < EPS, (n, s)
    assert hit(carriage().translate((0, g.STROKE + 0.2, 0)), stiff) > 5      # the post is a real hard stop


def test_reaches_every_tab_and_only_the_tab():
    hand, drive = shuttle("hand"), shuttle("drive")
    combs = movers()["comb_left"] + movers()["comb_right"]
    for x in g.LANES.values():
        for y in JOINTS:
            m = hand.translate((x, g.Y0 + y, 0))
            assert hit(carriage(), m) < EPS, (x, y)                          # parked: every working position is free
            contact = y + g.Y0 + g.TAB_REAR - g.PARK                         # bar travel at first touch
            if contact + 0.2 <= g.STROKE:
                push = hit(combs.translate((0, contact + 0.2, 0)), m) / 0.2  # contact area
                assert push > 15, (x, y, push)
            assert hit(carriage().translate((0, max(contact - 0.05, 0), 0)), m) < EPS
            if y <= g.STOP_JOINT:
                for s in TRAVEL[::8]:
                    assert hit(carriage().translate((0, s, 0)), drive.translate((x, g.Y0 + y, 0))) < EPS
    assert g.SHORT == pytest.approx(r.Y_OUT + g.Y0 + g.TAB_REAR - g.PARK - g.STROKE)


def test_stop_opens_a_slack_joint():
    """With no servo tension the drive half follows the magnet until its own tab meets the bridge."""
    hand, drive, lid = shuttle("hand"), shuttle("drive"), man(g.lid(False))
    old = man(r.lid(False))
    last = r.Y_OUT - g.SHORT
    assert hit(drive.translate((0, last, 0)), old) < EPS                     # old lid: it would follow all the way
    assert hit(drive.translate((0, g.STOP_JOINT - 0.02, 0)), lid) < EPS
    push = hit(drive.translate((0, g.STOP_JOINT + 0.2, 0)), lid) / 0.2
    flat = g.STOP_GRIP * 2 * r.POST_X                                        # mm2 of upright tab face on the bridge
    assert flat <= push < flat + 1 and g.STOP_GRIP > 1.1 and DATA["forces"]["stop_contact"]["mpa"] < 5
    # riding up in the lid's 0.3 mm of play only deepens the contact
    assert hit(drive.translate((0, g.STOP_JOINT + 0.2, 0.25)), lid) > 0.2 * push
    for y in np.linspace(r.Y_IN, r.Y_OUT, 21):                               # the hand half still has its whole travel
        assert hit(hand.translate((0, y, 0)), lid) < EPS, y
    for y in np.linspace(r.Y_IN, g.STOP_JOINT - 0.02, 21):
        assert hit(drive.translate((0, y, 0)), lid) < EPS, y
    assert g.STOP_JOINT > r.Y_REST + 1
    gap = last - g.LATCH_PLAY - g.STOP_JOINT
    assert gap > 2.5 and gap == pytest.approx(DATA["forces"]["slack_line_gap_when_latched_mm"], abs=0.01)


def test_latch():
    shoe = man(g.shoe_x())
    tooth = man(g.prism(g.tooth(), 0, g.PLATE))
    at = lambda s, dz=0.0: hit(shoe.translate((0, s, 0)), tooth.translate((0, 0, dz)))
    drop = g.TOOTH_H - (g.ROOF - g.RAIL_TOP)
    assert at(0) < EPS                                                       # parked: nothing holds the finger bent
    assert at(6) > 1 and at(6, -drop - 0.05) < EPS                           # under way it is pressed down by 1.8
    assert all(at(g.STROKE, dz) < EPS for dz in np.linspace(-drop - 0.1, 0, 12))   # and springs up freely at the end
    assert at(g.STROKE - g.LATCH_PLAY + 0.02) < EPS and at(g.STROKE - g.LATCH_PLAY - 0.2) > 0.5
    assert g.SLIT > drop + 0.6                                               # room to press it down by hand
    assert at(-0.4) < EPS and at(-1.2) > 0.5                                 # parked: rear stop


def test_shoe_stays_on_the_rail():
    rail, shoe = man(g.rail_x()), man(g.shoe_x())
    pins = join([v.translate(cq.Vector(-g.PILLAR_X, 0, 0)) for n, v in g.moving().items() if n.startswith("pin_1_")])
    assert hit(pins, rail) < EPS and hit(pins, shoe) < 1
    for dz in (-0.6, 0.6):                                                   # cross screws carry both up and down
        assert hit(pins.translate((0, 0, dz)), rail) > 1
    for dx in (-0.6, 0.6):
        assert hit(shoe.translate((dx, 0, 0)), rail) > 1


def rearm_key(x):
    y = g.Y0 + r.Y_REST - r.DRIVE_PIN0 - r.PIN_SLOT - r.SHOULDER / 2
    return r.cyl((x, y, 20), (0, 0, 1), 1.25, 80)


def test_pillar_screws_can_be_reached():
    driver = join([r.cyl((s * g.PILLAR_X, y, 10), (0, 0, 1), 4.0, 90) for s in (-1, 1) for y in (g.REAR_Y, g.FRONT_Y)])
    assert hit(driver, carriage()) < EPS and hit(driver, rails()) < EPS


def test_loads():
    f = DATA["forces"]
    assert f["each_hand_n"] < 100 and f["bar_sag_ten_at_once_mm"] < 0.6
    assert f["blade_root_mpa_across_layers"] < 8 and f["latch_finger_strain_pct"] < 1
    assert min(f["one_hand_offset_that_jams_mm"].values()) < max(map(abs, g.LANES.values()))  # so: always two hands


if __name__ == "__main__":                       # python -m hardware.relief.test_relief   writes clearance.json
    note = "rigid CAD meshes, nominal sizes, 41 bar positions. 5.0 means 5 or more, 0 means bolted on"
    (g.HERE / "clearance.json").write_text(json.dumps({"method": note, "gaps": gaps()}, indent=1) + "\n")
    print(json.dumps(gaps(), indent=1))
