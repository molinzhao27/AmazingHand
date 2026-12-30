"""Quick checks on the delivered files, about 20 s. check.py and stiffness.py hold the long ones.

    cd cad/personal && HAND_OUT=/path/to/out python -m pytest -q hardware/grip/knuckles
"""

import json

import cadquery as cq
import numpy as np
import pytest
import trimesh as tm

from hardware.grip.knuckles import design as ds
from hardware.grip.knuckles import hand
from hardware.knuckles.check import about, hit, mesh_of


def test_manifest():
    ops = {}
    for name, c in hand.CHANGES.items():
        ops.setdefault(c["op"], []).append(name)
        assert (c.get("target") == "palm_10") == (c["op"] in ("union", "subtract"))
        assert (hand.HERE / c["stl"]).is_file()
    assert {k: len(v) for k, v in ops.items()} == {"replace": 4, "add": 4, "subtract": 4, "union": 3}
    # Phalanges, lines and thumb stay as they were.
    assert set(ops["replace"]) == {f"{n}_base" for n in ds.NAMES}


def test_files_match_the_model():
    for name, (shape, _) in ds.solids().items():
        a, b = mesh_of(shape), tm.load_mesh(hand.HERE / "stl" / f"{name}.stl")
        assert b.is_volume and b.body_count == 1
        assert abs(a.volume - b.volume) < 0.05 and np.allclose(a.bounds, b.bounds, atol=2e-3), name


def test_step_files_reopen():
    for name, (shape, entry) in ds.solids().items():
        if entry["op"] != "add":
            back = cq.importers.importStep(str(hand.HERE / f"step/{name}.step")).solids().vals()
            assert len(back) == 1 and back[0].isValid(), name
            assert abs(back[0].Volume(1e-7) - shape.Volume(1e-7)) < 0.02, name


def test_palm_is_one_body_and_order_does_not_matter():
    palm = hand.modified()["palm_10"][2]
    assert palm.is_volume and palm.body_count == 1
    load = lambda n: hand.manifold(tm.load_mesh(hand.HERE / hand.CHANGES[n]["stl"]))
    for t in (n for n in hand.CHANGES if "tie" in n):
        for b in (n for n in hand.CHANGES if "bore" in n):
            assert hit(load(t), load(b)) == 0


@pytest.mark.parametrize("name", ds.NAMES)
def test_lock_holds_and_releases(name):
    k, z = ds.km.build(name), hand.world_z(name)
    base = hand.manifold(hand.modified()[f"{name}_base"][2])
    free = hand.manifold(tm.load_mesh(hand.HERE / f"stl/{name}_splay_lock.stl"))
    seated = hand.manifold(tm.load_mesh(hand.HERE / f"stl/{name}_splay_lock_seated.stl"))
    old = hand.manifold(hand.original()[f"{name}_base"][2])
    turn = lambda b, q: b.transform(about(k["axis"], k["pivot"], q)[:3])
    top = k["limits"][1]
    assert all(hit(free, turn(base, q)) < 1e-3 for q in np.linspace(0, top, 5))
    assert hit(seated.translate(tuple(z * 0.02)), turn(base, -0.5)) < 1e-3  # seats on the rest stop
    assert hit(seated, turn(base, 0.5)) > 1e-3  # and stops the finger opening
    assert hit(seated, turn(old, -0.5)) > 1.0  # control: the old base has no pocket
    # The spread range and both travel stops are untouched.
    palm = hand.manifold(hand.modified()["palm_10"][2])
    assert hit(palm, turn(base, 0)) < 1e-3 and hit(palm, turn(base, top)) < 1e-3
    assert hit(palm, turn(base, -0.7)) > 1e-3 and hit(palm, turn(base, top + 0.7)) > 1e-3


def test_reports_match_the_files():
    report = json.loads((hand.HERE / "report.json").read_text())
    assert report["status"] == "pass" and report["access"]["passed"] == report["access"]["checks"]
    stiff = json.loads((hand.HERE / "stiffness.json").read_text())["fingers"]
    for n in ds.NAMES:
        for side in ("open", "close"):
            assert 0 < stiff[n][side]["total_deg_at_100_Nmm"] < 1.0
            assert stiff[n][side]["palm_deg"] < stiff[n][side]["palm_deg_without_ties"]
        # Without the lock the cord alone cannot reach the lower target.
        assert max(stiff[n]["contact_at_100_Nmm"]["return_cord_holds_Nmm"]) < 75
