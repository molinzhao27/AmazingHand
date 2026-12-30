"""cd cad/personal && HAND_OUT=/path/to/out python -m pytest -q hardware/grip/autolock"""

import json

import numpy as np
import pytest
import trimesh as tm

from hardware.grip.autolock import check, hand
from hardware.grip.autolock import design as ds
from hardware.knuckles.check import hit


@pytest.fixture(scope="module")
def index():
    return check.Finger("index")


def test_files_are_closed_and_complete():
    names = {n for n, _, _ in hand.manifest(ds.HERE)}
    assert {f"{n}_{p}" for n in ds.NAMES for p in ("base", "strut", "strut_pin")} <= names
    assert not any("splay_lock" in n or "lock_bore" in n for n in names)  # replaces the screw locks
    for name, _, path in hand.manifest(ds.HERE):
        m = tm.load_mesh(path)
        assert m.is_volume and m.body_count == 1, name
    assert tm.load_mesh(ds.HERE / "stl/strut_sizes_plate.stl").body_count == 4 * len(ds.SIZES)


def test_files_match_the_design():
    for n in ds.NAMES:
        for part, shape in (("base", ds.base(n)), ("strut", ds.strut(n))):
            assert tm.load_mesh(ds.HERE / f"stl/{n}_{part}.stl").volume == pytest.approx(shape.Volume(), rel=3e-3)


def test_set_strut_holds_and_raised_strut_frees(index):
    q = np.linspace(1, index.hi, 6)
    assert all(hit(index.at(a, 0), index.palm) > 0.01 for a in q)
    assert all(hit(index.at(a, ds.LIFT), index.palm) < check.EPS for a in q)


def test_the_check_notices_a_missing_recess(index):
    plain = hand.manifold(hand.original()["palm_10"][2])
    assert hit(index.at(index.hi, ds.LIFT), plain) > 1


def test_little_finger_bend_cannot_work_the_lock():
    """Why the lock is not driven by the bend: little is only 2 deg further round the bottle than at rest."""
    from hardware.knuckles.module import dimensions

    grip = hand.target_pose()
    assert grip["little"][1] - dimensions()["little"].rest[0] < 3


def test_report():
    r = json.loads((ds.HERE / "report.json").read_text())
    assert r["status"] == "pass" and r["fit"]["assist_lines_included"]
