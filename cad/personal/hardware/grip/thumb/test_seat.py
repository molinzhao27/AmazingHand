"""Quick tests, about 15 s: python -m pytest hardware/grip/thumb/test_seat.py -q   (from cad/personal)

The long sweeps are in check.py. These make sure its report belongs to the files on disk.
"""

import json
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))

from check_assembly import solid  # noqa: E402
from hardware.grip.thumb import check, loads, scene, seat  # noqa: E402
from hardware.grip.thumb.build import merged  # noqa: E402
from hardware.thumb import module as M  # noqa: E402

HERE = Path(__file__).resolve().parent
CHANGES = json.loads((HERE / "changes.json").read_text())
REPORT = json.loads((HERE / "report.json").read_text())


@pytest.fixture(scope="module")
def pair():
    changed = merged({n: scene.shape(n) for n in CHANGES})
    carrier, joint = solid(scene.shape("thumb_carrier")), M.frames()[0]
    return changed, lambda q: carrier.transform(M.swing(q, joint)[:3])


def test_report_is_complete_and_matches_the_files():
    assert set(check.JOBS) <= set(REPORT) and all(v["ok"] for v in REPORT.values())
    assert {k: v for k, v in REPORT["stl_sha256"].items() if k != "ok"} == check.digests()


def test_changes_file():
    assert list(CHANGES)[0] == "thumb_carrier" and CHANGES["thumb_carrier"] == {"bone": 13, "op": "replace", "stl": "stl/thumb_carrier.stl"}
    order = [c["op"] for c in CHANGES.values() if c.get("target") == "palm_10"]
    assert order == sorted(order, reverse=True)  # union before subtract
    for c in CHANGES.values():
        m = scene.shape(Path(c["stl"]).stem)
        assert m.is_volume and m.body_count == 1 and m.volume > 0


def test_carrier_is_in_the_rest_frame():
    new, old = solid(scene.shape("thumb_carrier")), solid(scene.mesh("thumb_carrier"))
    assert (new ^ old).volume() > 0.97 * old.volume()


def test_faces_meet_just_past_36_and_nowhere_before(pair):
    palm, turn = pair
    assert max((turn(q) ^ palm).volume() for q in np.arange(0, 36.01, 1.5)) < 1e-3
    assert (turn(36.5) ^ palm).volume() > 1
    assert turn(36).min_gap(palm, 1) < 0.05


def test_rest_stop_is_unchanged(pair):
    palm, turn = pair
    before = solid(scene.mesh("palm_10")).min_gap(solid(scene.mesh("thumb_carrier")), 1)
    assert turn(0).min_gap(palm, 1) == pytest.approx(before, abs=0.01)
    assert (turn(-1) ^ palm).volume() > 0.1


def test_flanks_hold_the_opening_and_the_twist():
    """Push of the outboard flank opposes both parts of the bottle's moment."""
    _, load, *_ = next(loads.cases())
    p, n = loads.surfaces()["outboard"][:2]
    moment = np.cross(p, n).mean(0)
    along = seat.on_face(0, 0, 1.0)  # swing direction at the seat
    assert load[3] < 0 < moment[0]
    assert (load[3:] @ along) * (moment @ along) < 0


def test_forces_balance():
    for name, load, *_ in loads.cases():
        _, f, s = loads.solve(load)
        force = sum((f[k][:, None] * s[k][1]).sum(0) for k in s)
        moment = sum(np.cross(s[k][0], f[k][:, None] * s[k][1]).sum(0) for k in s)
        assert np.allclose(force, -load[:3], atol=0.05) and np.allclose(moment, -load[3:], atol=1.0), name


def test_without_the_seat_nothing_holds_36_deg():
    """Control: the present parts leave a full degree of free swing under load."""
    old = solid(scene.mesh("thumb_carrier")).transform(M.swing(36.8)[:3])
    assert (old ^ solid(scene.mesh("palm_10"))).volume() < 1e-3
