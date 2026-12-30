"""Headless tests of the real bindings, portable XML, and joint callbacks."""

import mujoco as mj
import numpy as np
import pytest

from .model import BONES, POSES, RANGES, load
from .studio import Studio


@pytest.fixture(scope="module")
def hand():
    return load()


def test_bundle(hand):
    assert hand.nskin == 1 and hand.nmesh == 93
    assert hand.nq == hand.nu == hand.nv == 19
    for part in (
        "palm_core",
        "palm_face",
        "assist_sheath_clamp",
        "pad_thumb_distal",
        "index_splay_lock",
    ):
        assert hand.geom("cad_" + part).group[0] == 1
    assert hand.ntendon == 0
    assert (hand.geom_contype == 0).all()
    assert set(BONES[1:]) <= {hand.body(k).name for k in range(hand.nbody)}
    assert np.array_equal(hand.actuator_trnid[:, 0], np.arange(hand.nq))
    assert not hand.opt.gravity.any()


@pytest.mark.parametrize("pose", list(POSES))
def test_poses(hand, pose):
    data = mj.MjData(hand)
    mj.mj_resetDataKeyframe(hand, data, hand.key("straight").id)
    data.ctrl[:] = POSES[pose]
    mj.mj_step(hand, data, nstep=500)
    np.testing.assert_allclose(np.rad2deg(data.qpos), POSES[pose], atol=0.002)
    assert not np.any(data.warning.number)


def test_controls(hand):
    sim = Studio.__new__(Studio)
    sim.d = mj.MjData(hand)
    sim.m = hand
    sim.snap("rest", True)
    sim.track = [(3, 180, 45)] * 19
    sim.pw = 345
    sim.height = 750
    sim.width = 1000
    sim.cam = mj.MjvCamera()
    sim.reset_cam()
    sim.last = (50, 70)
    sim.active = "orbit"
    sim.motion(None, 100, 200)
    assert sim.cam.azimuth != -104.0
    sim.active = "pan"
    before = sim.cam.lookat.copy()
    sim.motion(None, 20, 10)
    assert np.linalg.norm(sim.cam.lookat - before) > 0
    sim.scroll(None, 0, 1)
    assert sim.cam.distance < 0.326
    for i, r in enumerate(RANGES):
        sim.active = i
        sim.motion(None, sim.width - sim.pw + 181, 0)
        assert sim.d.ctrl[i] == r[1]
        sim.motion(None, sim.width - sim.pw - 7, 0)
        assert sim.d.ctrl[i] == r[0]
        expected = POSES["rest"].copy()
        expected[i] = r[0]
        mj.mj_step(hand, sim.d, nstep=400)
        np.testing.assert_allclose(np.rad2deg(sim.d.qpos), expected, atol=0.002)
        sim.snap("rest", True)
    sim.snap("bottle")
    assert sim.guide
    sim.toggle_guide()
    assert not sim.guide
    np.testing.assert_array_equal(sim.d.ctrl, POSES["bottle"])
