"""Force path, signs, units and ceiling of the one-weight-per-digit control."""

import json

import mujoco as mj
import numpy as np
import pytest

from hardware.grip.paired_check import paired as p
from hardware.grip.study import contact as c
from hardware.grip.study.vertical import TRAY


@pytest.fixture(scope="module")
def built():
    return p.model(p.Paired())


def drops(m):
    return np.array([m.joint("drop_" + n).id for n in c.DIGITS])


def test_only_weights_drive_and_nothing_is_propped(built):
    m, d = built
    ids = drops(m)
    assert m.neq == m.nmocap == 0 and not m.actuator_gainprm.any()
    assert not m.jnt_limited[ids].any() and not m.jnt_stiffness[ids].any()
    np.testing.assert_allclose(m.body_mass[m.jnt_bodyid[ids]] * 9.81, p.caps("stop"))
    down = m.opt.gravity / np.linalg.norm(m.opt.gravity)
    np.testing.assert_allclose(m.jnt_axis[ids], np.tile(down, (5, 1)), atol=1e-7)
    np.testing.assert_allclose(down, c.FITS[0]["axis_down"], atol=1e-6)
    pet = m.geom("PET").id
    touching = [
        m.geom(i).name
        for i in range(m.ngeom)
        if m.geom_contype[i] & m.geom_conaffinity[pet]
        or m.geom_contype[pet] & m.geom_conaffinity[i]
    ]
    assert touching and all(n.startswith("patch") for n in touching)  # hand pads only
    before = d.actuator_force.copy()
    d.ctrl[:] = 0
    mj.mj_forward(m, d)
    np.testing.assert_array_equal(d.actuator_force, before)


def test_seated_pose(built):
    m, d = built
    q = np.rad2deg(d.qpos[c.addresses(m)[0]])
    want = np.concatenate([c.FITS[0]["angles_deg"][n] for n in c.DIGITS])
    want[:16:4] = -0.5  # finger spread screws
    np.testing.assert_allclose(q, want, atol=1e-5)


def test_split_arms_and_desk_turns(built):
    """Hinge torque per N of weight, worked out from the two branches by hand."""
    m, d = built
    hinges = c.addresses(m)[0]
    for i, n in enumerate(c.DIGITS):
        line = c.FITS[0]["revised"][n]
        turns = np.array(line["wrap_rad"])
        assert np.all(turns >= TRAY[n + "_flex"] - 1e-7)  # desk tube still counted
        arms = np.array(line["arm_mm"]) * np.exp(-0.12 * turns)
        if n != "thumb":
            assert line["assist_wrap_rad"] >= TRAY[n + "_assist"] - 1e-7
            arms *= 1.5 * 0.9583 * 0.4
            arms[:2] += (
                1.5 * 0.9583 * 0.6
                * np.array(line["assist_arm_mm"])
                * np.exp(-0.12 * line["assist_wrap_rad"])
            )
        e = np.zeros(m.nv)
        e[hinges[4 * i : 4 * i + len(arms)]] = arms * 0.001
        e[drops(m)[i]] = -1
        moment = np.zeros((m.nu, m.nv))
        mj.mju_sparse2dense(
            moment, d.actuator_moment, d.moment_rownnz, d.moment_rowadr, d.moment_colind
        )
        np.testing.assert_allclose(moment[i], e, atol=1e-7)


def test_line_force_is_the_slope_of_its_stored_energy(built):
    m, _ = built
    d = mj.MjData(m)
    k = 1750.0  # N/m, the study's 1.75 N/mm at the drum
    ids = drops(m)

    def at(q):
        d.qpos[:] = q
        d.qvel[:] = 0
        mj.mj_forward(m, d)
        return d.actuator_force.copy(), d.qfrc_actuator.copy()

    q = m.key_qpos[0].copy()
    q[ids] -= 0.0005  # below the ceiling, still taut
    force, torque = at(q)
    np.testing.assert_allclose(force, np.array(p.caps("stop")) - k * 0.0005, atol=0.02)
    np.testing.assert_allclose(torque[ids], -force)  # line lifts the weight
    for j in np.r_[c.addresses(m)[0], ids]:
        energy = []
        for step in (1e-5, -1e-5):
            x = q.copy()
            x[j] += step
            energy.append(np.sum(at(x)[0] ** 2) / (2 * k))
        assert torque[j] == pytest.approx(-(energy[0] - energy[1]) / 2e-5, abs=1e-7)


@pytest.mark.parametrize("mode", ["stop", "linked"])
def test_ceiling_and_slack(mode):
    m, d = p.model(p.Paired(mode=mode))
    ids = drops(m)
    d.qpos[ids] = 0.02  # 20 mm of extra stretch would add 35 N
    mj.mj_forward(m, d)
    np.testing.assert_allclose(d.actuator_force, p.caps(mode))
    d.qpos[ids] = -0.02
    mj.mj_forward(m, d)
    np.testing.assert_array_equal(d.actuator_force, 0)


def test_limits_and_guard():
    assert p.caps("stop") == (4.3, 4.2, 3.9, 3.6, 3.6)
    assert p.caps("linked") == (2.6, 2.6, 2.4, 2.2, 3.6)
    assert p.setup(p.Paired())[-1] == p.setup(p.Paired(mode="linked"))[-1] == 4.0
    with pytest.raises(ValueError):
        p.setup(p.Paired(fraction=1.1))


def test_short_run_repeats_and_restores_the_study():
    plain = c.scene
    a, b = (p.run(p.Paired(), duration=0.05) for _ in range(2))
    assert c.scene is plain
    assert a["max_travel_mm"] == b["max_travel_mm"]
    assert not a["screen"] and np.all(a["peak_drive_n"] <= np.array(a["cap_n"]) + 1e-9)


def test_recorded_control():
    saved = json.loads((p.HERE / "result.json").read_text())
    rows = saved["results"]
    assert saved["scope"] == p.SCOPE
    assert [r["settings"] for r in rows] == [p.asdict(x) for x in p.jobs()]
    for r in rows:
        assert np.all(np.array(r["peak_drive_n"]) <= np.array(r["cap_n"]) + 1e-6)
    # Fails inside the drum limits at the study's friction of 1.2 and below.
    for r in rows:
        if r["inside_drum_limits"] and r["settings"]["mu"] <= 1.2:
            assert not r["clear_and_held"]
        if r["settings"]["mode"] == "linked":
            assert r["transfer_end_support_n"] > 1 and not r["complete"]
    assert rows[-1]["settings"]["mode"] == "study" and rows[-1]["clear_and_held"]
