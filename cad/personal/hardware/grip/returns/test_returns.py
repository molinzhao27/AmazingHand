"""Checks of the coupled-drive returns. From cad/personal:

    timeout 170 python -m pytest -q hardware/grip/returns/test_returns.py            about a minute
    ... -k index        one finger. The four fingers and -k whole can run at the same time

Every test is stopped by an alarm if it hangs. Nothing is mocked. The line path comes from grip/distal and
hardware/assist, the forward motion from MuJoCo.
"""

import json
import shutil
import signal
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import design as d  # noqa: E402
import coupled as c  # noqa: E402
from hardware.assist.geometry import Assist  # noqa: E402
from hardware.grip.distal import route  # noqa: E402

LAW = json.loads((HERE / "law.json").read_text())
INPUTS = c.read()
each = pytest.mark.parametrize("n", c.FINGERS)


@pytest.fixture(autouse=True)
def alarm():
    def stop(*_):
        raise TimeoutError("test took longer than 60 s")
    old = signal.signal(signal.SIGALRM, stop)
    signal.alarm(60)
    yield
    signal.alarm(0)
    signal.signal(signal.SIGALRM, old)


_made = {}


def finger(n):
    if n not in _made:
        _made[n] = d.load(n, LAW, INPUTS)
    return _made[n]


def pull(n, pose):
    return LAW["fingers"][n]["pulls"][pose]["carriage_N"]


def poses(n, count, low):
    """Random poses inside the commanded range. low: all joints near straight, where they affect each other."""
    f, r = finger(n), np.random.default_rng(7)
    lo = np.maximum(f.lo, 0) + ([0.5, 0, 0] if n == "index" else 0)
    hi = np.minimum(f.hi, lo + [20, 11, 40]) if low else f.hi - 1
    return r.uniform(lo, hi, (count, 3))


@each
@pytest.mark.parametrize("low", [False, True])
def test_main_line_is_the_fingertip_study(n, low):
    f = finger(n)
    s0 = route.evaluate(n, np.r_[0, f.q["rest"]])[0]
    for q in poses(n, 60, low):
        s, arm, _ = route.evaluate(n, np.r_[0, q])
        near, r = f.near(q), np.radians(q)
        tol = 0.08 if q[1] < c.PIP_FREE else 0.02  # a table with a coarse grid near straight, exact elsewhere
        got = np.array([a(v) for a, v in zip(f.arm, r)]) + near[:3]
        assert got[:2] == pytest.approx(arm[1:3], abs=tol)
        assert got[2] == pytest.approx(arm[3], abs=max(tol, 0.05))  # travel.json gives the ratio every 5 degrees
        assert f.pulls(q)[0] == pytest.approx(s0 - s, abs=0.03)


@each
def test_friction_turn_matches_the_full_path(n):
    f = finger(n)
    for q in np.r_[poses(n, 25, False), poses(n, 25, True)]:
        want = f.f.path(0.0, tuple(q))[2]
        assert f.w0 + sum(t(v) for t, v in zip(f.turn, np.radians(q))) + f.near(q)[3:6] == pytest.approx(want, abs=0.03)


@each
def test_assist_is_the_assist_study(n):
    f, a = finger(n), Assist(c.KIN)
    for q in (12, 27, 33, 48, 71, 84):
        s = a.state({**c.KIN.rest, n: np.array([0.0, q, 20, 10])})[f"{n}_assist"]
        assert float(f.assist(np.radians(q))) == pytest.approx(s["mcp_arm_mm"], abs=0.05)


@each
def test_inputs_are_the_committed_cad(n):
    x = INPUTS["fingers"][n]
    sweep = json.loads((HERE / "../distal/travel.json").read_text())["digits"][n]
    assert x["dip_arm_ratio"] == [[r["dip_deg"], round(r["arm_mm"][1] / r["arm_mm"][0], 4)] for r in sweep["dip_sweep_at_bottle"]]
    f = finger(n)
    for p in ("bottle", "rest", "fist", "straight"):
        arms = sweep["poses"][p]["arms_mm"]["after"]
        assert [float(a(np.radians(q))) + v for a, q, v in zip(f.arm, f.q[p], f.near(f.q[p]))] == pytest.approx(arms[1:], abs=0.06)


@each
def test_work_balance(n):
    """Closing torque per newton of carriage is the slope of carriage travel, without friction."""
    f = finger(n)
    for q in poses(n, 20, False):
        if q[1] < c.PIP_FREE + 1:
            continue
        slope = [float(f.share @ (f.pulls(q + e) - f.pulls(q - e))) / np.radians(0.2) for e in np.eye(3) * 0.1]
        assert f.lever(q, 0.0) == pytest.approx(slope, abs=0.01)


@each
def test_law_table_against_mujoco(n):
    """The JSON torque against the passive tendon torque of dynamics/trimmed.xml."""
    f = finger(n)
    b = c.loaded.A.trimmed(c.loaded.A.REFERENCE_K)
    m, s = b.m, b.d
    m.opt.gravity[:] = 0
    m.actuator_gainprm[:], m.actuator_biasprm[:] = 0, 0
    for name, v in LAW["fingers"][n]["mujoco"].items():
        i = m.tendon(name).id
        m.tendon_stiffness[i], m.tendon_lengthspring[i] = v["stiffness_N_per_m"], v["springlength_m"]
    m.dof_damping[:] = 0
    import mujoco
    for k in range(0, 12, 2):
        q = f.q["rest"].copy()
        for j, name in enumerate(c.JOINTS):
            t = LAW["fingers"][n]["joints"][name]["table"]
            q[j] = t[min(1 + k, len(t) - 1)][0]
        s.qpos[f.f.indices] = np.radians(q)
        s.qvel[:] = 0
        mujoco.mj_forward(m, s)
        want = [np.interp(q[j], *np.array(LAW["fingers"][n]["joints"][name]["table"])[:, [0, 4]].T) for j, name in enumerate(c.JOINTS)]
        assert -s.qfrc_spring[f.f.indices] * 1e3 == pytest.approx(want, abs=0.05)


@each
def test_rest_and_fist(n):
    f = finger(n)
    for side in ("straight", "fist"):
        assert f.off(f.solve(F=pull(n, "rest"), start=f.q[side])["angles_deg"], "rest") < 0.05
    q = f.solve(F=pull(n, "fist"), start=f.q["rest"])["angles_deg"]
    assert q[:2] == pytest.approx(f.q["fist"][:2], abs=0.1)
    # The known shortfall: the fingertip stops early. If this improves, the README must change.
    assert 10 < f.q["fist"][2] - q[2] < 22 and 3 < f.off(q, "fist") < 9
    assert max(v["drum_N"] for v in LAW["fingers"][n]["pulls"].values()) < INPUTS["limits_drum_N"]["trial"]


@each
def test_rest_settles_in_mujoco(n):
    f = finger(n)
    for start in ("straight", "fist"):
        q, speed = c.mujoco_settle(f, pull(n, "rest"), start=start)
        assert speed < 0.5 and f.off(q, "rest") < 1.0, (start, q)


@each
def test_fist_and_side_up_settle_in_mujoco(n):
    f, F = finger(n), pull(n, "fist")
    q, speed = c.mujoco_settle(f, F, start="rest")
    assert speed < 0.5 and q == pytest.approx(f.solve(F=F, start=f.q["rest"])["angles_deg"], abs=1.5)
    q, _ = c.mujoco_settle(f, F, up="palm_up", start="rest")
    assert q == pytest.approx(f.solve("palm_up", F=F, start=f.q["rest"])["angles_deg"], abs=1.5)


@each
def test_opens_by_itself_any_way_up(n):
    f = finger(n)
    for up in c.ORIENTATIONS:
        q = f.solve(up, F=0.2, mu=-f.mu, start=f.q["fist"])["angles_deg"]
        assert np.all(q <= f.q["straight"] + 0.1), up
    # and with the forward model, limp line, in the worst case for weight
    up = max(c.ORIENTATIONS, key=lambda u: (-f.weight(f.q["straight"], u)).max())
    q, _ = c.mujoco_settle(f, 0.0, up=up, start="fist")
    assert np.all(q <= f.q["straight"] + 1.0)


@each
def test_present_returns_do_not_hold_rest(n):
    """The reason for the new springs."""
    s = json.loads((c.ROOT / "elastic/balanced/screen.json").read_text())["digits"][n]["spans"]
    f = c.Finger(n, INPUTS)
    f.fit(*(np.array([r[k] for r in s]) * f.returns(f.q[p])[1] for k, p in (("rest_N", "rest"), ("fist_N", "fist"))))
    q, best = None, []
    for F in np.arange(1.0, 6.0, 0.25):
        q, _ = f.solve(F=F, start=q, report=False)
        best.append(f.off(q, "rest"))
    assert min(best) > 3


@each
def test_trim_corrects_a_different_finger(n):
    """Lines pull 12 % less than designed. Trim must recover the pose from the readings alone."""
    f = c.Finger(n, INPUTS)
    f.set(finger(n).rate, finger(n).free)
    lever = f.lever
    f.lever = lambda q, mu=None: 0.88 * lever(q, mu)
    read = {p: (f.solve(F=pull(n, p) * 1.12)["angles_deg"], pull(n, p) * 1.12) for p in ("rest", "fist")}
    before = f.off(f.solve(F=pull(n, "rest"))["angles_deg"], "rest")
    t = d.trim(n, read, LAW, INPUTS)
    f.set(t["rate_N_per_mm"], t["free_length_mm"])
    assert f.off(f.solve(F=pull(n, "rest"))["angles_deg"], "rest") < min(0.2, before)
    with pytest.raises(ValueError, match="stop"):
        d.trim(n, {**read, "rest": (np.array([25, 30, f.lo[2]]), 2.0)}, LAW, INPUTS)


def test_whole_bad_inputs_are_refused(tmp_path):
    def broken(change):
        x = json.loads((HERE / "inputs.json").read_text())
        change(x)
        p = tmp_path / "x.json"
        p.write_text(json.dumps(x))
        with pytest.raises(ValueError):
            c.read(p)
    broken(lambda x: x["equalizer"].update(assist_share=1.2))
    broken(lambda x: x["fingers"].pop("ring"))
    broken(lambda x: x["fingers"]["ring"].update(assist_arm_mm=-6))
    broken(lambda x: x["fingers"]["ring"].update(assist_arm_mm=[[30, 6], [10, 6]]))
    broken(lambda x: x["fingers"]["ring"].update(assist_arm_mm="six"))


def test_whole_limits_are_recorded():
    """Every motion rule holds. Only the little finger's strip misses the printable section, slightly."""
    for n, r in LAW["fingers"].items():
        assert {k for k, v in r["checks"].items() if not v} == ({"mcp_pip_strip_fits"} if n == "little" else set())
        lo, hi = INPUTS["design"]["area_mm2"]
        for j in ("mcp", "pip"):
            assert 0.95 * lo < r["joints"][j]["section_mm2_at_assumed_modulus"] < 1.05 * hi
        assert r["joints"]["dip"]["section_mm2_at_assumed_modulus"] < lo  # needs its own thinner or softer piece


def test_whole_command_line_rebuilds_the_law(tmp_path):
    """A fresh process, importing the CAD numbers again, must give the committed files."""
    shutil.copy(HERE / "inputs.json", tmp_path / "inputs.json")
    run = [sys.executable, "-B", str(HERE / "design.py"), "--inputs", str(tmp_path / "inputs.json"), "--out", str(tmp_path / "law.json"),
           "--distal", str(HERE / "../distal/travel.json"), "--sheaths", str(HERE / "../wrist/lines.csv"), "--assist"]
    subprocess.run(run, check=True, timeout=55, cwd=tmp_path, capture_output=True)
    assert (tmp_path / "inputs.json").read_text() == (HERE / "inputs.json").read_text()
    new = json.loads((tmp_path / "law.json").read_text())

    def same(a, b, at=""):
        if isinstance(a, dict):
            assert a.keys() == b.keys(), at
            for k in a:
                same(a[k], b[k], f"{at}/{k}")
        elif isinstance(a, list):
            assert len(a) == len(b), at
            for i, (x, y) in enumerate(zip(a, b)):
                same(x, y, f"{at}/{i}")
        elif isinstance(a, float):
            assert a == pytest.approx(b, rel=1e-4, abs=1e-4), at
        else:
            assert a == b, at
    same(new, LAW)
    assert (tmp_path / "targets.csv").read_text() == (HERE / "targets.csv").read_text()
