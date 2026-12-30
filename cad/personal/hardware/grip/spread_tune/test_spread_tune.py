"""timeout 60 python -m pytest -q test_spread_tune.py"""

import ast
import json
import sys

import bench as b
import model as m
import pytest

sys.path.insert(0, str(m.HW / "splay"))


def test_model_reproduces_the_project_budget_when_fed_its_assumptions():
    """No dowel friction, no assist, bare finger, 2.75 N at rest: hand pulls in ../../layout/budget.json."""
    a = m.ASSUMED | dict(glove_mass=1.0, main_N=0.0, assist_N=0.0, pin_mu=0.0)
    for n in m.FINGERS:
        want = json.loads((m.HW / "layout/budget.json").read_text())["channels"]["nominal"][n + "_side"]["hand_N"]
        assert m.hand_need(n, 2.75, 0.0, a=a) == pytest.approx(want, abs=0.002)
        r = m.files()[1]["nominal", n]
        assert m.hand_need(n, 2.75, 0.0, a=a) * m.friction(n) == pytest.approx(r["holds_stop_N"], abs=0.02)


def test_only_spread_rows_are_read():
    _, t, _, wrap, tube = m.files()
    assert all(tube[n]["tube"] == n + "_side" for n in m.FINGERS) and wrap["nominal", "index"] == pytest.approx(54.072)


def test_line_need_matches_short_lanes_for_its_own_spring():
    for n in m.FINGERS:
        r = m.files()[1]["nominal", n]
        assert m.line_need(n, m.NOW, r["pull_N"]) == pytest.approx(r["need_mm"], abs=0.03)
    assert m.have(150) == pytest.approx(json.loads((m.GRIP / "short_lanes/travel.json").read_text())["available_mm"]["150"], abs=0.01)


def test_return_wins_and_the_spread_reaches_its_stop():
    for n in m.FINGERS:
        g, a = m.files()[0][n], m.ASSUMED
        least, low, high = m.rest_pull(n)
        against = g["gravity_Nmm"] * a["glove_mass"] + m.curl(n) + m.pin(1.5) + a["drag_N"] * g["side_arm_mm"][0]
        assert low * (1 - a["relax"]) * g["cord_arm_mm"][0] == pytest.approx(against) and high < 2.5
        f = m.hand_need(n)
        full = m.full_pull(n, high)
        assert f * g["side_arm_mm"][1] == pytest.approx(full * g["cord_arm_mm"][1] + g["gravity_Nmm"] * 1.1 + m.curl(n) + m.pin(full, f), rel=1e-3)


def test_numbers_claimed_in_the_readme():
    r = json.loads((m.HERE / "report.json").read_text())
    assert r == json.loads(json.dumps(m.report())), "run model.py"
    flat = {n: r["lanes"][n]["hand_flat"] for n in m.FINGERS}
    up = {n: r["lanes"][n]["spreading_straight_up"] for n in m.FINGERS}
    assert {n for n in flat if flat[n]["open"]} == {"middle", "ring", "little"}
    assert not any(up[n]["open"] for n in up)
    assert all(v["spare_mm"]["150"] >= 1 for q in (flat, up) for v in q.values())
    for n in m.FINGERS:
        s = r["stuck"][n]
        assert s["normal_mark_N"] < flat[n]["floor_N"] and s["torque_on_the_lock_at_break_Nmm"] < 100
        assert s["runs_on_to_180_deg_if_the_pin_never_breaks_N"] < m.CEILING


def test_lead_formula_is_the_equalizers():
    sys.path.insert(0, str(m.GRIP / "equalizer"))
    import balance as eq
    for t in (1.0, 2.0, 3.0):
        assert m.lead_break(t + m.FORK - eq.CLEVIS, 200) == pytest.approx(eq.pin_break(t, 200))


def test_saved_geometry():
    parts, chk = (json.loads((m.HERE / f"{n}.json").read_text()) for n in ("parts", "check"))
    assert parts["fork_inside"] == m.FORK and tuple(parts["loop_length"]) == b.m_loop and not chk["failed"] and all(chk["checks"].values())
    assert {p.stem for p in (m.HERE / "stl").glob("*.stl")} == set(parts["parts"])
    jobs = json.loads((m.HERE / "slicing.json").read_text())["jobs"]
    assert all(all(j["checks"].values()) for j in jobs.values())


GOOD = dict(locks_out="yes", returns="yes", tube_up_g="560", tube_down_g="446", loop_mm="24", loop_400g_mm="29", loop_600g_mm="31.5", reach_flat_g="340",
            reach_glove_g="350", reach_up_g="", drum_left_deg="20", hold_loss_mm="0.4", weakest_g="1700")
LEADS = [("3.10", str(g)) for g in (610, 600, 620, 615, 605, 595, 625, 610, 612, 608)]


def test_a_good_sheet_is_ready_and_gives_a_stop_mark():
    state, why, n = b.judge("ring", GOOD, LEADS)
    assert (state, why) == ("READY", []) and n["straight_up"].startswith("NOT")
    assert 24 < n["stop_at_loop_mm"] < 31.5 and n["floor_N"] < n["breaks_N"][0] <= n["breaks_N"][1] < n["cap_N"] < 8


FAULTS = [
    (dict(locks_out=""), LEADS, "locks_out"), (dict(returns="no"), LEADS, "returns"), (dict(reach_glove_g=""), LEADS, "reach_glove_g"),
    (dict(reach_flat_g="3.4"), LEADS, "newtons"), (dict(reach_flat_g="nan"), LEADS, "not a number"), (dict(reach_up_g="x"), LEADS, "reach_up_g"),
    (dict(tube_down_g="520"), LEADS, "tube"), (dict(loop_600g_mm="28"), LEADS, "longer"), (dict(loop_mm="50", loop_400g_mm="55", loop_600g_mm="58"), LEADS, "does not fit"),
    (dict(loop_400g_mm="34", loop_600g_mm="39"), LEADS, "Try 12 mm"), (dict(drum_left_deg="4"), LEADS, "drum"), (dict(hold_loss_mm="2"), LEADS, "creeps"),
    (dict(reach_glove_g="520"), LEADS, "no window"), (dict(weakest_g="900"), LEADS, "too late"), ({}, LEADS[:9], "9 of 10"),
    ({}, LEADS[:9] + [("2.75", "610")], "more than one web"), ({}, LEADS[:9] + [("3.10", "480")], "too early"), ({}, LEADS[:9] + [("3.10", "800")], "too late"),
    ({}, LEADS[:9] + [("3.10", "6.1")], "newtons"), ({}, [], "0 of 10"),
]


@pytest.mark.parametrize("change,leads,word", FAULTS)
def test_planted_faults_are_held(change, leads, word):
    state, why, _ = b.judge("ring", GOOD | change, leads)
    assert state == "HOLD" and any(word in w for w in why), why


def test_straight_up_needs_its_own_reading():
    assert b.judge("ring", GOOD | dict(reach_up_g="370"), LEADS)[2]["straight_up"] == "allowed"
    assert b.judge("ring", GOOD | dict(reach_up_g="450"), LEADS)[2]["straight_up"].startswith("NOT")


def test_readings_never_raise_the_cap():
    assert b.judge("ring", GOOD | dict(tube_down_g="500", weakest_g="9000"), LEADS)[2]["cap_N"] <= m.CAP


def test_blank_sheets_are_blank(tmp_path):
    out = b.check(m.HERE / "lanes_blank.csv", m.HERE / "breaks_blank.csv")
    assert {v[0] for v in out.values()} == {"BLANK"}


def test_next_web_recovers_the_lead():
    for mpa in (170, 220, 280):
        r = b.next_web(3.1, [m.lead_break(3.1, mpa) / b.GRAM] * 3, "index")
        assert abs(r["lead_MPa"] - mpa) <= 1 and m.lead_break(r["use"], mpa) == pytest.approx(r["target_N"], rel=0.07)
    assert b.next_web(3.1, [m.lead_break(3.1, 420) / b.GRAM], "ring")["use"] is None


def test_no_device_code():
    for p in m.HERE.glob("*.py"):
        names = {a.name.split(".")[0] for q in ast.walk(ast.parse(p.read_text())) if isinstance(q, ast.Import) for a in q.names}
        assert not names & {"serial", "socket", "requests", "usb"}
