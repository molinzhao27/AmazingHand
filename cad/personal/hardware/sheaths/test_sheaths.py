import csv
import json
from math import exp, pi

import numpy as np
import pytest

import fixture
import loss
import rod


def straight(length=300.0, step=2.5):
    y = np.linspace(0, length, round(length / step) + 1)
    x = np.column_stack([0 * y, y, 0 * y])
    seat = np.zeros(len(y), bool)
    seat[[0, 1, -2, -1]] = True
    return x, seat


def sideways(t):
    return np.abs(t.shape()[0][:, [0, 2]]).max()


def test_model_finds_the_euler_load_when_the_line_cannot_touch_the_tube(monkeypatch):
    monkeypatch.setattr(rod, "PLAY", 50.0)
    x, seat = straight()
    euler = 4 * pi**2 * 600 * rod.INERTIA / 295**2
    below, above = (rod.Tube(x, seat, [], 600.0, far_end_slides=True) for _ in range(2))
    assert below.solve(0.85 * euler) and sideways(below) < 0.2
    above.settle(1.2 * euler, tries=60)  # runs away sideways, so there is no balance to wait for
    assert sideways(above) > 5


def test_line_on_the_axis_only_squashes_the_tube():
    x, seat = straight()
    t = rod.Tube(x, seat, [], 600.0, with_line=False, far_end_slides=True)
    assert t.solve(12.0) and sideways(t) < 0.01  # sixty times the Euler load
    assert 300 - rod.length(t.shape()[0]) == pytest.approx(12 * 300 / 600 / rod.AREA, rel=0.01)


def test_straight_tube_between_fixed_stops_carries_nothing():
    x, seat = straight()
    t = rod.Tube(x, seat, [], 600.0)
    assert t.solve(12.0) and rod.length(t.shape()[1]) == pytest.approx(300, abs=1e-3)


def test_finer_chain_and_committed_result(monkeypatch):
    rows = rod.run("index_flex", "combs", loads=(0.2, 4, 8))
    saved = {r["T_N"]: r["lost_mm"] for r in json.loads((rod.HERE / "rod.json").read_text())["cases"]["index_flex"]}
    assert rows[-1]["lost_mm"] == pytest.approx(saved[8], abs=0.02)
    monkeypatch.setattr(rod.centreline, "__defaults__", (1.25,))
    fine = rod.run("index_flex", "combs", loads=(0.2, 4, 8))
    assert fine[-1]["lost_mm"] == pytest.approx(saved[8], abs=0.03)
    assert abs(fine[-1]["line_turn_deg"] - rows[-1]["line_turn_deg"]) < 2


def test_contact_formula_against_a_ball(monkeypatch):
    # rx = ry when the bend is d^2 / 4r: then the exact ball-on-ball result applies. The fit is about 5 % low there.
    d, r = loss.COIL["wire"], (loss.COIL["od"] - loss.COIL["wire"]) / 2
    exact = (9 * 10**2 / (16 * d / 4 * (loss.STEEL / 2) ** 2)) ** (1 / 3)
    assert loss.coil_squash(10, d * d / 4 / r, d) == pytest.approx(exact, rel=0.06)


def test_bare_tube_matches_the_bench_budget():
    for c, row in loss.table().items():
        assert row["ptfe"] == pytest.approx(loss.lines()[c]["allowed"], abs=2e-3)


def fake(coil=0.05, creep=0.05):
    rows = []
    for s, k in (("bare_line", 0.055), ("ptfe", 0.055 + 0.27), ("coil", 0.055 + coil)):
        for _ in range(3):
            for d, g in [("load", g) for g in (100, 300, 500, 700, 900)] + [("hold", 900), ("unload", 100)]:
                rows.append(dict(setup=s, dir=d, load_g=float(g), minutes=0.0, mark_mm=10 + k * g * loss.G + (creep if d == "hold" and s == "coil" else 0)))
    return rows


def test_readings_give_back_the_values_put_in():
    out, problems = loss.judge(fake())
    assert not problems and out["coil_passes"]
    v = loss.lines()["index_flex"]
    T = 800 * loss.G
    assert out["ptfe"]["effective_MPa"] == pytest.approx(loss.mean_tension(T, 0.12 * v["turn"]) * v["length"] / (0.27 * T * loss.AREA), abs=1)
    left = out["drum_travel_left_mm"]
    assert left["index_flex"]["coil"] == pytest.approx(v["left"] + v["allowed"] - 0.05 * v["desk"], abs=0.02)
    assert left["middle_flex"]["coil"] is None  # 8.2 N was not reached by 900 g, so no answer is invented


@pytest.mark.parametrize("change", [dict(coil=0.2), dict(creep=0.5)])
def test_a_soft_or_creeping_coil_fails(change):
    assert not loss.judge(fake(**change))[0]["coil_passes"]


def test_empty_templates_are_refused():
    for name, keys in (("readings", ("mark_mm",)), ("friction", ("pull_n", "payout_n"))):
        with pytest.raises(SystemExit):
            loss.rows_of(loss.HERE / f"templates/{name}.csv", keys)


def test_friction():
    turn = loss.lines()["index_flex"]["turn"]
    rows = [dict(setup="coil", load_g=g, pull_n=g * loss.G * exp(0.15 * turn), payout_n=g * loss.G * exp(-0.15 * turn)) for g in (300.0, 700.0)]
    assert loss.friction(rows)["coil"]["mu"] == 0.15


def test_board_carries_the_real_curve():
    c, off, _ = fixture.curve()
    v = loss.lines()["index_flex"]
    assert off < 1e-6
    assert rod.length(c) == pytest.approx(v["length"], abs=0.05)
    assert rod.turn(rod.centreline("index_flex", 0.5)[0]) == pytest.approx(np.degrees(v["turn"]), abs=0.2)


def test_tube_and_coil_clear_the_gates():
    c = fixture.curve()[0]
    for name, (x, y, a) in fixture.places().items():
        if not name.startswith("gate"):
            continue
        a = np.radians(a)
        local = (c - [x, y]) @ np.array([[np.cos(a), np.sin(a)], [-np.sin(a), np.cos(a)]])
        near = local[abs(local[:, 1]) < fixture.GATE_T / 2]
        assert abs(near[:, 0]).max() + loss.COIL["od"] / 2 < fixture.GATE_D / 2


def test_parts_are_solid_and_bored():
    for name, s in fixture.parts().items():
        assert s.isValid() and len(s.Solids()) == 1
        axis = fixture.cyl(fixture.STOP_D - 0.02, 0.5, s.BoundingBox().zmax - 0.1)
        assert s.intersect(axis).Volume() < 1e-6, name


def test_ten_coils_fit_the_existing_combs_and_fan():
    gap = json.loads((loss.LAYOUT / "layout.json").read_text())["min_gap_bound_mm"] + rod.OD - loss.COIL["od"]
    assert gap > 0.3 and loss.COIL["od"] < rod.P.guide_d
    assert max(v["length"] for v in loss.lines().values()) < loss.COIL["length"]


def test_template_rows():
    rows = list(csv.DictReader((loss.HERE / "templates/readings.csv").open()))
    assert {r["setup"] for r in rows} == {"bare_line", "ptfe", "coil"}
