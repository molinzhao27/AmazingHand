"""python -m pytest -q test_catch.py     Planted faults: the checks and the judge must see them."""

import csv
import json
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import catch as c  # noqa: E402
import check_catch as k  # noqa: E402
import judge as j  # noqa: E402
import motion as m  # noqa: E402

GOOD = {"ladder_mm": 3.0, "bottle_height_mm": 200, "bottle_mass_g": 530, "hold_s": 30, "card_under_end_mm": 2.4,
        "low_side_zero_mm": 10, "low_front_zero_mm": 10, "top_side_zero_mm": 17, "top_front_zero_mm": 17,
        "low_side_end_mm": 10, "low_front_end_mm": 10, "top_side_end_mm": 18, "top_front_end_mm": 17,
        **{q: "yes" for q in (*j.YES, *j.CAUGHT)}}


@pytest.fixture(autouse=True)
def clean():
    k.REPORT.clear()


def verdict(**change):
    return j.judge(GOOD | change)["result"]


def test_a_good_run_is_a_hold_and_not_a_rating():
    out = j.judge(GOOD)
    assert out["result"].startswith("held") and out["why"] == ["not a load rating"] and out["slip_at_most_mm"] < 1


@pytest.mark.parametrize("fault", [
    dict(plate_falls_empty="no"), dict(plate_lands="no"), dict(sheet_held_before="no"), dict(sides_free="no"), dict(slack_falls="no"),
    dict(ladder_mm=2.7), dict(hold_s=20), dict(bottle_height_mm=150), dict(bottle_mass_g=900), dict(card_under_end_mm=4), dict(card_under_end_mm=""),
    dict(top_side_end_mm=""), dict(top_side_end_mm=30), dict(sheet_free_end="")])
def test_hidden_support_or_a_bad_reading_gives_no_result(fault):
    assert verdict(**fault) == "no result"


@pytest.mark.parametrize("fault", [dict(sheet_free_end="no"), dict(sheet_free_start="no"), dict(card_under_end_mm=0)])
def test_standing_on_the_catch_is_never_a_hold(fault):
    assert verdict(**fault) == "caught, not held"


@pytest.mark.parametrize("fault", [dict(card_under_end_mm=0.9), dict(top_side_end_mm=2), dict(top_side_end_mm=24, low_side_end_mm=2), dict(top_side_end_mm=5, top_front_end_mm=5)])
def test_too_much_slip_or_tilt_is_not_a_hold(fault):
    assert verdict(**fault) == "not shown to hold"


def test_judge_covers_the_real_motion():
    """Read the gauges on moved bottles, rounded down to whole steps. A verdict of held must be true."""
    held, false = 0, 0
    rng = np.random.default_rng(0)
    for _ in range(1500):
        base = list(m.BASES.values())[rng.integers(len(m.BASES))]
        slip, tilt, a, side = rng.uniform(0, 3), rng.uniform(0, 7), rng.uniform(0, 360), rng.uniform(-1, 1, 2)
        g = m.gaps(base, slip, tilt, a).min()
        R, h = m.turn(tilt, a), GOOD["bottle_height_mm"]
        at = lambda z: (R @ [0, 0, z - m.BELOW])[:2] + side  # noqa: E731
        r = dict(GOOD, card_under_end_mm=max(0, np.floor(g / 0.3 + 1e-9) * 0.3), sheet_free_end="yes" if g > 0 else "no")
        for e, n, z in (("low", 10, j.GUARD_LOW), ("top", 17, h - 8)):
            for b, shift in (("side", at(z)[0]), ("front", -at(z)[1])):
                v = rng.uniform(n, n + 1)
                r[f"{e}_{b}_zero_mm"], r[f"{e}_{b}_end_mm"] = np.floor(v), max(0, np.floor(v + shift))
        if j.judge(r)["result"].startswith("held"):
            held += 1
            false += slip > 2 or tilt > 5
    assert held > 100 and false == 0


def test_the_lowest_foot_never_hides_slip():
    for base in m.BASES.values():
        for slip in (0.5, 1.7):
            for tilt in (0, 1, 3, 5):
                seen = max(0, m.GAP - max(m.gaps(base, slip, tilt, a).min() for a in range(0, 360, 30)))
                assert seen + m.BELOW * (1 - np.cos(np.radians(tilt))) >= slip - 1e-9


def test_tipping_lowers_the_foot_on_that_side():
    g = m.gaps((29, 4, 0), tilt=5, azimuth=90)
    assert g.argmin() == 1 and g[1] < 3 < g[3]
    assert m.gaps((29, 0, 0)) == pytest.approx(3) and m.gaps((29, 0, 0), slip=3) == pytest.approx(0)


def test_every_base_starts_with_its_lowest_foot_3_mm_up():
    for base in m.BASES.values():
        assert m.seat(m.feet(base)).min() == 0 and m.gaps(base).min() == pytest.approx(3)


def test_missing_cards_are_seen(monkeypatch):
    monkeypatch.setattr(c, "CARDS", 8)
    k.plate()
    assert not k.REPORT["plate_lowers_level"]["pass"]


def test_thick_cards_change_the_real_gap(monkeypatch):
    monkeypatch.setattr(c, "UP", c.UP + 0.5)
    k.plate()
    assert not k.REPORT["real_catch_is_3_mm"]["pass"]


def test_small_plate_lets_a_foot_off(monkeypatch):
    monkeypatch.setattr(c, "plate_half", lambda d=65: 36.0)
    k.plate()
    assert not k.REPORT["no_foot_leaves_the_plate"]["pass"]


@pytest.mark.parametrize("where, name, value", [(c, "HOLE", 26.0), (c, "LOW", 7.0), (m, "TILT", 9.0)])
def test_tight_guards_are_seen(monkeypatch, where, name, value):
    monkeypatch.setattr(where, name, value)
    k.movement()
    assert not k.REPORT["guards_stay_clear_within_limits"]["pass"]


@pytest.fixture(scope="module")
def hand():
    return k.Hand(1500)


def test_low_collar_hits_the_hand(hand):
    k.hand_clear(hand, {"collar": c.solids(height=170)["collar"]})
    assert not k.REPORT["hand_clear_of_catch"]["pass"]


def test_tall_fence_hits_the_hand(hand):
    k.hand_clear(hand, {"fence_right": c.lbox(42.5, 61.5, -54, 60, 0, 45)})
    assert not k.REPORT["hand_clear_of_catch"]["pass"]


def test_thumb_or_fingers_in_the_way_are_seen(hand):
    assert k.path_room(hand("rest", (36, 4, 15)), 65, reach=0) > 32 > k.path_room(hand("rest", (30, 4, 15)), 65, reach=0)
    assert k.path_room(hand("straight", (36, 0, 0)), 65) > 32.5 and k.path_room(hand("rest", (36, 0, 0)), 65) < 5


def test_collar_must_be_off_to_load():
    lifted = c.bottle().moved(c.cq.Location(c.cq.Vector(0, 0, 60)))
    assert k.cf.overlaps({"bottle": lifted}, {"collar": c.solids()["collar"]})


def test_files_are_current():
    assert (c.HERE / "interface.json").read_text() == c.f.tidy(c.interface())
    rows = {r["reading"]: r["value"] for r in csv.DictReader((c.HERE / "readings.csv").open())}
    assert set(rows) == set(GOOD) and j.judge(rows)["result"] == "no result"
    assert len(list(csv.reader((c.HERE / "parts.csv").open()))) == len(c.PARTS) + 1
    assert json.loads((c.HERE / "report.json").read_text())["all_pass"]


@pytest.mark.parametrize("field", list(j.NUMBERS))
@pytest.mark.parametrize("bad", ["nan", "inf", "-inf"])
def test_bad_measurement_never_qualifies(field, bad):
    assert verdict(**{field: bad}) == "no result"
