"""python -m pytest -q test_fixture.py     Planted faults: the checks and the judge must see them."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check as c  # noqa: E402
import fixture as x  # noqa: E402
import loads as L  # noqa: E402


def readings(slope=0.0093, lost=0.12, plain=640, shim=620, slick=300, slack=20, empty=(20, 15), slide=1.0, hold=None):
    rows = [dict(r) for r in L.BLANK]
    empty = iter(empty)
    grams = {"slack_hand": slack}
    for r in rows:
        for k in L.FIELDS:
            r.setdefault(k, "")
        t = r["test"]
        if t in ("slip","hold"):
            r.update(clear_of_stops="yes",seated="yes")
        if t == "calibrate":
            r["scale_N"] = slope * r["pull_g"] - lost
        elif t.startswith("empty"):
            r["pull_g"] = next(empty)
        elif t == "slip":
            r["pull_g"] = slick if r["wrap"] == "slick" else shim if r["track_shim_mm"] else plain
        elif t == "hold":
            r.update(pull_g=hold or round((L.LOAD + lost) / slope) + 1, seconds=30, slide_mm=slide)
        else:
            r["pull_g"] = grams[t]
    return rows


def test_a_good_run_passes():
    out = L.judge(readings())
    assert out["controls"] == "pass" and out["result"].startswith("held")


@pytest.mark.parametrize("fault, word", [
    (dict(slack=200), "wedged"), (dict(slick=600), "wedged"), (dict(shim=450), "saddles"), (dict(empty=(90, 80)), "empty sled"),
    (dict(empty=(38, 2)), "empty sled"), (dict(slope=0.006), "calibration"), (dict(lost=1.0), "calibration")])
def test_bad_controls_give_no_result(fault, word):
    out = L.judge(readings(**fault))
    assert out["result"].startswith("no result") and any(word in w for w in out["controls"])


@pytest.mark.parametrize("fault", [dict(slide=2.5), dict(hold=530)])
def test_slip_or_too_little_pull_is_not_a_hold(fault):
    assert L.judge(readings(**fault))["result"].startswith("did not hold")


def test_blank_card_is_refused():
    with pytest.raises(SystemExit):
        L.judge([dict.fromkeys(L.FIELDS, "") | r for r in L.BLANK])


def test_assist_never_passes_five_newtons():
    assert max(L.most(s["assist"]) for s in L.STAGES) < 5 < L.most(500)
    assert max(L.most(s[k]) for s in L.STAGES for k in ("main", "thumb")) < 8


def test_pull_is_along_the_bottle():
    a, b = (c.np.array(x.xy(s)) for s in (0, 100))
    assert c.np.dot((b - a) / 100, x.f.DOWN[:2]) > 0.9998
    hole = x.post().BoundingBox().zmax - x.POST_TOP + x.PLANK_Z[1]
    assert hole == pytest.approx(x.CENTRE[2])


def test_marbles_outside_the_weight_are_seen(monkeypatch):
    monkeypatch.setattr(x, "MARBLES", [(-20.0, 0.0), (130.0, -24.0), (130.0, 24.0)])
    assert not dict(c.balance())["three_marbles_loaded"]["pass"]


def test_short_slack_is_seen(monkeypatch):
    monkeypatch.setattr(x, "SLACK", 20.0)
    assert not dict(c.slide())["everything_goes_slack"]["pass"]


def test_high_saddle_hits_the_hand(monkeypatch):
    monkeypatch.setattr(x, "SADDLES", (-20.0, 62.0))
    assert not c.around_the_hand()[0][1]["pass"]


def test_the_old_rear_clamp_is_in_the_way(monkeypatch):
    monkeypatch.setattr(x, "CLAMPS", x.f.CLAMPS)
    assert "slide/clamp_0" in c.fits(0.0)[0][1]["overlap_mm3"]
@pytest.mark.parametrize("fields", [
    {"track_shim_mm": 0.6}, {"wrap": "slick"}, {"stage": 2}, {"stage": 5},
    {"slide_mm": -1}, {"slide_mm":"nan"}, {"seconds":float("inf")}, {"pull_g":620},
    {"pull_g": "missing"}, {"slide_mm":""}, {"seated":""}, {"clear_of_stops":"no"},
])
def test_inconsistent_or_invalid_holds_do_not_count(fields):
    rows=readings()
    rows[-1].update(fields)
    assert L.judge(rows)["result"].startswith("no result")


def test_flat_calibration_is_not_a_hold():
    assert L.judge(readings(slope=0,hold=550))["result"].startswith("no result")


def test_unexpected_extra_measurement_cannot_be_silently_skipped():
    rows=readings()
    rows.append(rows[-1] | {"pull_g":"", "slide_mm":6.0})
    assert L.judge(rows)["result"].startswith("no result")


def test_slip_at_low_force_invalidates_a_contradictory_hold():
    assert L.judge(readings(plain=500,shim=495))["result"].startswith("no result")
