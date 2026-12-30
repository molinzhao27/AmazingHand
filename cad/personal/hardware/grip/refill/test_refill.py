"""python -m pytest -q hardware/grip/refill   (from cad/personal). Reads the saved plates, runs no slicer."""

import copy
import json
from collections import Counter

import pytest
import trimesh

from hardware.grip.refill import refill as r

CHOICE = json.loads(r.CHOICE.read_text())
STL = {("splitter", t): r.GRIP / f"equalizer/stl/links/link_hand_{t:.1f}.stl" for t in r.TONGUES} | {
    ("spread", w): r.GRIP / ("spread_tune/stl/tongue_" + f"{w:.2f}".replace(".", "p") + ".stl") for w in r.WEBS}


def with_(**change):
    c = copy.deepcopy(CHOICE)
    c["splitter"] |= {k: v for k, v in change.items() if k != "spread"}
    c["spread"] |= change.get("spread", {})
    return c


@pytest.mark.parametrize("key", STL, ids=str)
def test_gauge_reads_every_source_part_in_any_turn(key):
    m = trimesh.load(STL[key])
    for quarter in range(4):
        t = m.copy()
        t.apply_transform(trimesh.transformations.rotation_matrix(quarter * 1.5707963267948966, (0, 0, 1)))
        assert r.gauge(t) == key


def test_saved_plates_hold_exactly_the_choice():
    assert r.check(CHOICE) == {"splitter_tongues": {}, "spread_tongues": {}}
    for name, parts in r.jobs(CHOICE).items():
        assert r.held(r.PLATES / f"{name}.3mf") == Counter({r.gauge(trimesh.load(s)): n for s, n in parts.items()})


def test_reports_are_for_these_plates():
    for name in r.jobs(CHOICE):
        s = json.loads((r.PLATES / f"{name}.json").read_text())
        assert s["checks"] and all(s["checks"].values())
        assert s["choice"] == CHOICE["splitter" if name.startswith("splitter") else "spread"]
        assert len(s["parts"]) == sum(r.jobs(CHOICE)[name].values())


@pytest.mark.parametrize("change, plate, missing", [
    ({"assist_mm": 1.8}, "splitter_tongues", {"splitter 1.8 mm": 4}),
    ({"main_mm": 1.4}, "splitter_tongues", {"splitter 1.4 mm": 4}),
    ({"main_mm": 1.6}, "splitter_tongues", {"splitter 1.6 mm": 4}),      # both tendons the same width: eight wanted
    ({"spread": {"index": 3.1}}, "spread_tongues", {"spread 3.1 mm": 1}),
    ({"spread": {"ring": 2.05}}, "spread_tongues", {"spread 2.05 mm": 1}),
])
def test_changed_choice_without_a_new_plate_is_short(change, plate, missing):
    assert r.check(with_(**change))[plate] == missing


def test_too_few_copies_is_short():
    c = with_(copies_of_each=3)
    have = Counter({r.gauge(trimesh.load(s)): n for s, n in r.jobs(c)["splitter_tongues"].items()})
    assert r.short(have, r.wanted(c)["splitter_tongues"]) == {"splitter 1.6 mm": 1, "splitter 1 mm": 1}


def test_the_one_of_each_sample_plate_is_three_short():
    from hardware.grip.reconcile.check import objects
    have = Counter(r.gauge(m) for n, m in objects(r.GRIP / "equalizer/plates/links.3mf") if n.startswith("link_hand"))
    assert set(r.short(have, r.wanted(CHOICE)["splitter_tongues"]).values()) == {3}


@pytest.mark.parametrize("change", [{"assist_mm": 1.5}, {"copies_of_each": 0}, {"copies_of_each": 2.5}, {"spread": {"index": 3.0}}, {"spread": {"thumb": 3.1}}])
def test_bad_choice_is_refused(change):
    with pytest.raises(ValueError):
        r.validate(with_(**change))


def test_widths_agree_with_the_source_folders():
    assert (r.splitter("assist", 160)[0], r.splitter("main", 160)[0]) == (2.4, 1.8)      # ../equalizer/README.md
    assert (r.splitter("assist", 220)[0], r.splitter("main", 220)[0]) == (1.6, 1.0)
    assert r.splitter("assist", 280)[0] is None                                          # above about 260 MPa nothing fits
    assert {f: r.spread(f, 220)[0] for f in r.FINGERS} == CHOICE["spread"]


def test_pick_recovers_the_lot_strength():
    for width, inside in ((1.8, r.eq.CLEVIS), (3.1, r.FORK)):
        g = r.newton(width, 205, inside) / r.G
        mpa, cv = r.lead(width, [g * 0.97, g, g * 1.03], inside)
        assert mpa == pytest.approx(205) and cv == pytest.approx(0.03)
    assert r.lead(1.8, [900], r.eq.CLEVIS)[1] is None
    with pytest.raises(ValueError):
        r.lead(1.8, [900, 0], r.eq.CLEVIS)


def test_pick_fails_a_scattered_lot(capsys):
    g = r.newton(1.6, 220, r.eq.CLEVIS) / r.G
    assert r.pick(1.6, [g * 0.98, g, g * 1.02], r.eq.CLEVIS)
    assert not r.pick(1.6, [g * 0.9, g, g * 1.1], r.eq.CLEVIS)
    assert "YOURS IS LARGER" in capsys.readouterr().out
