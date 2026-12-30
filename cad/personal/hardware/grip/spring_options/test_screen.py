"""timeout 60 python -m pytest -q test_screen.py"""

import json

import pytest
import screen as s


def test_baseline_is_the_travel_file():
    saved = json.loads((s.HERE.parent / "short_lanes/travel.json").read_text())["rows"]
    assert s.spreads(0.473) == [q for q in saved if not q["line"].startswith("thumb")]
    lee = s.screen(*s.CATALOG["Lee LC 026E 12 M (now)"], tol=0.1)
    assert not lee["failed"] and lee["ring_mm"] == pytest.approx(2.0, abs=0.05)
    assert (lee["force_stop_N"], lee["force_stop_stiffest_N"]) == (10.21, 10.94)  # as in short_lanes/parts.json


def test_formula_agrees_with_published_rates():
    for coils, material, rate in ((8.81, "spring steel", 0.473), (8.97, "stainless", 0.385), (8.38, "spring steel", 0.49)):
        assert s.coil_rate(0.66, 9.14, coils, material) == pytest.approx(rate, rel=0.05)


def test_hang_readings_recover_the_spring():
    k, free, ring = 0.55, 35.0, 3.0
    hold = k * (free - (s.ROOM - ring)) / s.GRAM
    r = s.measured(hold, hold + 5 * k / s.GRAM, ring, 9.0, 0.7, 8.5)
    assert r["rate"] == k and r["ring_mm"] == ring and not r["failed"]


@pytest.mark.parametrize("hold,at5,why", [(715, 900, "1 mm travel left, 150"), (715, 1110, "under 12 N"), (600, 900, "change the rings by")])
def test_bad_springs_fail(hold, at5, why):
    assert any(why in f for f in s.measured(hold, at5, 3.0, 9.0, 0.7, 8.5)["failed"])
