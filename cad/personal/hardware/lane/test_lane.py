"""Synthetic reports and independent checks, no drive access."""

import csv
from hashlib import sha256
import json
import pytest

from hardware.lane import readings as L


def sample():
    with (L.HERE / "blank.csv").open(newline="") as f:
        rows = list(csv.DictReader(f))
    for row in rows:
        mm = "27.8" if row["channel"] == "index_flex" else "29.8"
        row.update(
            rest_pull_n="2.7",
            rest_ease_n="2",
            peak_n="7.8",
            full_mm=mm,
            released_mm=".12",
        )
    return rows


def test_geometry_and_ports():
    from hardware.lane import riser

    info = json.loads((L.HERE / "fixture.json").read_text())
    riser.check_drawing()
    assert (
        info["stl_sha256"]
        == sha256((L.HERE / "stl/lane_riser.stl").read_bytes()).hexdigest()
    )
    assert len(info["channels"]) == 2
    for k, r in info["channels"].items():
        assert r["min_line_air_mm"] >= 0.19 and r["parts"] == 20
        assert r["at_mm"] == [riser.X[k], riser.P.y1, riser.P.z]


def test_budget_and_blank():
    with (L.HERE / "blank.csv").open(newline="") as f:
        assert not L.evaluate(csv.DictReader(f))
    screen = L.screen()
    assert (
        screen["middle_flex"]["max_uniform_mu_full_wrap"]
        < 0.12
        < screen["index_flex"]["max_uniform_mu_full_wrap"]
    )
    assert screen["middle_flex"]["full_wrap_pull_N"] > 9.6
    readings = L.evaluate(sample())
    assert all(
        not r["investigate"] for modes in readings.values() for r in modes.values()
    )


@pytest.mark.parametrize(
    "key,bad",
    [
        ("rest_pull_n", ""),
        ("channel", "bad"),
        ("peak_n", "NaN"),
        ("cycle", "8"),
        ("peak_n", "2.1"),
    ],
)
def test_bad_input(key, bad):
    rows = sample()
    rows[3][key] = bad
    with pytest.raises(ValueError):
        L.evaluate(rows)


def test_short_and_duplicate():
    rows = sample()
    assert L.evaluate(rows[1:])["index_flex"]["bare"]["investigate"] == [
        "Partial series"
    ]
    with pytest.raises(ValueError):
        L.evaluate(rows + rows[:1])


def test_stop_and_drift():
    rows = sample()
    rows[-1].update(released_mm="-1", peak_n="8", rest_ease_n="0.1", full_mm="32.2")
    faults = L.evaluate(rows)["middle_flex"]["covered"]["investigate"]
    assert len(faults) == 6
