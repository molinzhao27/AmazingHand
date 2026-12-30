"""Synthetic coupon inputs only. No bench data."""

import csv
import pytest
from hardware.elastic import qualification as q

TARGETS = q.reference(q.ROOT)


def specimen_rows(fraction=1.01):
    rows = []
    for name, s in TARGETS.items():

        def read(phase, f):
            force = fraction * s["max_fist_N"] * f
            gap = 100 * (1 + force / s["target_slope_N"])
            return dict(
                specimen=name,
                layers=str(s["layers"]),
                width_mm=str(s["width_mm"]),
                dir=phase,
                mass_g=str(force / q.G),
                gap_mm=str(gap),
            )

        rows.extend(
            [
                read("zero", 0),
                *(read("load", i / 5) for i in range(1, 6)),
                *(read("unload", i / 5) for i in range(5, 0, -1)),
                read("released", 0),
            ]
        )
    return rows


def test_synthetic_coupon():
    got = q.evaluate(specimen_rows(), TARGETS)
    assert len(got) == 7 and all(
        r["status"] == "coupon only" and r["median_MPa"] == 62 for r in got.values()
    )


def test_blank_is_not_a_pass():
    with (q.ROOT / "coupon_template.csv").open(newline="") as f:
        empty = q.evaluate(csv.DictReader(f), TARGETS)
    assert all(r["status"] == "untested" for r in empty.values())


def test_below_needed_load():
    result = q.evaluate(specimen_rows(0.95), TARGETS)
    assert all(
        r["status"] == "investigate"
        and "does not cover calculated full-curl force" in r["problems"]
        for r in result.values()
    )


def test_overextension_and_permanent_set():
    rows = specimen_rows()
    rows[5]["gap_mm"] = "143"
    rows[11]["gap_mm"] = "102"
    problem = q.evaluate(rows, TARGETS)[rows[0]["specimen"]]
    assert problem["status"] == "investigate" and len(problem["problems"]) == 3


@pytest.mark.parametrize(
    "index,field,value",
    [
        (3, "gap_mm", ""),
        (1, "mass_g", "nan"),
        (3, "gap_mm", "inf"),
        (4, "dir", "other"),
        (8, "mass_g", "-5"),
        (1, "specimen", "foreign"),
        (2, "gap_mm", "95"),
        (1, "layers", "5"),
    ],
)
def test_malformed(index, field, value):
    rows = specimen_rows()
    rows[index][field] = value
    with pytest.raises(ValueError):
        q.evaluate(rows, TARGETS)


def test_unequal_round_trip():
    rows = specimen_rows()
    rows.pop(7)
    with pytest.raises(ValueError):
        q.evaluate(rows, TARGETS)


def test_duplicate():
    rows = specimen_rows()
    with pytest.raises(ValueError):
        q.evaluate(rows + rows[1:2], TARGETS)
