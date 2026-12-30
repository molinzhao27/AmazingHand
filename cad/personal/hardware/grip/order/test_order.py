"""Every line item and price scenario in the offline list is traceable."""

import json
from urllib.parse import urlparse

from hardware.grip.order.build import (
    HERE,
    catalog,
    estimate,
    hardware_counts,
    render_md,
    read,
    money,
    TRIAL_SPRING,
)


def test_totals_and_outputs():
    items = catalog()
    summary = estimate(items)
    assert summary == json.loads((HERE / "totals.json").read_text())
    assert render_md(items, summary) == (HERE / "README.md").read_text()
    csv_rows = read("order/parts.csv")
    assert len(items) == len(csv_rows) == len({r["id"] for r in items})
    for item, row in zip(items, csv_rows, strict=True):
        for k in ("id", "amazon", "source", "item", "need", "note"):
            assert item[k] == row[k]
        for col in ("low", "high"):
            assert money(row[col + "_usd"]) == item[col]
        assert 0 <= item["low"] <= item["high"]
        assert urlparse(item["amazon"]).hostname == "www.amazon.com"
        assert ("/dp/" in item["amazon"]) == (item["match"] == "listing")
    page = (HERE / "shopping.html").read_text()
    data = json.loads(
        page.split('id="supply" type="application/json">')[1].split("</script>")[0]
    )
    assert data["rows"] == items and data["reuse"] == summary["spare_ids"]
    assert data["spring"] == TRIAL_SPRING
    assert "$200" not in page


def test_physical_counts():
    counts = hardware_counts()
    assert {r["fastener"]: int(r["count"]) for r in read("order/fasteners.csv")} == {
        k: v["count"] for k, v in counts.items()
    }
    assert [
        counts[k]["count"] for k in ("M3 nut", "M3 washer", "M2 nut", "M2 washer")
    ] == [100, 94, 22, 12]
    assert [counts[f"M3x{size}"]["count"] for size in (8, 10, 12, 16, 20, 25, 30)] == [
        36,
        24,
        18,
        30,
        32,
        4,
        20,
    ]
    assert [counts[f"M2x{size}"]["count"] for size in (6, 8, 10, 12, 16)] == [
        20,
        12,
        28,
        4,
        2,
    ]
    assert counts["M2x8 button"]["count"] == 1 and counts["M2x5 cup"]["count"] == 10
    assert counts["M3x30"]["parts"] == {"rack": 20}
    assert counts["4x30 wood"]["count"] == 28


def test_no_disappearing_motors_or_double_charged_power():
    items = catalog()
    totals = estimate(items)
    power = read("power_value/basket.csv")
    assert next(p for p in items if p["id"] == "E-K1")["item"].startswith(
        "Omron G2RL-1A-E"
    )
    assert {p["ref"] for p in power} == {
        p["ref"] for p in read("power/bom.csv") if p["ref"] != "PANEL"
    }
    assert totals["by_section"]["Electronics"] == [
        sum(money(r[k + "_usd"]) for r in power) for k in ("low", "high")
    ]
    motors = [r for r in items if r["group"] == "Ten motors"]
    assert {r["id"] for r in motors} == {"M1", "M2"} and sum(
        int(x["need"].split()[0]) for x in motors
    ) == 10
    assert not any(r["id"] in totals["spare_ids"] for r in motors)
    assert totals["by_section"]["Ten motors"] == [3550, 5018]
    springs = next(p for p in items if p["id"] == "D6")
    for i, k in enumerate(("low", "high")):
        assert (
            totals["elastic_spreads"][i] == totals["bench_and_drives"][i] - springs[k]
        )
        assert totals["reuse_elastic_spreads"][i] == totals["reuse"][i] - springs[k]
        assert (
            totals["trial_springs"][i]
            == totals["bench_and_drives"][i] - springs[k] + TRIAL_SPRING
        )
        assert totals["reuse"][i] == totals["bench_and_drives"][i] - sum(
            r[k] for r in items if r["id"] in totals["spare_ids"]
        )
        assert (
            totals["coupon"][i]
            < totals["index"][i]
            < totals["hand_only"][i]
            < totals["bench_and_drives"][i]
        )
