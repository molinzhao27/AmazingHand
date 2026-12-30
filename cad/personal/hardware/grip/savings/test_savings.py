"""Checks that the swaps fit the drawn wiring and the economy format. Run: python -m pytest -q"""
import csv
import subprocess
import sys
from collections import defaultdict
from pathlib import Path

import savings

HERE = Path(__file__).parent


def test_totals_current():
    subprocess.run([sys.executable, HERE / "savings.py", "--check"], check=True, timeout=30, capture_output=True)


def test_rows_match_economy_format():
    old = savings.merge("")
    for r in savings.read(HERE / "deltas.csv"):
        assert r["id"] in old or r["set"] == "gap", r["id"]
        assert r["link"].startswith("https://") and float(r["low_usd"]) <= float(r["high_usd"])
        if r["id"] in old:
            assert (r["stage"], r["status"]) == (old[r["id"]]["stage"], old[r["id"]]["status"])


def test_all_motors_and_protection_kept():
    rows = savings.merge("base,stop,glove,pico")
    assert [int(rows[i]["packs"]) for i in ("M1", "M2", "P5", "P10", "P11")] == [4, 6, 2, 7, 10]


def test_wire_packs_cover_drawn_lengths():
    need = defaultdict(float)
    with open(HERE.parent / "power" / "wires.csv", newline="") as f:
        for r in csv.DictReader(f):
            if r["length_mm"]:
                colour = {"red bus": "red", "yellow": "blue"}.get(r["colour"], r["colour"])
                need[colour] += float(r["length_mm"]) / 1000 * (2 if r["awg"] == "18" else 1)
    print(dict(need))
    assert all(v * 1.5 < 12.19 for v in need.values())     # 40 ft each, half as much again for waste
    assert 2 * 0.518 > 0.823                               # two 20 AWG against one 18 AWG, mm2


def test_relay_pulls_in():
    """12 V less 3 % (the Mean Well figure, assumed here), seal-in diode and transistor drops, against 70 % of 12 V."""
    assert 12 * 0.97 - 0.9 - 0.3 > 1.2 * 0.7 * 12
