"""Run: python -m pytest -q test_value.py"""
import copy

import value as V

R = V.report()
OLD = {r["ref"]: r for r in V.read(V.HERE.parent / "power/bom.csv") if r["ref"] != "PANEL"}


def test_basket_covers_every_priced_row_and_only_changes_what_it_says():
    rows = V.basket()
    assert set(rows) == set(OLD)
    for k, r in rows.items():
        same = [V.cents(r[c]) == V.cents(OLD[k][c]) for c in ("low_usd", "high_usd")]
        assert float(r["low_usd"]) <= float(r["high_usd"])
        assert all(same) if r["change"] == "none" else not all(same), k


def test_order_includes_the_revised_electronics():
    order = V.json.loads((V.HERE.parent / "order/totals.json").read_text())
    assert R["before"] == [10657, 13868]
    assert R["after"] == order["by_section"]["Electronics"] == [10183, 11303]
    assert R["horizontal_build"]["after"] == order["bench_and_drives"]


def test_sum_of_changes_is_the_saving():
    assert [-sum(d[i] for d in R["row_change"].values()) for i in (0, 1)] == R["saved"]
    assert R["after"] == [10183, 11303]


def test_recommended_relay_passes_and_the_cheap_one_does_not():
    assert all(R["relay_gates"]["G2RL-1A-E"].values())
    bad = [k for k, ok in R["relay_gates"]["G5LE-1A4"].items() if not ok]
    assert "fits the drawn board" in bad and "contact rating is no lower than the present 16 A" in bad


def test_direct_adapter_has_no_usable_window_and_costs_more():
    d = R["direct_dc"]
    assert d["lowest_v"] < d["highest_v"] and not d["fits_3_pct_tolerance"] and not d["fits_5_pct_tolerance"]
    assert d["two_5v_adapters_and_cords"] > d["brick_cord_and_regulators"]


def test_the_kit_covers_bank_b():
    need = V.P.calculate()["wire_m"]
    assert "purple" not in need and need["brown"] * 1.1 <= 3.05


def test_wire20_rolls_are_long_enough_and_thick_enough():
    mm2, new = V.P.D["wire"]["mm2"], V.WIRE20["strands"]
    for use, n in V.P.STRANDS.items():
        assert new[use] * mm2["20"] >= n * mm2["22"], use
    # Worst case: as many strands as drawn, both banks on the red roll, all signals and coil wires on the blue one
    need = V.P.calculate()["wire_m"]
    assert max(need["red"] + need["brown"], need["black"], sum(need[c] for c in ("blue", "white", "yellow", "green"))) * 1.5 < 12.19


def test_trial_changes_are_undone():
    before = copy.deepcopy((V.P.D, V.P.L.B, V.P.STRANDS))
    V.with_design(relay="G5LE-1A4", wire=V.WIRE20)
    assert before == (V.P.D, V.P.L.B, V.P.STRANDS)


def test_owned_parts_prices_and_postage():
    rows = V.basket()
    (base, _), sellers = V.total(rows)
    assert V.total(rows, own=["CORD"])[0][0] == base - 179
    assert V.total(rows, prices={"K1": "3.10"})[0][0] == base - 96
    assert V.total(rows, postage=5)[0][0] == base + 500 * len(sellers)


def test_totals_file_is_current():
    assert (V.HERE / "totals.json").read_text() == V.json.dumps(R, indent=1) + "\n"


def test_drawings_match_the_order():
    docs=V.with_design(relay="G2RL-1A-E", files=True)
    assert all((V.HERE/"installed"/p).read_text()==body for p,body in docs.items())
    for p in ("pins.csv","drill.csv","leads.csv"):
        assert docs[p]==(V.HERE.parent/"power"/p).read_text()
    assert "brown" in docs["wires.csv"] and "purple" not in docs["wires.csv"]
    assert "G2RL" in docs["layout.svg"] and "G2RL" in docs["wiring.svg"]
    assert all(V.json.loads(docs["report.json"])["checks"].values())


def test_installed_lists_name_the_g2rl_pins():
    docs = V.with_design(relay="G2RL-1A-E", files=True)
    ends = [(r["start"], r["end"]) for r in V.csv.DictReader(docs["wires.csv"].splitlines())]
    for e in (("K1 contact in", "K1 pins 3 and 6, both"), ("K1 contact out", "K1 pins 4 and 5, both"), ("K1 coil +", "K1 pin 1"), ("K1 coil -", "K1 pin 8"),
              ("D2 cathode (band)", "K1 coil +"), ("D2 anode", "K1 coil -"), ("GND12 bus", "GND bus")):
        assert e in ends, e
    assert "in: 3 and 6" in docs["wiring.svg"] and "1 is +, 8 is -" in docs["wiring.svg"]
    assert "D2 band at 1" in docs["layout.svg"] and "in 3 + 6, out 4 + 5" in docs["layout.svg"]


def test_g2rl_pins_stay_out_of_the_g2r_and_g5le_lists():
    V.with_design(relay="G2RL-1A-E", files=True)
    assert "pins" not in V.RELAYS["G5LE-1A4"] and V.P.D["relay"]["pins"] is None
    for text in (V.P.wires_csv(), (V.HERE.parent / "power/wires.csv").read_text()):
        assert "K1 pin" not in text
