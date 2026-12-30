"""Run: python -m pytest -q test_power.py"""

import csv
import io
import math
import re
import xml.etree.ElementTree as ET

import power as p

R = p.calculate()
WIRES = [(a, b) for a, b, *_ in p.wires()]


def test_all_design_checks_pass():
    assert not [k for k, ok in R["checks"].items() if not ok]


def test_known_gaps_stay_listed():
    """If one of these starts passing, the README needs rewriting."""
    assert not [k for k, ok in R["unmet"].items() if ok]


def test_committed_files_are_current():
    for name, body in p.outputs()[1].items():
        assert (p.HERE / name).read_text(encoding="utf-8") == body, name


def reach(start, cut=()):
    """Everything joined by wire to a node. Parts in `cut` are not crossed."""
    seen, todo = set(), [start]
    while todo:
        n = todo.pop()
        if n in seen:
            continue
        seen.add(n)
        if n in cut:
            continue
        todo += [b for a, b in WIRES if a == n] + [a for a, b in WIRES if b == n]
    return seen


FUSES = {d["fuse"] for d in p.CH.values()}


def test_each_servo_is_fed_by_one_fuse_from_its_own_bank():
    for bank in "AB":
        seen = reach(f"BANK {bank} bus")
        fed = {n.split()[-1] for n in seen if " V+ " in n}
        assert {c for c in fed if c in p.CH} == set(p.bank(bank))
        assert f"BANK {'B' if bank == 'A' else 'A'} bus" not in seen
        unfused = reach(f"BANK {bank} bus", FUSES)
        assert not [n for n in unfused if " V+ " in n]


def test_motor_power_only_through_the_relay_and_input_fuse():
    beyond = reach("J0 centre", {"F0"})
    assert "K1 contact in" not in beyond
    assert not {"U1 in +", "U2 in +"} & reach(
        "F0", {"K1 coil +", "D1 anode", "D1 cathode"}
    )


def test_returns_are_complete_and_never_switched():
    gnd = reach("GND bus")
    assert {n.split()[-1] for n in gnd if " GND " in n and n.startswith("P")} == set(
        p.CH
    )
    assert {"U1 out -", "U2 out -", "A1 GND"} <= gnd
    assert not [n for n in gnd if n.startswith(("K1", "S1", "S2", "F"))]


def test_controller_is_not_powered_from_the_rails():
    assert not [n for w in WIRES for n in w if n.startswith(("A1 5V", "A1 3V3"))]


def test_pins_table_matches_the_wire_list():
    rows = {r["signal"]: r for r in csv.DictReader(io.StringIO(p.pins_csv()))}
    for a, b in WIRES:
        if " SIG " in b and b.startswith("P"):
            ch = b.split()[-1]
            assert a == f"A1 GPIO{rows[ch]['gpio']} via 470" and b.startswith(
                rows[ch]["plug"] + " "
            )


def test_hold_current_follows_allowance_and_force():
    assert p.hold_a("index_flex", 5.3) > p.hold_a("index_flex", 5.3, factor=1.0)
    assert p.hold_a("index_flex", 5.3, force=9.6) > p.hold_a(
        "index_flex", 5.3, force=8.0
    )
    assert p.hold_a("thumb_flex", 5.3, force=1e4) <= p.stall_a("MG90S", 5.3) + 0.011


def test_hand_calculation():
    """9.6 N on 14.15 mm is 1.385 kgf cm. Stall 2.5 A at 6 V is 2.223 A at 5.335 V."""
    assert abs(p.torque_kgcm("index_flex") - 9.6 * 1.415 / 9.80665) < 1e-9
    assert abs(p.stall_a("MG996R", 5.335) - 2.2229) < 1e-3
    share = 1.3852 / (9 + 2 * (5.335 - 4.8) / 1.2)
    assert abs(p.hold_a("index_flex", 5.335) - (0.01 + 2 * share * 2.2229)) < 1e-3


def test_relay_never_closes_by_itself():
    for plug in (0, 1):
        for stop in (0, 1):
            for permit in (0, 1):
                assert not p.relay_step(False, plug, 0, stop, permit)


def test_drawing_is_valid_and_names_every_channel():
    text = " ".join(ET.fromstring(p.svg()).itertext())
    for c, d in p.CH.items():
        assert c in text and f"GPIO{d['gpio']}" in text


def test_routes_match_the_rack_source():
    """Cradle depth, tie holes and reserved space are copied numbers. Compare them with rack.py itself."""
    import re

    src = (p.HERE.parent / "rack/rack.py").read_text(encoding="utf-8")
    rear = re.search(r'REAR = \{"large": (\S+), "small": (\S+)\}', src)
    assert [float(v) for v in rear.groups()] == [p.W["cradle_rear_mm"][m] for m in ("MG996R", "MG90S")]
    assert {q["channel"]: q["servo"] for q in p.L.RACK["lanes"]} == {c: p.kind(c) for c in p.CH}
    assert {q["channel"]: q["lane"] for q in p.L.RACK["lanes"]} == {c: d["lane"] for c, d in p.CH.items()}
    for q in p.L.RACK["lanes"]:
        s = p.SERVO[q["servo"]]
        assert s["drum_mm"] == q["drum_radius_mm"]


def test_lane_1_route_by_hand():
    """Case wrap 38.6, back to the tie row 7.9, across 143.4, loop 65.4 + 30, fixed run 43.5 + 9 + 25."""
    assert abs(p.L.route("thumb_side")["need"] - (38.6 + 7.9 + 143.4 + 65.44 + 30 + 77.5)) < 0.1


def test_every_lead_reaches_and_no_joint_moves():
    for c in p.CH:
        r = p.L.route(c)
        for lead in range(195, 361, 5):
            t = p.L.tail(c, lead)
            assert lead + t >= r["need"]
            assert t == 0 or t >= r["fixed"] + r["loop"] + 15


def test_a_moved_part_is_caught(monkeypatch):
    monkeypatch.setitem(p.L.B["parts"]["K1"], "box", [40, 2, 29, 13.5])
    assert not p.L.checks()["board parts and screw heads do not overlap"]
    monkeypatch.setitem(p.L.W["base_ties"], "controls", [112.0, -196.0])
    assert not p.L.checks()["ties and panel screws can be reached between the blocks"]


def test_12_v_wiring_loss_is_counted():
    a = p.brick(5.0)["input_a"]
    v = 12 * 0.97 - (a - 12 / 275) * p.feed_ohm()
    assert abs((a - 12 / 275) * v - 5 * 5.5 * 1.03 / 0.85) < 1e-6


def test_readme_quotes_the_current_numbers():
    text = (p.HERE / "README.md").read_text(encoding="utf-8")
    cost = R["cost_usd"]
    want = [f"${a:.2f}–{b:.2f}" for a, b in (cost["this_list"], cost["core_hand"])]
    want += [f"{b['hold_a']:.1f} A" for b in R["banks"].values()]
    want += [f"{min(v['start_v'] for v in R['channels'].values()):.2f} V"]
    want += [f"{R['brick'][k]['input_a']:.1f} A" for k in ("all ten holding", "holding, one large start", "holding, two large start")]
    want += [f"| {r['plug'][1:]} | {r['need_mm']} | {r['tail_mm'] or 'none'} |" for r in p.L.leads()]
    assert not [w for w in want if w not in text]
    d = R["empty_bank_discharge"]
    want += [f"{d['nominal_s']:.1f} s", f"{d['worst_s']:.1f} s", f"{d['allowed_s']:.1f} s", f"{R['bleeder']['bank_static_ma']:.1f} mA", f"The {len(R['checks'])} checks"]
    assert not [w for w in want if w not in text]


PARTS = {r["ref"]: r for r in csv.DictReader(io.StringIO(p.components_csv()))}


def test_coil_diode_blocks_in_normal_use():
    assert ("D2 cathode (band)", "K1 coil +") in WIRES and ("D2 anode", "K1 coil -") in WIRES
    assert (PARTS["D2"]["end_1"], PARTS["D2"]["end_2"]) == ("K1 coil -", "K1 coil +")
    assert "Band at K1 coil +" in PARTS["D2"]["orientation"] and "Band at K1 coil +" in PARTS["D1"]["orientation"]


def test_q1_has_a_return_without_the_regulators():
    seen, todo = set(), ["Q1 emitter"]
    while todo:
        n = todo.pop()
        if n in seen or n.startswith(("U1", "U2")):
            continue
        seen.add(n)
        todo += [b for a, b in WIRES if a == n] + [a for a, b in WIRES if b == n]
    assert {"J0 sleeve", "GND bus", "A1 GND"} <= seen


def test_each_bank_has_its_own_bleeder_ahead_of_the_fuses():
    for bank, r in p.BLEED.items():
        assert f"{r} bleeder 1k end 1" in reach(f"BANK {bank} bus", FUSES)
        assert f"{r} bleeder 1k end 2" in reach("GND bus")
    assert "GND bus" not in reach("BANK A bus") | reach("BANK B bus")


def test_empty_bank_discharge_by_hand():
    """1010 ohm beside 43k is 986.8. With 1200 uF, from 6.26 to 0.74 V."""
    d = R["empty_bank_discharge"]
    assert abs(d["worst_s"] - 986.8 * 1.2e-3 * math.log(6.26 / 0.74)) < 1e-3
    assert abs(d["divider_alone_nominal_s"] - 43 * math.log(5.5)) < 1e-6


def test_discharge_limits_are_the_firmware_ones():
    src = (p.HERE.parent / "control/firmware/main/controller.h").read_text(encoding="utf-8")
    ms = {k: int(v) for k, v in re.findall(r"\b([A-Z_]+_M[VS]) = (\d+)", src)}
    b = p.D["bleeder"]
    assert [ms[k] for k in ("RAIL_OFF_MV", "OFF_CONFIRM_MS", "OFF_LIMIT_MS")] == [round(1000 * b[k]) for k in ("firmware_off_v", "firmware_off_confirm_s", "firmware_off_limit_s")]


def test_bleeders_and_dividers_are_in_the_power_budget():
    bank = sum(R["channels"][c]["hold_a"] for c in p.bank("A"))
    assert abs(R["banks"]["A"]["hold_a"] - bank - 5.665 * (1 / 990 + 1 / 43000)) < 1e-9
    both = sum(v["hold_a"] for v in R["channels"].values()) + 2 * p.static_a()
    assert abs(R["brick"]["all ten holding"]["rail_a"] - both) < 1e-9


def test_resistor_kit_covers_every_fitted_part():
    with (p.HERE / "bom.csv").open(encoding="utf-8", newline="") as f:
        item = next(r["item"] for r in csv.DictReader(f) if r["ref"] == "R")
    kit = {v: int(n) for v, n in re.findall(r"(\d+k?) x(\d+)", item)}
    fitted = {}
    for r in PARTS.values():
        v = r["value"].split()[0]
        if r["ref"].startswith("R"):
            fitted[v] = fitted.get(v, 0) + 1
    assert fitted == {"470": 10, "10k": 13, "33k": 2, "1k": 3}
    assert {v: kit[v] - n for v, n in fitted.items()} == {"470": 0, "10k": 0, "33k": 0, "1k": 2}


def test_sense_and_signal_resistors_are_the_right_way_round():
    for b, g in (("A", 34), ("B", 35)):
        assert (PARTS[f"RT{b}"]["value"], PARTS[f"RT{b}"]["end_1"], PARTS[f"RT{b}"]["end_2"]) == ("33k", f"BANK {b} bus", f"A1 GPIO{g}")
        assert (PARTS[f"RG{b}"]["value"], PARTS[f"RG{b}"]["end_1"], PARTS[f"RG{b}"]["end_2"]) == ("10k", f"A1 GPIO{g}", "GND bus")
    for c, d in p.CH.items():
        assert PARTS[f"RS{d['lane']}"]["end_2"] == PARTS[f"RP{d['lane']}"]["end_1"] == f"P{d['lane']} SIG {c}"


def test_this_relay_gets_no_g2rl_pin_numbers():
    assert p.D["relay"]["pins"] is None
    assert not [n for w in WIRES for n in w if n.startswith("K1 pin")]
    assert "1 is +" not in p.svg()
