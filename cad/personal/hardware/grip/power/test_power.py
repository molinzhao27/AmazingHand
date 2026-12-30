"""Run: python -m pytest -q test_power.py"""

import csv
import io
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
        assert fed == set(p.bank(bank))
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
        if " SIG " in b:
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
