"""Break the design on purpose and see that the checks notice."""
import copy

import pytest

import circuit
import sim

PARTS = circuit.build()


def failures(parts):
    return [k for k, ok in circuit.connection_checks(parts).items() if not ok]


def test_clean_netlist_passes():
    assert not failures(PARTS)


@pytest.mark.parametrize("ref, pin, net", [
    ("J0", "2", "VIN"),            # supply plug pins confused
    ("J3", "MID", "D3"),           # servo V+ on the data contact
    ("U401", "IN", "BUSB"),        # channel on the wrong bank
    ("U702", "OUTB", None),        # one overvoltage alarm not connected
    ("QB2", "G", "OK"),            # bank B enable bypasses RUN
    ("U1", "IN", "VIN_S"),         # logic rail alive with K1 open
    ("S2", "NO", "OK"),            # START wired straight to the OK line
    ("K1", "NO", "VIN_S"),         # relay bypassed
    ("F6", "2", "P5"),             # two servos on one fuse
    ("D1", "A", "VIN_F"),          # relay coil not cut by STOP
])
def test_wiring_mistake_is_caught(ref, pin, net):
    p = copy.deepcopy(PARTS)
    p[ref]["pins"][pin] = net
    assert failures(p)


@pytest.mark.parametrize("key, value", [("ilm_k", 3.32), ("ilm_k", 1.65), ("clamp_k", [140, 10]), ("clamp_ohm", 4.7), ("ch_ov_k", [178, 10]), ("start_uf", 1)])
def test_wrong_value_is_caught(monkeypatch, key, value):
    monkeypatch.setitem(circuit.V, key, value)
    assert not all(circuit.number_checks(circuit.numbers()).values())


def test_weak_transistor_rating_is_caught():
    p = copy.deepcopy(PARTS)
    p["U102"]["pins"]["VDD"] = "V12_RUN"
    p["U101"]["pins"]["EN"] = "BUSA"
    assert circuit.rating_checks(p, circuit.numbers())[1]


def test_latch_is_what_prevents_the_restart():
    dip = lambda t: 0.0 if 0.9 < t < 1.5 else 12.0
    alone = sim.run(end=2.0, v12=dip, latch=False, press=lambda t: False)
    latched = sim.run(end=2.0, v12=dip)
    assert alone["live"] == 3 and latched["live"] == 0


def test_second_start_works_after_the_fault_is_gone():
    r = sim.run(end=2.6, v12=lambda t: 0.0 if 0.9 < t < 1.1 else 12.0, press=lambda t: 0.1 < t < 0.2 or 2.0 < t < 2.1)
    assert r["live"] == 3 and len(r["on_edges"]) == 2
