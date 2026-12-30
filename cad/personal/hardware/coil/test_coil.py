"""python -m pytest -q test_coil.py    # about 30 s"""

import csv
import json
from math import pi

import cadquery as cq
import ezdxf
import numpy as np
import pytest

import coil as c


@pytest.fixture(scope="module")
def solids():
    return c.solids_report()


def test_existing_interfaces_have_not_moved():
    old = json.loads((c.P.HERE / "layout.json").read_text())["lines"]
    for n, x, t in zip(c.P.keys, c.P.x, c.P.target):
        assert old[n]["port_mm"] == pytest.approx([x, c.P.z]) and old[n]["hand_port_mm"] == pytest.approx(list(t))
        assert c.cut_list()[n]["ptfe_mm"] == pytest.approx(old[n]["sheath_mm"], abs=0.06)
    assert (c.P.y1, c.P.y2) == (320.0, 655.0) and c.W.REAR + c.P.y_wrist == c.P.y2


def test_largest_coil_and_stops_overlap_nothing(solids):
    assert solids["coil_od_checked_mm"] == pytest.approx(c.OD + 0.13)
    assert solids["overlaps_mm3"] == {}
    assert set(solids["stand_overlap_by_hand_turn_mm3"].values()) == {0.0}
    assert solids["keeper_in_palm_driver_path_mm3"] == 0


def test_the_overlap_check_can_fail():
    comb = dict(c.B.assemble())["front_comb"]
    assert c.overlap(c.sweep("index_flex", 3.7), comb) > 1
    assert c.overlap(c.sweep("index_flex", 3.3), comb) < 1e-3


def test_no_coil_enters_a_clamp():
    cap, lid = c.W.cap().BoundingBox(), c.P.y1
    assert c.Y_COIL[1] - c.P.y_wrist < c.W.REAR < cap.ymin
    assert c.Y_COIL[0] > lid


def test_push_lands_on_the_housings_not_on_the_cap(solids):
    assert solids["keeper_on_adapter_mm2"] > 20 and solids["keeper_touches_cap_mm2"] == 0
    assert solids["washer_on_release_mm2"] > 0.7 * solids["washer_full_mm2"]


def test_keeper_solid_and_drawing_agree():
    s = cq.importers.importStep(str(c.HERE / "step/keeper.step")).solids().vals()
    assert len(s) == 1 and s[0].isValid()
    b = s[0].BoundingBox()
    assert (b.xlen, b.ylen, b.zlen) == pytest.approx((7.7, 18.4, 0.8), abs=1e-4)
    d = ezdxf.readfile(c.HERE / "dxf/keeper.dxf")
    assert d.units == ezdxf.units.MM
    holes = sorted((e.dxf.center.y, 2 * e.dxf.radius) for e in d.modelspace().query("CIRCLE"))
    assert [h[0] for h in holes] == pytest.approx([-7.2, -3.6, 0, 3.6, 7.2], abs=1e-6) and all(h[1] == pytest.approx(2.2) for h in holes)
    area = (7.7 * 18.4) - (4 - pi) * c.KEEP_R**2 - 5 * pi * 1.1**2
    assert s[0].Volume() == pytest.approx(area * 0.8, rel=1e-6)


@pytest.mark.parametrize("name", ["keeper", "c_shim"])
def test_dxf_outline_is_closed(name):
    ends = []
    for e in ezdxf.readfile(c.HERE / f"dxf/{name}.dxf").modelspace():
        assert e.dxftype() in ("LINE", "ARC", "CIRCLE")
        if e.dxftype() != "CIRCLE":
            a, b = (e.dxf.start, e.dxf.end) if e.dxftype() == "LINE" else (e.start_point, e.end_point)
            ends += [a, b]
    for i, p in enumerate(ends):
        assert sum((p - q).magnitude < 1e-4 for j, q in enumerate(ends) if j != i) == 1


def test_step_files_hold_the_parts_that_were_checked():
    s = cq.importers.importStep(str(c.HERE / "step/coil_option.step")).solids().vals()
    assert len(s) == 2 + 10 + 10 and all(p.isValid() for p in s)
    assert max(p.BoundingBox().ymax for p in s) == pytest.approx(c.P.y2, abs=1e-3)
    assert min(p.BoundingBox().ymin for p in s) == pytest.approx(c.P.y1, abs=1e-3)


def test_bend_allowance_against_stacked_rings():
    # Rings on a quarter circle that touch on its inside: count them, compare with their straight stack.
    R, turn = 80.0, pi / 2
    each = 2 * np.arcsin(c.WIRE / 2 / (R - c.CREST))
    assert R * turn - turn / each * c.WIRE == pytest.approx(c.CREST * turn, abs=0.01)


def test_cut_list_file_is_current_and_shims_reach():
    rows = list(csv.DictReader((c.HERE / "cut_list.csv").open()))
    now = c.cut_list()
    assert [r["channel"] for r in rows] == c.P.keys
    for r in rows:
        v = now[r["channel"]]
        assert float(r["coil_first_cut_mm"]) == v["coil_first_cut_mm"] and v["coil_first_cut_mm"] < c.STOCK
        assert 0 <= v["expected_shim_mm"] < c.WIRE + 0.01
        assert float(r["coil_expected_mm"]) + v["expected_shim_mm"] + v["bend_allowance_mm"] == pytest.approx(v["space_on_axis_mm"], abs=0.11)
    assert sum(t * n for t, n in c.SHIMS.items()) >= c.WIRE


def test_seating_balances_and_spares_the_cap_when_the_push_is_inside():
    assert c.seat([10] * 5, -1.36)["on_cap_N"] == 0
    r = c.seat([10] * 5, 1.36)
    # Turning about the split line: the cap's push cannot exceed the moment over the shortest arm it can have.
    assert 50 * 1.36 / 5.5 <= r["on_cap_N"] <= 50 * 1.36 / 3
    assert c.seat([10] * 5, 1.36, cell=0.1)["on_cap_N"] == pytest.approx(r["on_cap_N"], rel=0.05)
    soft = c.seat([10] * 5, 1.36, bed=150)
    assert soft["worst_axis_movement_mm"] < 0.1


def test_seating_limits():
    for name, r in c.seat_cases().items():
        assert r["worst_axis_movement_mm"] < 0.05, name
        assert r["strip_bending_MPa"] < 205 / 1.5, name  # annealed 304 yields at about 205 MPa
        assert r["peak_PETG_MPa"] < 20, name


def test_hole_choice_and_clearances():
    ok = {r["hole_mm"]: r["last_turn_stays_on_metal"] for r in c.hole_rows()}
    assert ok[2.2] and not ok[2.3]
    d = c.closest()
    assert d["gap_two_largest_coils_mm"] > 0.15
    assert all(r["play_largest_coil_mm"] > 0 and r["thinnest_web_mm"] > 1 for r in d["combs"])


def test_coil_costs_less_driver_room_than_five_millimetres():
    for r in c.tool_room().values():
        if r["tube_mm"] is not None:
            assert r["largest_coil_mm"] > r["tube_mm"] - 5
