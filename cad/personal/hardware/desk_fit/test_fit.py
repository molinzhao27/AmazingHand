"""Planted faults: the checks in fit.py must see them. From cad/personal: python -m pytest -q hardware/desk_fit/test_fit.py   (about 15 s)"""

import json
from functools import cache

import pytest

from hardware.desk_fit import fit as F
from hardware.desk_fit import parts as Q


@cache
def pair():
    """One real coupler and one real spring module on the index spread lane."""
    c = "index_side"
    at = {"coupler": (F.LANES[c], F.P.y_release, F.TOP), "spring": (F.LANES[c], F.P.y_spring, F.P.z)}
    return {(f"{u}_{c}", n): Q.solid(m).translate(at[u]) for job in (Q.coupler, Q.spring) for (u, n), m in job(0).items()}


def moved(unit, step):
    return {k: m.translate(step) if k[0].startswith(unit) else m for k, m in pair().items()}


def test_modules_clear_where_they_stand():
    assert F.static_pairs(pair(), {}, {})["ok"]


@pytest.mark.parametrize("unit,step", [("coupler", (0, -10.5, 0)), ("spring", (0, 10.5, 0))])
def test_overlap_is_seen(unit, step):
    assert not F.static_pairs(moved(unit, step), {}, {})["ok"]


@pytest.mark.parametrize("step", [(1.0, 0, 0), (0, 0, 1.0)])
def test_line_off_axis_is_seen(step):
    """A module 1 mm off the common axis must touch the bare line."""
    line = F.bare_lines("index_side", 5.0, 1.5)
    still = {k: m for k, m in pair().items() if not (F.moving(k[1]) if k[0].startswith("coupler") else F.slides(k[1]))}
    assert min(F.nearest(q, still, 5.0)[0] for q in line) > 0.1
    off = {k: m.translate(step) if k[0].startswith("spring") else m for k, m in still.items()}
    assert min(F.nearest(q, off, 5.0)[0] for q in line) < 0.1


def test_blocked_tool_is_seen():
    x, y = F.LANES["index_side"], F.P.y_release + 60
    assert F.blocked(Q.rod((x + 8, y, 60), (x + 8, y, 120), 5), pair())
    assert not F.blocked(Q.rod((x + 20, y, 60), (x + 20, y, 120), 5), pair())


def test_report_is_current():
    r = json.loads((F.HERE / "report.json").read_text())
    now = json.loads(json.dumps({**F.axes({}), "nuts": F.lid_nuts({(f"coupler_{F.P.keys[0]}", k[1]): m for k, m in pair().items() if k[0].startswith("coupler")})}))
    assert r["all_ok"] and all(r["axes"][k] == now[k] for k in r["axes"]) and r["lid_nuts"] == now["nuts"]


def test_seat_too_short_for_refitting():
    c = f"coupler_{F.P.keys[0]}"
    group = {(c, k[1]): m for k, m in pair().items() if k[0].startswith("coupler")}
    # An almost missing spacer would let the nut fall too far.
    group[(c,"seat_0")] = group[(c,"seat_0")].translate((0,0,-F.TOP)).scale((1,1,0.1)).translate((0,0,F.TOP))
    assert not F.lid_nuts(group)["ok"]
