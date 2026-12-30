"""python -m pytest test_rail.py    synthetic readings only"""

import csv
import sys

import calibrate
import pytest
import rail

sys.path.insert(0, str(rail.HERE.parent / "stiffness"))


def readings(factor=1.3, old=None, clamp=0.4, creep=1.08, paper=230.0, reset=0.0):
    rows = []
    for r in csv.DictReader(open(rail.HERE / "readings_template.csv")):
        kind = r["coupon"].split("_")[0]
        n = float(r["load_g"]) * rail.G
        f = (old or factor) if kind == "old" else factor
        d = n * f * calibrate.predicted(kind, paper) * (creep if float(r["minutes"]) > 5 else 1)
        d += reset if n == 0 and rows and rows[-1]["load_g"] != "0" and rows[-1]["coupon"] == r["coupon"] else 0
        a = 6 + clamp * n                # a soft clamp moves both skewers
        rows.append(r | {"a_mm": a, "b_mm": 9 + clamp * n + d})
    return rows


@pytest.mark.parametrize("paper", [230.0, 215.0])
def test_recovers_factor_whatever_the_clamp_does(paper):
    out, bad = calibrate.analyse(readings(paper=paper), paper)
    assert not bad
    assert out["deflection_factor"] == 1.3 and out["ten_minute_creep_factor"] == 1.08
    assert out["modulus_for_screen_py_GPa"] == round(1.44 / 1.3, 2)
    assert out["index_tip_mm_per_N"]["plan_with"] > out["index_tip_mm_per_N"]["corrected"] == round(1.608 * 1.3, 2)


def test_stiffer_plastic_never_shrinks_the_planning_number():
    out, _ = calibrate.analyse(readings(0.7, creep=1.0))
    assert out["index_tip_mm_per_N"]["plan_with"] == 1.61


def test_problems_are_reported():
    assert any("wall and infill" in b for b in calibrate.analyse(readings(old=1.7))[1])
    assert any("come back" in b for b in calibrate.analyse(readings(reset=2.0))[1])
    assert any("implausible" in b for b in calibrate.analyse(readings(9.8))[1])
    rows = readings()
    assert calibrate.analyse([r for r in rows if r["coupon"] != "deep_2"])[1][-1] == "needs both deep coupons"
    assert any("turn it over" in b for b in calibrate.analyse([r for r in rows if r["face"] == "1"])[1])


def test_section_matches_the_palm_beam_model_and_loads_stay_mild():
    import network

    for kind, (w, d) in rail.RAILS.items():
        assert rail.section(w, d) == pytest.approx(network.octagon(w, d, rail.WALL, rail.CORE)[2], rel=0.01)
        assert max(rail.LOADS_G[kind]) * rail.G * rail.GAUGE * d / 2 / rail.section(w, d) < 3.5   # MPa
