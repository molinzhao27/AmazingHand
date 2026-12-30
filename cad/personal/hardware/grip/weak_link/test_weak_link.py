"""python -m pytest -q test_weak_link.py      invented readings only. None of these are measurements."""

import csv
import json
import subprocess
import sys

import pytest

import links as W
from test_release_check import good

L, S = W.L, W.S


@pytest.fixture(scope="module")
def rep():
    return json.loads((W.HERE / "report.json").read_text())


def card_with(assist, main):
    d, o, c = good()
    for f in L.FINGERS:
        c[f] |= {f"break_assist_{i}_N": str(v) for i, v in enumerate(assist, 1)} | {f"break_main_{i}_N": str(v) for i, v in enumerate(main, 1)}
    return d, o, c


COPPER = ([3.45, 3.5, 3.55, 3.6, 3.5, 3.45, 3.55, 3.5, 3.6, 3.5], [4.6, 4.7, 4.65, 4.75, 4.6, 4.7, 4.65, 4.7, 4.6, 4.75])


def test_report_matches_the_code(rep):
    now = json.loads(json.dumps(W.report()))
    assert now == rep


def test_caps_are_untouched():
    assert L.CAP == {"main": 8.0, "assist": 5.0, "thumb": 8.0} and L.OVER == 1.25 and L.CEILING == 12.0


@pytest.mark.parametrize("uts", W.UTS)
def test_plan_stays_under_every_cap_in_every_corner(uts):
    for n, r in W.plan(W.strand(uts)).items():
        if n in L.THUMB:
            assert r["break_N"][2] <= r["cap_N"] and r["stop_N"] * L.OVER <= r["break_N"][0] and r["stop_N"] <= r["hand_limit_N"]
            continue
        assert r["assist_break_N"][2] <= r["assist_cap_N"] < 5 and r["main_break_N"][2] <= r["main_cap_N"] < 8
        assert L.OVER * L.branch(r["stop_N"], "assist") <= r["assist_break_N"][0]
        assert L.OVER * L.branch(r["stop_N"], "main") <= r["main_break_N"][0]
        assert r["stop_N"] <= r["hand_limit_N"] and not r["reaches_fist"]           # the honest gap


def test_no_link_covers_the_higher_hand_limit(rep):
    for r in rep["why_not_the_full_hand_limit"].values():
        assert r["assist_link_must_hold_N"] > r["assist_cap_N"]
        assert r["highest_stop_with_a_scatter_free_link_N"] < r["hand_limit_N"]


def test_fit_in_the_real_parts(rep):
    g = rep["geometry"]
    e, t = g["equalizer_lane"], g["thumb_tray"]
    assert not e["wire_overlaps"] and not t["overlaps"] and g["jig"]["overlap_mm3"] == 0
    p = g["spread_tray"]
    assert not p["overlaps"] and p["least_gap_mm"] > 0.1
    for case in rep["spread_lanes_if_pulled_by_mistake"].values():
        assert all(q["likely_highest_break_N"] < min(q["cap_N"], p["spring_preload_N"]) for q in case.values())
    assert e["peg_spacing_mm"] == W.PEG_CC and e["halves_apart_mm"] >= 0.35
    assert min(e["least_gap_mm"]["base"], e["least_gap_mm"]["lid"]) > 1 and e["least_gap_mm"]["tendon knot"] > 0
    assert e["free_behind_peg_with_3mm_knot_mm"] < 0.05                              # why the knot rule is tighter here
    assert e["opening_after_break_mm"]["main"][0] > 1 and t["opening_after_break_at_rest_mm"] > 50


def test_both_checks_reject_a_link_over_the_assist_cap():
    """An over-strength loop must fail the assembly and standalone checks."""
    d, o, c = card_with([6.0] * 10, COPPER[1])
    result=S.judge(d,o,c)["index_flex"]
    assert result[0]=="HOLD" and "after tube drag" in str(result[2])
    stop, bad = W.judge("index", c["index"], o)
    assert stop is None and "fewer legs" in str(bad)


def test_copper_card_and_faults():
    _, o, c = card_with(*COPPER)
    for f in L.FINGERS:
        stop, bad = W.judge(f, c[f], o)
        assert not bad and 1.5 < stop <= L.provisional()[f + "_flex"]["stop"]
        assert L.OVER * L.branch(stop, "assist") <= min(COPPER[0])
    for cells, words in (({"break_assist_4_N": ""}, "ten break"), ({"break_assist_4_N": "350"}, "fewer legs"), ({"weakest_part_N": ""}, "weakest"),
                         ({"weakest_part_N": "6"}, "fewer legs"), ({"break_main_2_N": "nan"}, "ten break")):
        stop, bad = W.judge("little", c["little"] | cells, o)
        assert stop is None and words in str(bad)


def test_blank_sheets_are_held_and_a_filled_set_passes(tmp_path):
    run = lambda *a: subprocess.run([sys.executable, W.HERE / "links.py", "check", *a], capture_output=True, text=True, timeout=60, check=False)  # noqa: E731
    blank = run(L.GRIP / "equalizer/setup_template.csv", L.HERE / "outputs_blank.csv")
    assert blank.returncode == 1 and blank.stdout.count("HOLD") == 4
    _, o, c = card_with(*COPPER)
    S.save(tmp_path / "o.csv", S.O_COLS, o.values())
    with (L.GRIP / "equalizer/setup_template.csv").open(newline="") as f:
        rows = [r["field"] for r in csv.DictReader(f)]
    with (tmp_path / "c.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["field", *L.FINGERS])
        w.writerows([[k, *[c[n].get(k, "") for n in L.FINGERS]] for k in rows])
    done = run(tmp_path / "c.csv", tmp_path / "o.csv")
    assert done.returncode == 0 and done.stdout.count("Stop at") == 4, done.stdout + done.stderr


def test_printed_parts_are_closed():
    trimesh = pytest.importorskip("trimesh")
    for n in ("sleeve", "winding_jig"):
        assert trimesh.load(W.HERE / f"stl/{n}.stl").is_watertight
