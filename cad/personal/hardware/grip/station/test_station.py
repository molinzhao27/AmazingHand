"""python -m pytest -q test_station.py     Planted faults: the checks must see them."""

import csv
import json
import sys
from pathlib import Path

import ezdxf
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_station as k  # noqa: E402
import noload as n  # noqa: E402
import slides as d  # noqa: E402
import station as s  # noqa: E402

u, c = s.u, s.c
GRAMS = dict.fromkeys(u.LINES, 200.0)
GOOD = {a: "yes" if q[0] == "yes" else q[2] for a, _, _, *q in n.STEPS} | {"fingers_go_mm": 25, "thumb_goes_mm": 50}


@pytest.fixture(autouse=True)
def clean():
    k.REPORT.clear()


def rows(name):
    return list(csv.reader((s.HERE / name).open()))[1:]


# ---- release
def test_green_never_touches_the_thumb_and_red_frees_both():
    assert s.pin_lift(0, 100)["thumb"] == 0 and s.pin_lift(0, 100)["main"] > 20
    assert min(s.pin_lift(s.FULL_LIFT).values()) > 20 and max(s.pin_lift().values()) == 0


def test_short_thumb_cord_is_seen(monkeypatch):
    monkeypatch.setitem(s.PLAY, "thumb", (5.0, 2.0))
    k.handles()
    assert not k.REPORT["red_lever_frees_fingers_then_thumb"]["pass"]


def test_long_cords_do_not_clear_the_pins(monkeypatch):
    monkeypatch.setitem(s.PLAY, "thumb", (60.0, 5.0))
    k.handles()
    assert not k.REPORT["red_lever_frees_fingers_then_thumb"]["pass"]


def test_tight_cord_stops_the_pin_from_riding(monkeypatch):
    monkeypatch.setitem(s.PLAY, "main", (0.0, 0.0))
    k.handles()
    assert not k.REPORT["pins_ride_with_their_slides"]["pass"]


# ---- slides
def test_both_slides_together_pull_like_the_old_one():
    import pulls as P
    old = P.slide_forces(GRAMS)["forward_N"]
    assert sum(d.loads(q, GRAMS)[0][1] for q in s.SLIDES) == pytest.approx(old, abs=0.06)


def test_side_push_goes_into_the_rail():
    F, _ = d.loads("thumb", GRAMS)
    q = d.run("thumb", GRAMS, 0.4)
    assert F[0] > 0 and q["wall_N"] == pytest.approx(F[0], rel=1e-6) and q["net_N"] == pytest.approx(F[1] - 0.4 * (q["bed_N"] + F[0]), rel=1e-6)


def test_low_rail_lets_the_thumb_slide_tip(monkeypatch):
    x, a, b, h = d.WALLS["thumb"]["right"]
    before = d.run("thumb", GRAMS, 0.4)["inside_mm"]
    monkeypatch.setitem(d.WALLS["thumb"], "right", (x, a, b, 2.0))
    assert d.run("thumb", GRAMS, 0.4)["inside_mm"] < before - 3


def test_sticky_slide_falls_short():
    assert d.coast("thumb", GRAMS, 0.2) == s.TRAVEL and d.coast("thumb", GRAMS, 0.8) < 20


def test_only_the_swing_line_is_on_the_thumb_slide():
    assert set(s.FINGERS) | {s.THUMB} == set(u.LINES) and len(s.FINGERS) == 9 and "thumb_flex" in s.FINGERS
    held, freed = s.moving(0, 0), s.moving(s.TRAVEL, 0)
    for q in u.LINES:
        moved = freed[f"wheel_{q}"].Center().y - held[f"wheel_{q}"].Center().y
        assert moved == pytest.approx(0 if q == s.THUMB else s.TRAVEL)


# ---- fit
def test_routes_are_those_of_upright():
    assert all(np.allclose(u.bare(q)[0], u.bare(q, s.TRAVEL)[0]) for q in u.LINES)
    old = u.moving()
    assert all(k.cf.overlaps({"a": old[f"wheel_{q}"]}, {"b": s.moving()[f"wheel_{q}"]})["a/b"] == pytest.approx(old[f"wheel_{q}"].Volume(), rel=1e-3) for q in ("thumb_side", "middle_flex"))


def test_low_beam_hits_blocks_or_lines(monkeypatch):
    monkeypatch.setattr(s, "BEAM_Z", (95.0, 133.0))
    beam = {"beam": s.gantry()["beam"]}
    assert k.cf.overlaps(beam, s.fixed() | k.lines())


def test_full_height_rail_would_touch_the_index_fork(monkeypatch):
    fork = s.moving(s.TRAVEL)["fork_index_flex"]
    assert not k.cf.overlaps({"f": fork}, {"r": s.box(*s.RAIL, 0, s.RAIL_H)})
    assert k.cf.overlaps({"f": fork}, {"r": s.box(*s.RAIL, 0, u.PLY + 0.5)})


def test_old_shelf_is_gone_and_would_collide():
    e = s.everything()
    assert "shelf" not in e and "leg_left" not in e and "slide" not in e
    assert k.cf.overlaps({"old": u.st.solids()["shelf"]}, s.bottle_catch())


def small(q):
    keep = [a for a in s.SCREWS if a["into"] == q or a["through"] == q]
    return keep


def test_long_or_misplaced_screws_are_seen(monkeypatch):
    rail = [dict(q) for q in small("rail")]
    parts = {a: b for a, b in s.everything().items() if a in ("rail", "bed", "slide_main", "slide_thumb")}
    monkeypatch.setattr(s, "SCREWS", rail)
    k.screws(dict(parts))
    assert k.REPORT["screws"]["pass"]
    for bad in ({"kind": "4x30 csk"}, {"head": rail[0]["head"] + [7, 0, 0]}):
        monkeypatch.setattr(s, "SCREWS", [rail[0] | bad])
        k.screws(dict(parts))
        assert not k.REPORT["screws"]["pass"]


# ---- lists
def test_list_faults_are_seen(monkeypatch):
    k.wood()
    assert k.REPORT["list_matches_the_model"]["pass"] and k.REPORT["wood_fits"]["pass"]
    monkeypatch.setattr(s, "cut_list", lambda full=s.cut_list(): [*full, ("X1", "shelf", 1, 290, 89, 12, "ply 12", "static", "")])
    k.wood()
    assert not k.REPORT["list_matches_the_model"]["pass"] and not k.REPORT["wood_fits"]["pass"]


def test_files_are_current():
    assert [[str(v) for v in q] for q in s.holes()] == rows("holes.csv")
    assert [[str(round(v, 1) if isinstance(v, float) else v) for v in q] for q in s.cut_list()] == rows("cut.csv")
    assert [[str(v) for v in q] for q in s.fastener_rows() + s.small_parts()] == rows("fasteners.csv")
    assert (s.HERE / "interface.json").read_text() == s.f.tidy(s.interface())
    for p in s.DRAWN:
        assert len(ezdxf.readfile(s.HERE / f"{p}.dxf").modelspace().query("CIRCLE")) == sum(h[0] == p for h in s.holes())
    r = json.loads((s.HERE / "report.json").read_text())
    assert r["all_pass"] and r["slides_let_go"]["by_stage"] == json.loads(json.dumps(d.report()))
    assert [q[0] for q in rows("noload.csv")] == [q[0] for q in n.STEPS]


def test_every_line_stays_under_its_cap_and_nothing_is_authorised():
    for g in d.stages().values():
        assert all(0 < g[q] <= u.most_grams(q) for q in u.LINES)
    assert "No bottle load is authorised" in (s.HERE / "weights.json").read_text() and "No bottle load" in s.interface()["status"]


# ---- card
def test_card():
    assert n.judge(GOOD)["result"] == n.DONE and "No bottle load is authorised" in n.DONE
    assert n.judge({})["result"] == "not finished"
    assert n.judge({r[0]: r[4] for r in rows("noload.csv")})["result"] == "not finished"


@pytest.mark.parametrize("fault", [dict(bottle_mass_g=530), dict(bar_red=9), dict(tilt_thumb="no"), dict(thumb_slack_mm=10), dict(fingers_go_mm=44, thumb_goes_mm=40), dict(tips_N=6), dict(drill_plate_down=4)])
def test_card_stops_on_a_fault(fault):
    assert n.judge(GOOD | fault)["result"] == "stop"
@pytest.mark.parametrize("fault", [
    {"thumb_total_g":400},{"thumb_peak_g":381},{"thumb_peak_g":300,"thumb_total_g":305},
    {"thumb_card":"no"},{"bar_repeat":"no"},
])
def test_tuned_thumb_gate(fault):
    assert n.judge(GOOD | fault)["result"]=="stop"


def test_slide_scenarios_match_the_grip_study():
    trial=json.loads((s.HERE.parent / "study/saddle/trials.json").read_text())[0]
    assert d.stages()["revised insert model"]==trial["grams"]
    assert d.stages()["empty thumb upper screen"]["thumb_side"]==390
