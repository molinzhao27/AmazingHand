"""python -m pytest -q test_upright.py     Planted faults: the checks must see them. One process, under half a minute."""

import csv
import json
import sys
from pathlib import Path

import ezdxf
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import pulls as P  # noqa: E402
import upright as u  # noqa: E402
import check_upright as c  # noqa: E402, I001


@pytest.fixture(autouse=True)
def clean():
    c.REPORT.clear()


def test_ten_active_lines_and_four_slack_ones():
    assert len(u.LINES) == 10 and set(u.LINES) | set(u.SLACK) == set(u.f.C["lines"])
    assert sum(u.kind(n) == "assist" for n in u.LINES) == 4 and sum(u.kind(n) == "thumb" for n in u.LINES) == 2


def test_static_fixture_is_untouched():
    assert (u.HERE.parent / "bench_fit/static.json").read_text() == u.f.tidy(u.st.summary())
    assert u.st.GAP == 3 and u.TILT == pytest.approx(17.74, abs=0.01)


def test_tube_starts_at_the_port_and_ends_in_its_block():
    for n in u.LINES:
        path, _ = u.tube(n)
        x, z, stop = u.port(n)
        hand = u.st.world(90)
        wx, wz = u.f.C["lines"][n]["wrist_xz"]
        assert np.allclose(u.world(path[0]), (hand @ [wx, stop, wz, 1])[:3], atol=1e-6)
        p, d, _ = u.seat(n)
        assert np.allclose(path[-1], p + d * u.SEAT_DEEP)


def test_line_is_tangent_to_its_wheel():
    for n in u.LINES:
        for state in (0.0, u.TRAVEL):
            e, touch, off, *_ = u.bare(n, state)
            o = np.array([u.WHEEL_X[n], u.AXLE_Y + state, u.AXLE_Z])
            assert np.linalg.norm(touch - o) == pytest.approx(u.R) and abs((touch - e) @ (touch - o)) < 1e-6
            assert np.linalg.norm(off - o) == pytest.approx(u.R)


def test_swapped_block_rows_hit_a_tube(monkeypatch):
    monkeypatch.setattr(u, "MOUTH", {"upper": -270.0, "lower": -300.0})
    assert c.cf.overlaps({"t": u.tube_solid("index_assist")}, {"b": u.block("thumb_flex")})


def test_low_block_drops_a_tube_onto_its_neighbour(monkeypatch):
    before = u.gaps()[0][0]
    monkeypatch.setitem(u.TILES, "index_flex", 3)
    monkeypatch.setitem(u.WHEEL_X, "index_flex", -57.0)
    assert u.gaps()[0][0] < 0 < before


def test_heavy_assist_is_refused(tmp_path):
    d = json.loads((u.HERE / "inputs.json").read_text())
    d["stages_g"][2]["assist"] = 480
    (tmp_path / "i.json").write_text(json.dumps(d))
    lines = P.report(P.load(tmp_path / "i.json"))["stages"][2]["lines"]
    assert not lines["index_assist"]["ok"] and lines["index_flex"]["ok"]


def test_most_grams_is_the_cap():
    for n in u.LINES:
        g, cap = u.most_grams(n), u.CAP[u.kind(n)]
        assert P.table(dict.fromkeys(u.LINES, g))[n]["most_N"] <= cap < P.table(dict.fromkeys(u.LINES, g + 10))[n]["most_N"]


def test_single_line_override(tmp_path):
    d = json.loads((u.HERE / "inputs.json").read_text())
    d["stages_g"] = [d["stages_g"][0] | {"lines": {"ring_flex": 300}}]
    (tmp_path / "i.json").write_text(json.dumps(d))
    g = P.load(tmp_path / "i.json")["stages_g"][0]["grams"]
    assert g["ring_flex"] == 300 and g["middle_flex"] == 200


def test_release_faults_are_seen(monkeypatch):
    c.release()
    assert all(v["pass"] for v in c.REPORT.values())
    monkeypatch.setattr(u, "TRAVEL", 28.0)
    monkeypatch.setattr(u, "BED", (*u.BED[:2], u.AXLE_Y + 2.0, u.BED[3]))
    c.release()
    assert not c.REPORT["everything_goes_slack"]["pass"] and not c.REPORT["lines_clear_the_bed_until_landed"]["pass"]


def test_slide_tips_if_the_bed_is_too_short(monkeypatch):
    monkeypatch.setattr(u, "BED", (*u.BED[:2], u.AXLE_Y + 60.0, u.BED[3]))
    assert P.slide_forces(dict.fromkeys(u.LINES, 400.0))["front_lift_Nmm"] > 0


def test_files_are_current():
    rows = list(csv.reader((u.HERE / "routes.csv").open()))[1:]
    fresh = u.routes()
    assert [r[0] for r in rows] == list(fresh)
    head = next(csv.reader((u.HERE / "routes.csv").open()))[1:]
    for r in rows:
        for k, v in zip(head, r[1:]):
            q = fresh[r[0]][k]
            assert float(v) == pytest.approx(q, abs=0.051) if isinstance(q, float) else v == str(q)
    assert list(csv.reader((u.HERE / "holes.csv").open()))[1:] == [[str(v) for v in r] for r in u.holes()]
    assert (u.HERE / "interface.json").read_text() == u.f.tidy(u.summary())
    assert json.loads((u.HERE / "pulls.json").read_text()) == json.loads(json.dumps(P.report(P.load())))
    for n in ("bed", "slide", "seat_board"):
        m = ezdxf.readfile(u.HERE / f"{n}.dxf").modelspace()
        assert len(m.query("CIRCLE")) == sum(h[0] == n for h in u.holes())


def test_step_holds_every_solid():
    s = u.cq.importers.importStep(str(u.HERE / "upright.step")).solids().vals()
    want = len(u.stand() | u.fixed() | u.moving() | u.catch_frame() | u.weights()) + 1 + len(u.LINES)
    assert len(s) == want and all(q.isValid() for q in s)
