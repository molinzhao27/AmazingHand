"""python -m pytest -q test_fit.py     (from this folder, under a minute, one process)

Planted faults: the checks must see them."""

import csv
import sys
from pathlib import Path

import ezdxf
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_fit as c  # noqa: E402
import fit as f  # noqa: E402
import static  # noqa: E402


@pytest.fixture(autouse=True)
def clean():
    c.REPORT.clear()


def test_the_71_mm_gap_is_closed_by_wood():
    assert f.rk.LINE_Z - f.AXIS == -71 and f.BASE_TOP + f.rk.LINE_Z == 0
    h = {n[0]: z1 - z0 for n, (*_, z0, z1) in f.BLOCKS.items()}
    assert h["A"] == pytest.approx(71) and h["B"] == pytest.approx(59) and h["C"] == pytest.approx(39.3)
    assert f.BOARD + h["A"] == h["B"] + 2 * f.BOARD  # both stacks reach the same height


def test_port_steps_are_kept():
    y = {n: (f.seat_y(n), f.face_y(n)) for n in f.PORTS}
    assert y["index_flex"] == (-371.0, -363.0) and y["thumb_side"] == (-370.5, -360.5)
    t = f.tubes()
    assert all(v["change_mm"] == pytest.approx(0 if v["seated_in"] == "equalizer" else -0.5, abs=0.01) for v in t.values())
    assert all(v["wrap_deg"] == float(f.OLD[n]["wrap_deg"]) for n, v in t.items())


def test_old_rack_holes_did_not_move():
    old = [r for r in f.rows(f.GRIP / "rack/drill.csv") if r["board"] == "base"]
    new = [r for r in f.hole_rows() if r[0] == "base"][:len(old)]
    assert len(old) == 36
    assert np.allclose([[float(r["from_left_edge_mm"]), float(r["from_motor_edge_mm"]), float(r["diameter_mm"])] for r in old], [r[4:7] for r in new])


def test_changed_port_file_stops(monkeypatch):
    monkeypatch.setitem(f.PORTS, "ring_side", {**f.PORTS["ring_side"], "x_mm": "125.0"})
    with pytest.raises(ValueError, match="ring_side"):
        f.tubes()


def test_block_under_a_rack_screw_is_seen(monkeypatch):
    x, _, *rest = f.BLOCKS["A_middle_left"]
    monkeypatch.setitem(f.BLOCKS, "A_middle_left", (x, 205.5 + f.SHIFT[1], *rest))
    c.fixed_parts()
    assert not c.REPORT["rack_screws_open_from_below"]["pass"] and not c.REPORT["wood_screws"]["pass"]


def test_deck_too_high_hits_the_tubes(monkeypatch):
    monkeypatch.setitem(f.BOARDS, "deck", (*f.BOARDS["deck"][:4], f.DECK_TOP + 2))
    deck = {"deck": f.board("deck")}
    assert c.overlaps({"thumb_side": f.tube_solid("thumb_side")}, deck)


def test_gravity():
    assert f.off_target() > 90
    assert f.off_target(90) == pytest.approx(17.77, abs=0.1)
    assert f.off_target(90, f.best_tilt()) < 1 < f.off_target(90, -f.best_tilt())
    top, _, low = static.bottle_points()
    assert top[2] > low[2] > static.shelf_top() > 0
    assert static.placed(f.b.base()).BoundingBox().zmin > 0


def test_files_are_current():
    saved = list(csv.reader((f.HERE / "lines.csv").open()))[1:]
    assert saved == [[str(q) for q in (n, *v.values())] for n, v in f.tubes().items()]
    assert list(csv.reader((f.HERE / "holes.csv").open()))[1:] == [[str(q) for q in r] for r in f.hole_rows()]
    assert (f.HERE / "interface.json").read_text() == f.tidy(f.interface())
    assert (f.HERE / "static.json").read_text() == f.tidy(static.summary())
    for n, (x0, x1, y0, y1, _) in f.BOARDS.items():
        m = ezdxf.readfile(f.HERE / f"{n}.dxf").modelspace()
        circles = [q for q in m.query("CIRCLE") if q.dxf.layer in ("DRILL", "PILOT")]
        cut = np.array(m.query('LWPOLYLINE[layer=="CUT"]')[0].get_points("xy"))
        assert len(circles) == sum(r[0] == n for r in f.hole_rows())
        assert np.allclose(np.ptp(cut, axis=0), [x1 - x0, y1 - y0])
