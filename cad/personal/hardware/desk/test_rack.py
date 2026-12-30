"""Fast checks that a drum change stays inside the rack: bench interfaces, wall gaps, keepers, stroke and the paper dial.

Run:  python -m pytest test_rack.py        about 5 s, needs the exported rack.json and ../drum_test/report.json
"""

import importlib.util
import json
import sys
from math import hypot, radians
from pathlib import Path

import cadquery as cq
import pytest
from shapely.geometry import Point

HERE = Path(__file__).resolve().parent
HW = HERE.parent
sys.path.insert(0, str(HERE))
import rack as R  # noqa: E402

PORT_X = [-145.54, -117.54, -89.54, -61.54, -33.54, 43.54, 71.54, 99.54, 127.54, 155.54]  # drilled and routed on the bench


def read(path):
    return json.loads((HW / path).read_text())


def load(path):
    spec = importlib.util.spec_from_file_location("drum_" + Path(path).stem, HW / path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_ports_and_mounting_stay_where_the_bench_expects_them():
    ports, routed = R.ports(), read("layout/layout.json")["lines"]
    assert ports == read("desk/rack.json")["ports"]
    for (name, p), x in zip(ports.items(), PORT_X, strict=True):
        assert p["xyz"] == pytest.approx([x, 38.5, 57.0], abs=1e-6)
        assert p["direction"] == [0.0, 1.0, 0.0]
        assert routed[name]["port_mm"] == pytest.approx([x, 57.0], abs=2e-3)
    assert R.MODULE_X == pytest.approx(96.29) and R.half(R.N) == pytest.approx(74.29)
    for kind in R.KINDS:  # outer faces carry the feet and their holes
        assert [w[1] for w in R.walls(kind, R.N)] == pytest.approx([-74.29, 74.29])


@pytest.mark.parametrize("kind", R.KINDS)
@pytest.mark.parametrize("n", [1, R.N])
def test_line_exits_at_the_port_and_servos_clear_the_walls(kind, n):
    k, s = R.KINDS[kind], R.shafts(kind, n)
    assert [x + k["pitch"] for x in s] == pytest.approx([x + k["port"] for x in R.channels(n)])
    (_, out0, in0), (_, out1, in1) = R.walls(kind, n)
    assert s[0] - R.S_W / 2 - in0 >= R.SIDE_GAP - 1e-6 and in1 - s[-1] - R.S_W / 2 >= R.SIDE_GAP - 1e-6
    assert min(in0 - out0, out1 - in1) >= 4.0


@pytest.mark.parametrize("front", [True, False])
@pytest.mark.parametrize("kind", R.KINDS)
def test_both_keeper_halves_are_centred_on_every_shaft(kind, front):
    keeper = R.keeper(kind, front).val()
    for x in R.shafts(kind, R.N):  # the rear half is turned round in the CAD, which once put its rings on the wrong side
        axis = cq.Edge.makeLine(cq.Vector(x, 0, R.Z_LINE - 0.5), cq.Vector(x, 0, R.Z_LINE + 1))
        assert keeper.distance(axis) == pytest.approx(R.KINDS[kind]["keeper"], abs=0.01)


def test_flex_drum_covers_the_middle_stroke_without_overrunning():
    drum = load("drum_test/check.py")
    need = drum.need_mm("middle_flex")
    # The rounded exits have a longer path than the old centre-line fit.
    assert need > drum.TAUT["middle_flex"]["stroke_mm"] > 26.0
    room = drum.room("flex", drum.HALF["flex"], need)
    assert 34.0 <= room["line_mm"] <= 35.0
    assert room["left_after_losses_mm"] > 1.0
    assert room["line_mm_low_high"][1] <= drum.FULL_STROKE == 35.4
    assert drum.room("side", drum.HALF["side"], 0)["line_mm"] == pytest.approx(12.96)  # small drum untouched


def test_paper_dial_fits_round_the_drum_between_the_screws():
    sheet = load("drum_test/sheet.py")
    for kind, k in R.KINDS.items():
        card = sheet.outline(kind)
        assert card.geom_type == "Polygon" and card.bounds[3] < R.BAR_Y
        assert sheet.HOLE[kind] > k["top"]
        assert Point(0, 0).buffer(sheet.HOLE[kind] + 1.5).within(card)  # scale marks stay on the card
        for x in (-R.PITCH / 2, R.PITCH / 2):
            for y in (-6, 6):
                assert card.distance(Point(x, y)) > 2.75
        for w in sheet.NUMBERS[kind]:
            x, y = (v / sheet.mm for v in sheet.spot(0, 0, sheet.HOLE[kind] + 2.05, w))
            assert Point(x, y).buffer(0.9).within(card), (kind, w, hypot(x, y), radians(w))
