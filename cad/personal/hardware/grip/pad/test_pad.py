"""Fast checks of the committed files, no cache needed. The motion and bottle checks are in check.py.

    python -m pytest -q test_pad.py      # about 15 s
"""
import json

import cadquery as cq
import numpy as np
import pymupdf
import pytest
import trimesh as tm
from shapely.geometry import Polygon

from build import CORE_XY, FACE_XY, HERE, P, SURF, build, mesh, palm_mesh, pattern

PARTS = ("palm_core", "palm_face")


def load(n):
    return tm.load_mesh(HERE / "stl" / f"{n}.stl")


@pytest.fixture(scope="module")
def shapes():
    return build(palm_mesh())[0]


def test_changes_file():
    c = json.loads((HERE / "changes.json").read_text())
    assert set(c) == set(PARTS)
    for n, v in c.items():
        assert v["bone"] == 0 and v["op"] == "add" and v["stl"] == f"stl/{n}.stl"
        assert (HERE / v["stl"]).exists() and v.get("soft", False) == (n == "palm_face")


@pytest.mark.parametrize("n", PARTS)
def test_files_match_the_parameters(n, shapes):
    m, s = load(n), cq.importers.importStep(str(HERE / "step" / f"{n}.step")).solids().vals()
    assert m.is_volume and m.body_count == 1 and len(s) == 1
    want = mesh(shapes[n])
    assert abs(m.volume - want.volume) < 2 and np.allclose(m.bounds, want.bounds, atol=0.01)
    assert abs(s[0].Volume() - shapes[n].Volume()) < 1


def test_face_is_an_even_sheet_on_the_contour():
    m = load("palm_face")
    p = m.sample(40000, seed=5)
    h = p[:, 2] - SURF.ev(p[:, 0], p[:, 1])
    # The CAD surface leaves the fitted contour by up to 0.16 mm in a steep corner at the wrist edge, over the heel.
    main = p[:, 1] > 8
    assert h[main].min() > -0.08 and h[main].max() < P["face_mm"] + 0.08
    assert h.min() > -0.2 and h.max() < P["face_mm"] + 0.2
    assert abs(m.volume / Polygon(FACE_XY).area - P["face_mm"]) < 0.02


def test_core_stays_inside_the_face_outline():
    assert Polygon(FACE_XY).buffer(-0.8).contains(Polygon(CORE_XY))


def test_print_copy_is_the_same_part_standing_up():
    a, b = load("palm_core"), load("palm_core_print")
    assert abs(a.volume - b.volume) < 0.5 and abs(b.bounds[0, 2]) < 1e-3
    assert np.allclose(b.extents, a.extents[[0, 2, 1]], atol=0.01)
    foot = b.section([0, 0, 1], [0, 0, 0.1]).to_2D()[0]
    assert foot.area > 35


def test_pattern_is_full_size():
    flat, _, strain = pattern()
    assert strain["max_stretch"] < 0.06 and strain["max_squash"] < 0.03
    page = pymupdf.open(HERE / "pattern/palm_face_letter.pdf")[0]
    k, bars, area = 25.4 / 72, [], 0
    for d in page.get_drawings():
        q = [i for i in d["items"] if i[0] == "l"]
        if len(q) == 1:
            bars.append(abs(q[0][2] - q[0][1]) * k)
        elif len(q) > 20:
            area = Polygon([(i[1].x * k, i[1].y * k) for i in q]).area
    assert np.allclose(bars, 100, atol=0.05) and len(bars) == 2
    assert abs(area - flat.area) < 3
