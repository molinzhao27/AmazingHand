"""Fast tests on the committed files. python -m pytest -q test_pads.py"""
import json

import numpy as np
import pymupdf
import pytest
import trimesh as tm
from shapely.geometry import Polygon

from geometry import CONTACT, HERE, KIN, POSES, bottle_height, face, first_hit, from_pad, to_pad

INFO = json.loads((HERE / "pads.json").read_text())["pads"]
CHANGES = json.loads((HERE / "changes.json").read_text())


def test_one_soft_part_per_link():
    assert sorted(c["bone"] for c in CHANGES.values()) == sorted(CONTACT)
    for n, c in CHANGES.items():
        assert c["op"] == "add" and c["soft"] is True and (HERE / c["stl"]).exists(), n


@pytest.mark.parametrize("b", CONTACT)
def test_templates_are_not_mirrored(b):
    assert np.isclose(np.linalg.det(face(b)), 1)


@pytest.mark.parametrize("name", CHANGES)
def test_solid_sits_where_the_template_says(name):
    b, p = CHANGES[name]["bone"], INFO[name]
    m = tm.load_mesh(HERE / CHANGES[name]["stl"])
    assert m.is_watertight and m.is_volume and m.body_count == 1
    assert m.volume == pytest.approx(p["volume_mm3"], rel=1e-3)
    q = to_pad(m.vertices, b, KIN.neutral)
    assert np.allclose([q[:, 0].min(), q[:, 0].max()], p["across_mm"], atol=0.06)
    assert q[:, 1].min() == pytest.approx(p["from_hinge_mm"][0], abs=0.1)
    assert q[:, 1].max() <= p["from_hinge_mm"][1] + 0.06
    if p["window"]:  # knot pocket stays open to the joint
        half, end = p["window"]
        assert not ((abs(q[:, 0]) < half - 0.55) & (q[:, 1] < end - 0.55)).any()


@pytest.mark.parametrize("b", CONTACT)
def test_given_contact_points_lie_on_the_bottle(b):
    w = KIN.world(POSES["bottle"])
    q = to_pad(np.array(CONTACT[b][1])[None], b, w)
    h, cos = bottle_height(b, q[:, :2])
    assert abs((h[0] - q[0, 2]) * cos[0]) < 0.45
    assert np.allclose(from_pad(q, b, w)[0], CONTACT[b][1])


def test_ray_heights():
    m = tm.creation.box((4, 4, 2)).apply_translation([0, 0, 5])
    g = np.array([[0.3, 0.2], [1.9, -1.9], [3.0, 0]])
    assert np.allclose(first_hit(m.vertices, m.faces, g, 0.0), [4, 4, np.nan], equal_nan=True)
    assert np.allclose(first_hit(m.vertices, m.faces, g, 0.0, low=False), [6, 6, np.nan], equal_nan=True)


def test_pdf_is_full_size():
    doc, k = pymupdf.open(HERE / "templates_letter.pdf"), 25.4 / 72
    assert len(doc) == 2 and doc[0].rect.width * k == pytest.approx(215.9, abs=0.1)
    long, areas = [0, 0], []
    for d in doc[0].get_drawings():
        pts = [q for i in d["items"] if i[0] == "l" for q in i[1:3]]
        long = [max(long[0], d["rect"].width * k), max(long[1], d["rect"].height * k)]
        if len(d["items"]) > 6:
            areas.append(Polygon([(q.x * k, q.y * k) for q in pts]).area)
    assert np.allclose(long, 100, atol=0.05)
    assert np.allclose(sorted(areas), sorted(Polygon(p["outline_flat"]).area for p in INFO.values()), atol=0.5)
