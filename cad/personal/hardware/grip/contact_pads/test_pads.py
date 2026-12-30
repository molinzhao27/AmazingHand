"""Fast tests on the committed files. python -m pytest -q test_pads.py"""
import json

import numpy as np
import pymupdf
import pytest
import trimesh as tm
from shapely.geometry import Polygon

from geometry import CENTER, AXIS, CONTACT, HERE, KIN, POSES, RADIUS, bottle_height, face, first_hit, from_pad, signed, to_pad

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
    assert len(doc) == 3 and doc[0].rect.width * k == pytest.approx(215.9, abs=0.1)
    long, areas = [0, 0], []
    for d in doc[0].get_drawings():
        pts = [q for i in d["items"] if i[0] == "l" for q in i[1:3]]
        long = [max(long[0], d["rect"].width * k), max(long[1], d["rect"].height * k)]
        if len(d["items"]) > 6:
            areas.append(Polygon([(q.x * k, q.y * k) for q in pts]).area)
    assert np.allclose(long, 100, atol=0.05)
    assert np.allclose(sorted(areas), sorted(Polygon(p["outline_flat"]).area for p in INFO.values()), atol=0.5)


def test_wrap_leaves_the_pad_alone_and_only_removes_foam():
    w = json.loads((HERE / "wrap.json").read_text())
    c = json.loads((HERE / "wrap_changes.json").read_text())["wrap_index"]
    m, pad = tm.load_mesh(HERE / c["stl"]), tm.load_mesh(HERE / "stl/pad_index_proximal.stl")
    assert m.is_volume and m.body_count == 1 and c["bone"] == 1 and c["soft"]
    assert signed(pad.vertices, m).min() > 0.5 and signed(m.vertices, pad).min() > 0.5
    assert w["volume_mm3"]["new"] < w["volume_mm3"]["old"]
    assert Polygon(w["outline"]).area * w["sheet_mm"] == pytest.approx(m.volume, rel=0.02)


CONTACTS = json.loads((HERE / "contacts.json").read_text())["contacts"]


@pytest.mark.parametrize("name", CONTACTS)
def test_contact_json(name):
    c = CONTACTS[name]
    w = KIN.world(POSES["bottle"])[c["bone"]]
    world, d = np.array(c["bottle_pose_hand_mm"]["foam_top"]), np.array(c["bottle_pose_hand_mm"]["directions"])
    assert np.allclose(w[:3, :3] @ c["local_mm"]["foam_top"] + w[:3, 3], world, atol=0.01)
    assert np.allclose(w[:3, :3] @ c["local_mm"]["inward_normal"], d[:, 0], atol=0.002)
    r = np.array(c["bottle_pose_hand_mm"]["contact_mm"]) - CENTER
    out = (r - (r @ AXIS) * AXIS) / RADIUS
    assert np.allclose(d, np.column_stack([-out, np.cross(out, AXIS), -AXIS]), atol=0.002)  # exactly study/fit.py
    assert np.linalg.norm(r - (r @ AXIS) * AXIS) == pytest.approx(RADIUS, abs=0.01) and r @ d[:, 0] < 0
    # the point lies on the foam, the foam on the finger side
    mesh = tm.load_mesh(HERE / f"stl/{name}.stl")
    rest = KIN.neutral[c["bone"]]
    assert abs(signed((rest[:3, :3] @ c["local_mm"]["foam_top"] + rest[:3, 3])[None], mesh)[0]) < 0.1
    assert c["local_mm"]["inward_normal"] @ np.array(c["local_mm"]["pad_face_normal"]) > 0.8
    for f in c["force_curves"].values():
        assert (np.diff(f["force_n"]) > 0).all() and f["force_n"][0] < 0.02
    assert 0 < c["available_squash_mm"]["strain_0.4"] < c["available_squash_mm"]["strain_0.5"] < c["hard_stop_mm"]
