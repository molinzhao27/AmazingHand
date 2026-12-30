"""python -m pytest -q hardware/grip/distal/test_distal.py      from cad/personal, under a minute"""

import hashlib
import json

import cadquery as cq
import numpy as np
import pytest
import trimesh as tm

from hardware.frames import LINKS
from hardware.grip.distal import cad, route
from hardware.wear import lips
from rig import apply

HERE = route.HERE
read = lambda name: json.loads((HERE / name).read_text())
sha = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()[:16]


@pytest.fixture(scope="module")
def step():
    return cq.importers.importStep(str(HERE / "distal.step")).solids().vals()


def test_changes_replace_only_the_four_distals():
    changes = read("changes.json")
    assert set(changes) == {f"{n}_distal" for n in route.FINGERS}
    for n in route.FINGERS:
        row = changes[f"{n}_distal"]
        assert set(row) == {"bone", "op", "stl"} and row["op"] == "replace"
        assert row["bone"] == LINKS[n][2]
        assert (HERE / row["stl"]).is_file()


@pytest.mark.parametrize("i,n", list(enumerate(route.FINGERS)))
def test_exports_agree(step, i, n):
    info = read("parts.json")["parts"][f"{n}_distal"]
    rest = tm.load_mesh(HERE / f"stl/{n}_distal.stl")
    flat = tm.load_mesh(HERE / info["print_stl"])
    for m in (rest, flat):
        assert m.is_watertight and m.is_volume and m.body_count == 1
        assert m.volume == pytest.approx(step[i].Volume(1e-7), rel=0.003)
    assert np.allclose(rest.center_mass, step[i].Center().toTuple(), atol=0.02)
    back = apply(np.array(info["print_to_hand"]), flat.bounds.mean(0)[None])[0]
    assert np.linalg.norm(back - rest.bounds.mean(0)) < 3 and abs(flat.bounds[0, 2]) < 1e-3
    assert np.allclose(apply(np.array(info["print_to_hand"]), flat.center_mass[None])[0], rest.center_mass, atol=0.01)


def test_step_is_what_the_generator_makes(step):
    s = cad.at_rest("little", cad.link("little")).shape
    assert s.Volume(1e-7) == pytest.approx(step[3].Volume(1e-7), abs=0.01)


def test_body_is_the_current_link():
    """With the old flexor cuts the copied body must give back the committed part."""
    d = route.dims(route.kin(), "index")
    old = cad.body(d, 2, -1).cut(*cad.former_tools(d, 2))
    assert old.Volume(1e-7) == pytest.approx(lips.link("index", "distal").Volume(1e-7), abs=0.01)


@pytest.mark.parametrize("n", route.FINGERS)
def test_bottle_leverage(n):
    q = route.bottle()[n]
    was, now = (route.evaluate(n, q, new)[1] for new in (False, True))
    row = read("travel.json")["digits"][n]["poses"]["bottle"]
    assert now == pytest.approx(row["arms_mm"]["after"], abs=1e-3)
    assert was == pytest.approx(row["arms_mm"]["before"], abs=1e-3)
    assert 0.69 < now[3] / was[3] < 0.80
    assert np.abs(now - was)[:3].max() < 0.002


def test_rounding_and_wall():
    assert route.RHO == lips.TONGUE[0] and route.PIN_WALL >= route.MIN_WALL
    assert {r.edge for r in route.rims("ring") if r.guide == "DIP tongue"} == {route.RHO}


def test_reports_belong_to_these_files():
    report, sliced = read("report.json"), read("slicing.json")
    assert report["all_checks_pass"] and sliced["all_checks_pass"]
    assert report["stl_sha256_16"] == {f"{n}_distal": sha(HERE / f"stl/{n}_distal.stl") for n in sorted(route.FINGERS)}
    assert sliced["print_stl_sha256_16"] == {f"{n}_distal": sha(HERE / f"print/{n}_distal.stl") for n in route.FINGERS}
