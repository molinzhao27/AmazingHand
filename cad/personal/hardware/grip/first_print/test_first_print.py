"""python -m pytest -q hardware/grip/first_print      from cad/personal with HAND_OUT set, about 20 s"""

import csv
import json
import re
import zipfile

import numpy as np
import pytest
import trimesh as tm
from shapely import box

from hardware.grip.first_print import build as b
from hardware.grip.first_print import slicing as s
from hardware.passage import toolpath as tp

read = lambda name: json.loads((b.HERE / name).read_text())
PARTS = read("manifest.json")["parts"]


@pytest.fixture(scope="module")
def fresh():
    return b.shapes()[0]


@pytest.mark.parametrize("name", PARTS)
def test_print_files_are_the_current_assembly(fresh, name):
    row = PARTS[name]
    path = b.HERE / row["stl"]
    m = tm.load_mesh(path)
    assert b.digest(path) == row["sha256_16"]
    assert m.is_volume and m.body_count == 1 and abs(m.bounds[0, 2]) < 1e-3
    m.apply_transform(np.array(row["print_to_hand"]))
    assert m.volume == pytest.approx(fresh[name].volume, abs=0.1)
    assert np.allclose(m.bounds, fresh[name].bounds, atol=0.01) and np.allclose(m.center_mass, fresh[name].center_mass, atol=0.01)


def test_reports_belong_to_these_files():
    for name in ("report.json", "slicing.json"):
        r = read(name)
        assert r["all_checks_pass"] and r["stl_sha256_16"] == {n: p["sha256_16"] for n, p in PARTS.items()}


def test_projects_hold_these_meshes_and_no_gcode():
    for plate, parts in s.PLATES.items():
        path = b.HERE / "plates" / f"{plate}.3mf"
        with zipfile.ZipFile(path) as z:
            assert not [n for n in z.namelist() if "gcode" in n]
        meshes = s.passage.project_meshes(path)  # raises on G-code or a moved plate
        assert set(parts) <= set(meshes)
        for n in parts:
            s.passage.on_bed(meshes[n], b.HERE / PARTS[n]["stl"])


def test_every_line_hole_was_measured():
    rows = read("slicing.json")["passages"]
    assert {(r["part"], r["passage"]) for r in rows} == {(p, q.name) for p, q in s.tunnels()}
    assert all(r["fits_sliced_mm"] >= r["holds_mm"] and not r["support_inside"] for r in rows)
    assert all(r["fits_bad_print_mm"] >= r["holds_mm"] for r in rows if r["holds_mm"] == 0.5)


def test_thin_wall_is_there_in_both_prints():
    for rows in read("slicing.json")["walls_under_0.62_mm"].values():
        wall = [r for r in rows if r["area_mm2"] > 1]
        assert len(wall) >= 3 and all(r["covered"] > 0.98 for r in wall)


def test_a_bead_across_the_assist_tunnel_reads_blocked():
    path = np.array([[0.0, 0, 1], [0, 10, 1]])
    space, solid = tp.Space(path, 0.6), [(0.0, 2.0, box(-3, 0, -0.6, 10).union(box(0.6, 0, 3, 10)))]
    assert space.passes(space.fill(solid))[0] > 1.0
    assert space.passes(space.fill([(0.0, 2.0, solid[0][2].union(box(-1, 5, 1, 5.4)))]))[0] < 0.1


def test_a_missing_wall_bead_is_seen():
    want = box(0, 0, 0.5, 3)
    bead = lambda x: ("Outer wall", 0.5, 0.0, 0.16, [(x, 0), (x, 3)])
    for x, low, high in ((0.25, 0.98, 1.0), (3.0, -0.01, 0.01)):
        row, = s.thin_walls([(0.0, 0.16, [bead(x)])], [(0.0, 0.16, want)], box(-1, -1, 2, 4))
        assert low <= row["covered"] <= high


def test_readme_numbers_match_the_reports():
    text, sliced, report = (b.HERE / "README.md").read_text(), read("slicing.json"), read("report.json")
    for plate in sliced["plates"].values():
        assert re.sub(r" \d+s$", "", plate["time"]).replace("m", " min").replace("h ", " h ") in text
        assert f"{plate['grams_total']:.1f} g" in text
    assert f"All {len(sliced['passages'])} line passages" in text
    for pose in ("rest", "bottle", "fist"):
        row = report["pull_from_straight"][pose]
        assert f"{row['main_pull_mm']:.1f}" in text and f"{row['assist_pull_mm']:.1f}" in text


def test_shopping_list_reads():
    rows = list(csv.DictReader((b.HERE / "bom.csv").open()))
    assert {r["when"] for r in rows} <= {"needed", "later", "tool", "print"} and all(r["item"] for r in rows)
