"""python -m pytest test_plates.py    about 5 s. Two tests run the slicer, one call at a time, in temporary folders."""

import csv
import hashlib
import json
import re
import zipfile
from collections import Counter
from pathlib import Path

import numpy as np
import pytest
import trimesh

import plates as P

HERE = Path(__file__).resolve().parent
REPORT = json.loads((HERE / "report.json").read_text())


def test_report_belongs_to_the_current_rack():
    now = {f.stem: hashlib.sha256(f.read_bytes()).hexdigest()[:16] for f in (P.RACK / "stl").glob("*.stl")}
    assert now == REPORT["stl_sha256_16"], "rack STLs changed: run plates.py again"
    assert REPORT["all_checks_pass"] and REPORT["styles"] == P.STYLE


def test_plates_make_the_quantities_in_rack_json():
    made = Counter()
    for _, copies, rows in P.PLATES.values():
        for stem in (s for row in rows for s in row):
            made[stem] += copies
    assert made == {n: p["quantity"] for n, p in json.loads((P.RACK / "rack.json").read_text())["parts"].items()}


@pytest.mark.parametrize("name", P.PLATES)
def test_project_is_clean_and_complete(name):
    style, _, rows = P.PLATES[name]
    with zipfile.ZipFile(HERE / f"plates/{name}.3mf") as z:
        assert not [n for n in z.namelist() if "gcode" in n]
        text = "\n".join(z.read(n).decode(errors="ignore") for n in z.namelist())
        cfg = json.loads(z.read("Metadata/project_settings.config"))
        objects = re.findall(r'<object id="\d+">\s*<metadata key="name" value="\d\d_(\w+)', z.read("Metadata/model_settings.config").decode())
    assert not re.search(r"/Users/|/private/|/var/folders", text)
    assert {k: cfg[k] for k in P.STYLE[style]} == P.STYLE[style]
    assert cfg["filament_type"] == ["PETG"] and cfg["printer_settings_id"] == P.cs.MACHINE.stem
    assert sorted(objects) == sorted(s for row in rows for s in row)


@pytest.mark.parametrize("stem", P.SKIN)
def test_skin_only_closes_the_two_screw_holes(stem):
    old, new = trimesh.load(P.RACK / f"stl/{stem}.stl"), P.skinned(stem)
    assert np.allclose(old.bounds, new.bounds, atol=1e-4)
    assert new.volume - old.volume == pytest.approx(2 * np.pi * 1.7 ** 2 * 0.16, rel=0.05)


def circles(stem, z, d):
    m = trimesh.load(P.RACK / f"stl/{stem}.stl")
    rings = [P.Polygon(r) for p in m.section_multiplane([0, 0, 0], [0, 0, 1], [z])[0].polygons_full for r in p.interiors]
    return sorted(tuple(r.centroid.coords[0]) for r in rings if abs(2 * (r.area / np.pi) ** 0.5 - d) < 0.06)


def test_printed_feet_match_the_drill_table():
    holes = {}
    for r in csv.DictReader((P.RACK / "drill.csv").open()):
        holes.setdefault(r["use"], []).append((float(r["rack_x_mm"]), float(r["rack_y_mm"])))
    lanes = [sorted(v) for k, v in holes.items() if k.startswith("lane ")]
    assert len(lanes) == 10
    step = {tuple(np.subtract(*circles(s, 1.0, 3.4)).round(1)) for s in ("large_cradle", "small_cradle")}
    assert {tuple(np.subtract(*v).round(1)) for v in lanes} == step
    assert np.subtract(*circles("glide", 0.5, 2.3)) == pytest.approx((0, -18), abs=0.05)
    assert [b - a for a, b in zip(sorted(y for _, y in holes["glide"])[::2], sorted(y for _, y in holes["glide"])[2::2])] == [18.0]
    for beam in ("beam_a", "beam_b", "beam_c"):  # lying on its side, so look along y through the foot
        m = trimesh.load(P.RACK / f"stl/{beam}.stl")
        foot = [y for y in m.bounds[:, 1] + (2, -2) if len(m.section([0, 1, 0], [0, y, 0]).discrete) == 5]
        assert len(foot) == 1
        x = sorted((c[:, 0].min() + c[:, 0].max()) / 2 for c in m.section([0, 1, 0], [0, foot[0], 0]).discrete if np.ptp(c[:, 0]) < 4)
        assert np.diff(x) == pytest.approx([36, 72, 36], abs=0.05)
        assert np.diff(sorted(a for a, _ in holes[beam])) == pytest.approx([36, 72, 36, 36, 36, 72, 36])


def faults(monkeypatch, tmp_path, part, style):
    monkeypatch.setitem(P.PLATES, "bad", ("bad", 1, [[part]]))
    monkeypatch.setitem(P.STYLE, "bad", style)
    parts, *_ = P.slice_plate("bad", tmp_path)
    return P.compare(parts[0][1], tmp_path / "bad/plate_1.gcode")


def test_checker_sees_guard_holes_starting_in_air(monkeypatch, tmp_path):
    monkeypatch.setattr(P, "SKIN", {})
    assert len(faults(monkeypatch, tmp_path, "large_guard", P.BASE | {"counterbore_hole_bridging": "none"})["loops_in_air_z_len_x_y"]) >= 2


def test_checker_sees_the_split_small_shim(monkeypatch, tmp_path):
    assert faults(monkeypatch, tmp_path, "shim_small_0p5", P.BASE)["layers_with_loose_pieces"]
