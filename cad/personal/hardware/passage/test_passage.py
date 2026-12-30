"""Controls for the bead model: known holes, a broken tunnel and a really sliced blockage. About 20 s.

From cad/personal:  python -m pytest -q hardware/passage/test_passage.py
"""

import json
import shutil
from pathlib import Path

import numpy as np
import pytest
import trimesh
from shapely import LineString, box

from hardware.frames import ASM
from hardware.passage import check, toolpath as tp
from printing import check_slicing as slicer
from rig import apply

PATH = np.array([[0, 0, 2.0], [0, 6, 2.0]])
real_slicer = pytest.mark.skipif(not slicer.APP.exists(), reason="needs Anycubic Slicer Next")


def drilled(bore, layer, plug=None):
    """Block along y with a flat round bore, cut in layers. plug: (y0, y1, x0, x1, z0, z1) of extra plastic."""
    slabs = []
    for a in np.arange(0, 4, layer):
        h = bore**2 / 4 - (a + layer / 2 - 2.0) ** 2
        area = box(-4, -2, 4, 8)
        if h > 0:
            area = area.difference(box(-(h**0.5), -3, h**0.5, 9))
        if plug and a >= plug[4] - 1e-6 and a < plug[5] - 1e-6:
            area = area.union(box(plug[2], plug[0], plug[3], plug[1]))
        slabs.append((a, a + layer, area))
    return slabs


@pytest.mark.parametrize("bore", (0.5, 1.3, 1.7))
def test_known_hole_is_measured_and_never_flattered(bore):
    space = tp.Space(PATH, bore / 2)
    size, _ = space.passes(space.fill(drilled(bore, tp.CELL)))
    assert bore - 0.10 <= size <= bore + 0.02


def test_finer_voxels_agree():
    got = [s.passes(s.fill(drilled(1.7, 0.16)))[0] for s in (tp.Space(PATH, 0.85), tp.Space(PATH, 0.85, cell=0.02))]
    assert abs(got[0] - got[1]) < 0.05


def test_one_bead_across_the_bore_blocks_it():
    space = tp.Space(PATH, 0.85)
    bead = (3.0, 3.42, -2, 2, 1.12, 2.88)
    size, where = space.passes(space.fill(drilled(1.7, 0.16, bead)))
    assert size < 0.05 and abs(where - 3.2) < 0.4


def test_a_line_may_pass_beside_a_partial_blockage():
    space = tp.Space(PATH, 0.85)
    size, _ = space.passes(space.fill(drilled(1.7, 0.16, (3.0, 3.42, -2, 0.1, 1.12, 2.88))))
    assert 0.5 < size < 0.85  # 0.75 mm is left on one side of the middle


def test_a_worse_print_only_closes_the_bore():
    space = tp.Space(PATH, 0.85)
    solid = space.fill(drilled(1.7, 0.16))
    size, bad = space.passes(solid)[0], space.passes(space.worse(solid, 0.1, 0.32))[0]
    assert bad == pytest.approx(size - 0.36, abs=0.08)  # the sag takes 0.32, the walls 0.2 sideways


def test_gcode_reader_keeps_widths_heights_and_drops_the_brim():
    code = "\n".join(["M83", ";LAYER_CHANGE", ";Z:0.36", ";HEIGHT:0.16", "G1 X0 Y0 Z0.36", ";TYPE:Brim", ";WIDTH:0.5", "G1 X5 E.2",
                      ";TYPE:Outer wall", ";WIDTH:0.42", "G1 X0 Y1 F9000", "G1 X4 Y1 E.1", "G1 X4 Y3 E.05", "G1 X9 Y9 E-.8", "G1 X9 Y8 E.02"])
    runs, _ = tp.beads(code)
    assert [(r[0], r[1], r[2], r[3], r[4]) for r in runs] == [
        ("Outer wall", 0.42, 0.2, 0.36, [(0, 1), (4, 1), (4, 3)]), ("Outer wall", 0.42, 0.2, 0.36, [(9, 9), (9, 8)])]
    assert LineString(runs[0][4]).buffer(0.21).area == pytest.approx(6 * 0.42, rel=0.1)


@real_slicer
def test_the_slicer_and_the_check_both_see_a_blocked_tunnel(tmp_path):
    """Same settings as the hand: the real index middle link, then with a 0.6 mm wall drawn across its bend tunnel."""
    every, manifest = check.passages()
    q = next(q for q in every if q.name == "index middle bend line, straight")
    info = manifest["parts"][q.part]
    part = trimesh.load(ASM / "stl/index_middle.stl")
    local = apply(np.linalg.inv(np.array(info["print_to_hand"])), q.path)
    wall = trimesh.creation.box([2.6, 0.6, 2.6])
    wall.apply_translation(local.mean(0))
    got = {}
    for name, mesh in (("open", part), ("walled", trimesh.util.concatenate([part, wall]))):
        folder = tmp_path / name
        folder.mkdir()
        stl = folder / f"{name}.stl"
        mesh.export(stl)
        placed = slicer.layout([stl], folder / "..")[name]
        settings = json.loads(slicer.PROCESS.read_text()) | slicer.SETTINGS | {"enable_support": "0"}
        (folder / "process.json").write_text(json.dumps(settings))
        txt = slicer.run_slicer(folder, ["--load-settings", f"{slicer.MACHINE};{folder / 'process.json'}", "--load-filaments",
                                         str(slicer.FILAMENT), "--arrange", "0", str(tmp_path / f"{name}.stl")])
        shutil.rmtree(folder)
        path = local + placed.bounds.mean(0) - part.bounds.mean(0)
        plate = tp.Plate(tp.beads(txt)[0])
        got[name] = check.measure((q, path, {}, plate.near((path.min(0) - 0.85, path.max(0) + 0.85)), placed))
    assert got["open"]["fits_sliced_mm"] > 1.4 and got["walled"]["fits_sliced_mm"] < 0.05


def test_report_matches_the_committed_parts():
    """A changed STL makes the report stale."""
    import hashlib

    report = json.loads((Path(check.__file__).parent / "report.json").read_text())
    now = {p.stem: hashlib.sha256(p.read_bytes()).hexdigest()[:16] for p in (ASM / "stl").glob("*.stl")}
    assert report["stl_sha256_16"] == now
    assert len(report["passages"]) == len(check.passages()[0])
    assert not [r["passage"] for r in report["passages"] if not r["verdict"].startswith("open")]
