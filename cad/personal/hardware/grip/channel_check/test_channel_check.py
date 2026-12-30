"""python -m pytest -q hardware/grip/channel_check      from cad/personal, about 30 s, half of it one real slice"""

import json
import re
import zipfile

import numpy as np
import pytest
from shapely import LineString, box
from shapely.ops import unary_union

from hardware.grip.channel_check import audit as a
from hardware.passage import toolpath as tp

REPORT = json.loads((a.HERE / "report.json").read_text())
real_slicer = pytest.mark.skipif(not a.slicer.APP.exists(), reason="needs Anycubic Slicer Next")
LAYERS = [(z, z + 0.16) for z in np.arange(0, 4, 0.16)]


def block(bore=1.7, z=2.0, x=(-3, 3), slit=None):
    """Layers of a block round a flat bore along y. slit: (x0, x1) left empty from the bore sideways."""
    out = []
    for lo, hi in LAYERS:
        h = bore**2 / 4 - ((lo + hi) / 2 - z) ** 2
        area = box(x[0], 0, x[1], 8)
        if h > 0:
            area = area.difference(box(-(h**0.5), -1, h**0.5, 9))
        if slit and abs((lo + hi) / 2 - z) < 0.4:
            area = area.difference(box(slit[0], 3, slit[1], 5))
        out.append((lo, hi, area))
    return out


PATH = np.array([[0, -0.5, 2.0], [0, 8.5, 2.0]])


def test_wall_round_a_bore_is_measured():
    got = a.ring(PATH, 1.7, block(x=(-1.45, 3)), block(x=(-1.45, 3)))
    assert got["drawn_min"] == pytest.approx(0.6, abs=0.09) and got["beads_min"] == pytest.approx(0.6, abs=0.09)
    assert got["rays_through"] == 0 and 6 < got["enclosed_mm"] < 8.5


def test_a_wall_without_beads_is_seen():
    drawn = block(x=(-1.45, 3))
    assert a.ring(PATH, 1.7, block(x=(-1.45, 3), slit=(-1.5, -0.7)), drawn)["rays_through"] >= 3


def test_a_drawn_slot_is_no_wall():
    """An open slot beside the bore is meant to be there."""
    drawn = block(slit=(-3.1, 0))
    assert a.ring(PATH, 1.7, drawn, drawn)["rays_through"] == 0


def test_two_bead_heights_in_one_layer_both_count():
    left, right = box(-1, -1, 0, 1), box(0, -1, 1, 1)
    points = np.array([[-0.5, 0, 0.3], [0.5, 0, 0.3], [2, 0, 0.3]])
    assert a.sample([(0.0, 0.4, left), (0.2, 0.4, right)], points).tolist() == [True, True, False]
    rows = a.by_layer([(0.0, 0.2, ["a"]), (0.0, 0.36, ["b"]), (0.2, 0.36, ["c"])])
    assert rows == [(0.0, 0.2, ["a"]), (0.2, 0.36, ["b", "c"])]


def test_open_run_sees_a_bar_across_it():
    path = np.array([[0, 0, 1.0], [0, 20, 3.0]])
    assert a.room(path, [(0, 0.16, box(-5, 0, 5, 20))])[0] == a.RUN_D
    size, at, _ = a.room(path, [(1.9, 2.1, box(-5, 9.8, 5, 10.2))])
    assert size == 0 and at == pytest.approx(10, abs=0.8)
    assert a.room(path, [(1.0, 3.0, box(0.4, 0, 5, 20))])[0] == pytest.approx(0.8, abs=0.02)


@pytest.mark.parametrize("shape, form", [
    (unary_union([box(0, 0, 4, 4), box(8, 0, 12, 4), box(3, 1, 9, 1.5)]), "web"),
    (unary_union([box(0, 0, 4, 4), box(3, 1, 9, 1.5)]), "fin"),
    (box(0, 0, 0.5, 4), "loose"),
])
def test_thin_drawn_walls_are_told_apart(shape, form):
    assert [f for _, f in a.thin_patches(shape)] == [form]


def test_thick_blocks_give_no_wall():
    assert {f for _, f in a.thin_patches(box(0, 0, 4, 4))} <= {"corner"}


def layered(beads, layers=5):
    """Verdict on a 0.5 mm web between two blocks, with the given beads in every layer."""
    want = unary_union([box(0, 0, 4, 4), box(8, 0, 12, 4), box(3, 1, 9, 1.5)])
    patches = []
    for i in range(layers):
        for g, form in a.thin_patches(want):
            gone = g.buffer(-a.SKIP).difference(unary_union(beads))
            patches.append({"z": 0.2 + 0.16 * i, "form": form, "poly": g, "thick": a.width(g), "bare": gone.area, "beads": len(beads),
                            "covered": 1 - gone.area / g.buffer(-a.SKIP).area, "hole": max(map(a.width, a.polygons(gone)), default=0)})
    group, = a.features(patches)
    return a.judge(a.wall(group, {}))


def test_only_a_wall_without_plastic_is_a_finding():
    bead = lambda y, w: LineString([(3, y), (9, y)]).buffer(w / 2)
    assert layered([bead(1.25, 0.5)]) == "whole"
    assert layered([]) == "missing"
    assert layered([bead(1.05, 0.3)]) == "missing"
    assert layered([], layers=2) == "step"


@real_slicer
def test_the_palm_without_its_keep_outs_reads_blocked():
    """Real control. The delivered palm project with the support blocker taken out puts support back into the bores."""
    parts, part = a.kit_parts(), "palm_10"
    source = a.KIT / "plates/palm_14.3mf"
    bad = {"little palm knuckle return cord", "thumb fork cord b"}
    with a.scratch() as root:
        with zipfile.ZipFile(source) as z, zipfile.ZipFile(root / "open.3mf", "w", zipfile.ZIP_DEFLATED) as w:
            for n in z.namelist():
                data = z.read(n)
                if n.endswith("model_settings.config"):
                    data, k = re.subn(rb'<part id="\d+" subtype="support_blocker">.*?</part>', b"", data, flags=re.S)
                    assert k == 1
                    gone = re.search(rb'<part id="(\d+)" subtype="support_blocker"', z.read(n))[1]
            for n in z.namelist():
                data = z.read(n)
                if n.endswith("model_settings.config"):
                    data = re.sub(rb'<part id="\d+" subtype="support_blocker">.*?</part>', b"", data, flags=re.S)
                if n == "3D/3dmodel.model":
                    data, k = re.subn(rb'<component [^>]*objectid="' + gone + rb'"[^>]*/>', b"", data)
                    assert k == 1
                w.writestr(n, data)
        rows, _ = a.slice_saved("palm_14", root, root / "open.3mf")
    plate, mesh = tp.Plate(rows), a.project_meshes(source)["palm_14"]
    shift = a.passage.on_bed(mesh, a.GRIP / parts[part]["part_stl"])
    M = np.linalg.inv(np.array(parts[part]["print_to_hand"]))
    hit = {}
    for _, q, _ in a.routes():
        if q.name in bad:
            path = a.apply(M, q.path) + shift
            near = plate.near((path.min(0) - q.bore / 2, path.max(0) + q.bore / 2))
            row = a.one_route((part, q, "tunnel", path, {}, near, near, mesh))
            hit[q.name] = row["verdict"], row["support_inside"]
    assert set(hit) == bad and all(v == "blocked" and s for v, s in hit.values())


def test_the_report_belongs_to_these_files_and_covers_everything():
    assert REPORT["inputs_sha256_16"] == a.digests()
    routes = a.routes()
    assert [(r["part"], r["passage"]) for r in REPORT["routes"]] == [(p, q.name) for p, q, _ in routes]
    assert len(a.kit_parts()) == 22 == len(REPORT["thin_wall_kinds"])
    assert sum(k == "open run" for *_, k in routes) == 14


def test_every_route_is_open():
    assert REPORT["problems"] == []
    for r in REPORT["routes"]:
        assert r["fits_sliced_mm"] >= r["holds_mm"] and not r["support_inside"], r["passage"]
        if r["holds_mm"] == a.LINE:
            assert r["fits_bad_print_mm"] >= a.LINE, r["passage"]
