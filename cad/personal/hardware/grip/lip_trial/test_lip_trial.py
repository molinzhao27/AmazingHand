"""python -m pytest -q hardware/grip/lip_trial      from cad/personal with HAND_OUT set, about 20 s"""

import csv
import json
import zipfile

import numpy as np
import pytest
import trimesh as tm
from shapely import box

from hardware.assist import cad as acad
from hardware.assist.geometry import Assist
from hardware.grip.first_print import build as first
from hardware.grip.kit import assembly as kit
from hardware.grip.knuckles.hand import manifold
from hardware.grip.lip_trial import beads, build, loads, screen, solve, study
from hardware.passage import check as passage

read = lambda name: json.loads((build.HERE / name).read_text())
PARTS = read("manifest.json")["parts"]
PULL, WALLS = read("pull.json"), read("walls.json")["versions"]


@pytest.fixture(scope="module")
def hand():
    return Assist(), kit.make(True)


# ---------------------------------------------------------------- shapes
def test_samples_are_the_installed_links(hand):
    a, parts = hand
    for name, row in PARTS.items():
        m = tm.load_mesh(build.HERE / row["stl"])
        assert first.digest(build.HERE / row["stl"]) == row["sha256_16"] == PULL["stl_sha256_16"][name]
        assert m.is_volume and m.body_count == 1 and abs(m.bounds[0, 2]) < 1e-3
        n, _, fault = name.partition("_")
        m.apply_transform(np.linalg.inv(np.array(row["hand_to_bed"])))
        link = manifold(parts[f"{n}_proximal"][2])
        extra = 0.3 if fault else 0.05  # sliver clean-up may shift the skin of the two controls by 4 um
        assert (manifold(m) - link).volume() < extra, "a sample has plastic the hand does not have"
        fresh, _ = build.sample(a, parts, name)
        assert fresh.volume == pytest.approx(row["volume_mm3"], abs=0.1)
        if fault:
            assert row["volume_mm3"] < PARTS[n]["volume_mm3"] - 3


def test_version_zero_is_the_first_print_coupon_and_leaves_the_design_alone(hand):
    a, _ = hand
    old = acad.MOUTH
    theirs = tm.load_mesh(first.HERE / "stl/lip_coupon.stl")
    ours = build.version(a)
    ours.apply_translation(theirs.bounds.mean(0) - ours.bounds.mean(0))
    p, q = manifold(ours), manifold(theirs)
    assert (p - q).volume() + (q - p).volume() < 0.1
    thick = manifold(build.version(a, 0.2).apply_translation(ours.bounds.mean(0) - build.version(a).bounds.mean(0)))
    assert (thick - p).volume() > 1 and (p - thick).volume() < 0.05
    assert acad.MOUTH == old
    with pytest.raises(ValueError):
        build.version(a, 0.3)


# ---------------------------------------------------------------- loads and solver
@pytest.mark.parametrize("n", ("index", "middle", "ring", "little"))
def test_line_forces_add_up_to_the_pull_on_the_link(hand, n):
    a, _ = hand
    M = np.array(PARTS[n]["hand_to_bed"])
    p, f, lip = loads.assist(a, n, 30.0, 7.9, M)
    assert np.linalg.norm(f.sum(0)) == pytest.approx(7.9, abs=0.01)  # one free line end
    assert f[:lip].sum(0)[2] < -3 and f[lip:].sum(0)[1] < -7  # lip towards the bed, knot towards the palm
    m = tm.load_mesh(build.HERE / PARTS[n]["stl"])
    assert tm.proximity.closest_point(m, p)[1].max() < 0.02


def test_solver_against_closed_forms():
    layers = [(i * 0.16, (i + 1) * 0.16, box(0, 0, 4, 2)) for i in range(25)]
    b = solve.Block(layers, (0, 0), (4, 2), 0.2)
    top, root = np.isclose(b.points[:, 2], 4.0), b.points[:, 2] < 1e-6
    f = np.zeros((len(b.points), 3))
    f[top, 2] = 8.0 / top.sum()
    fixed = np.repeat(root[:, None], 3, 1)
    s = b.stress(b.solve(f, fixed))
    assert np.nanmean(s[:, :, 12, 2]) == pytest.approx(1.0, rel=0.01)
    f[:] = 0
    f[top, 0] = 1.0 / top.sum()
    s = b.stress(b.solve(f, fixed))
    want = 6 * (4 - b.z[6].mean()) / (2 * 16) * (1 - 0.2 / 4)
    assert -np.nanmean(s[-1, :, 6, 2]) == pytest.approx(want, rel=0.06)


# ---------------------------------------------------------------- reading beads
def gcode(xs, width=0.42):
    e = 0.16 * (width - 0.16 * (1 - np.pi / 4)) * 6 / beads.FILAMENT
    out = ["M83", ";Z:0.16", ";HEIGHT:0.16", ";TYPE:Outer wall", f";WIDTH:{width}"]
    for x in xs:
        out += [f"G1 X{x} Y3 Z0.16", f"G1 X{x} Y9 E{e:.5f}"]
    return "\n".join(out)


@pytest.mark.parametrize("xs, passes, touch", [((-1.15,), 1, True), ((-1.24, -1.05), 2, True), ((-1.6, -0.7), 2, False)])
def test_passes_are_counted_one_by_one(xs, passes, touch):
    m = tm.creation.box(bounds=[[-1.85, 3, 0], [-0.45, 9, 0.16]])
    part = beads.Part(gcode(xs), m, np.zeros(3))
    row, = beads.wall(part, 0, 1)
    assert row["passes"] == [passes] * 3
    assert (row["beads_min_mm"] > 0.42 * passes * 0.6) == touch


# ---------------------------------------------------------------- what the README says
def test_the_present_wall_has_two_passes_and_no_hole():
    now = WALLS["as_is"]
    assert now["passes_at_z_1.8"] == 2 and now["layers_with_a_hole"] == 0 and now["layers_where_the_beads_do_not_touch"] == 0
    assert WALLS["thin_wall_on"]["layers_with_a_hole"] > 0
    assert WALLS["add_0.20"]["layers_where_the_beads_do_not_touch"] > 0 and WALLS["add_0.20"]["braid_to_wall_mm"]["least"] < 0


def test_the_slot_wall_is_not_what_holds_the_line():
    run = {(r["sample"], r["case"]): r for r in PULL["elastic"]}
    top = lambda r, q: max(z[q] for z in r["peaks"].values() if z)
    for case in (study.CLAMPED["name"], study.BOTTLE["name"]):
        whole, gone = run["index", case], run["index_no_wall", case]
        assert whole["pull_through_the_slot_wall_N"] < 0.1 * study.WORK
        for q in ("layers_pulled_apart_MPa", "layers_slid_MPa"):
            assert top(gone, q) < 1.1 * top(whole, q)
    weak, whole = run["index_weak", study.CLAMPED["name"]], run["index", study.CLAMPED["name"]]
    assert top(weak, "layers_pulled_apart_MPa") > 3 * top(whole, "layers_pulled_apart_MPa")


def test_plate_holds_the_samples_and_no_gcode():
    path = build.HERE / "plate/samples.3mf"
    with zipfile.ZipFile(path) as z:
        assert not [n for n in z.namelist() if "gcode" in n]
    meshes = passage.project_meshes(path)
    assert set(meshes) == set(build.SAMPLES) and PULL["sample_plate_checks_pass"]
    for n in build.SAMPLES:
        passage.on_bed(meshes[n], build.HERE / PARTS[n]["stl"])


# ---------------------------------------------------------------- the judge
def card(**change):
    """A clean set of readings. change: {"index 2": {...}} edits one row."""
    rows = []
    for r in screen.blank():
        weak = r["sample"] == "index_weak"
        row = {k: "" for k in screen.FIELDS} | {"sample": r["sample"], "print": str(r["print"]), "largest_held_g": "1225" if weak else "2450",
                                                "broke_at_g": "1500" if weak else "", "what_broke": "lip" if weak else "nothing", "marks_before": "none"}
        if not weak:
            row |= {"hold_mm_start": "10.0", "hold_mm_end": "10.1", "hold_hours": "24", "photo_repeat_mm": "0.1"}
        rows.append(row | change.get(f"{r['sample']} {r['print']}", {}))
    return rows


def test_clean_card_passes_and_claims_no_strength():
    verdict, why, facts = screen.judge(card())
    assert verdict == "SCREEN PASSED" and not why
    assert facts["still_possible_bad_share"] == 0.22


@pytest.mark.parametrize("row, change", [
    ("index 2", {"largest_held_g": "2000", "broke_at_g": "2250", "what_broke": "layers"}),
    ("little 1", {"hold_mm_end": "10.5"}),
    ("ring 3", {"marks_before": "white line at the lip"}),
    ("middle 1", {"largest_held_g": "510", "broke_at_g": "810", "what_broke": "lip", "hold_hours": ""}),
])
def test_one_bad_sample_rejects(row, change):
    assert screen.judge(card(**{row: change}))[0] == "REJECT"


@pytest.mark.parametrize("change", [
    {"index_weak 1": {"largest_held_g": "2450", "broke_at_g": "", "what_broke": "nothing"}},  # cannot see a bad lip
    {"line_only 2": {"largest_held_g": "1750", "broke_at_g": "2000", "what_broke": "knot"}},
    {"ring 1": {"largest_held_g": "1750", "broke_at_g": "2000", "what_broke": "line"}},
    {"index 1": {"hold_hours": "2"}},
    {"index 1": {"photo_repeat_mm": "0.4"}},
    {"index 1": {"largest_held_g": "3000"}},
    {"middle 3": {"largest_held_g": ""}},
    {"index 3": {"largest_held_g": "2250"}},  # stopped early without a break
])
def test_a_broken_method_gives_no_result(change):
    assert screen.judge(card(**change))[0] == "NO RESULT"


def test_a_missing_or_doubled_row_gives_no_result():
    rows = card()
    assert screen.judge(rows[:-1])[0] == "NO RESULT"
    assert screen.judge([*rows, rows[3]])[0] == "NO RESULT"


def test_blank_card_matches_the_file_and_the_weights_match_the_loads():
    with open(build.HERE / "readings.csv", newline="") as f:
        rows = list(csv.DictReader(f))
    assert [(r["sample"], r["print"]) for r in rows] == [(r["sample"], str(r["print"])) for r in screen.blank()]
    assert screen.judge(rows)[0] == "NO RESULT"
    assert screen.WORK == study.WORK and 0 <= screen.HOLD_G - screen.grams(screen.WORK) < 5
    assert 0 <= screen.STEPS[-1] - screen.grams(screen.FLOOR) < 10
