"""Integration checks for the revised hand, run from cad/personal."""

import json
import zipfile
from collections import Counter
from hashlib import sha256
from pathlib import Path

import numpy as np
import pytest
import trimesh as tm

from hardware.grip.kit.threading import samples, MAX_MOVEMENT

KIT = Path(__file__).parent
NAMES = {
    f"{digit}_{pull}"
    for digit in ("index", "middle", "ring", "little", "thumb")
    for pull in ("flex", "assist", "side")
    if (digit, pull) != ("thumb", "assist")
}


def report(name):
    return json.loads((KIT / (name + ".json")).read_text())


def test_installation():
    info = report("parts")
    items = info["parts"]
    assert Counter(x["group"] for x in items.values()) == {
        "link": 14,
        "pin": 14,
        "steel": 37,
        "carrier": 8,
        "frame": 1,
        "foam": 19,
    }
    assert items["palm_10"]["part_stl"] == "kit/print/palm_14.stl"
    assert items["palm_core"]["part_stl"] == "pad/stl/palm_core_print.stl"
    assert len({p["part_stl"] for p in items.values() if "part_stl" in p}) == 23
    assert 8 < info["steel_envelope_g"] < 11
    step = report("step")
    assert step["rigid_solids"] == sum(p["group"] != "foam" for p in items.values())
    assert step["max_relative_difference_to_mesh"] < 0.001
    assert step["max_delta_mm3"] < 0.005
    assert step["max_center_error_mm"] < 0.001
    assert (
        (KIT / "right_hand_14.step")
        .read_bytes()
        .rstrip()
        .endswith(b"END-ISO-10303-21;")
    )


def test_plates_and_print_frames():
    info = report("parts")
    assigned = []
    for group, names in info["groups"].items():
        plate = report("plates/" + group)
        assert sorted(names) == sorted(plate["parts"])
        assigned.extend(names)
        with zipfile.ZipFile(KIT / "plates" / (group + ".3mf")) as z:
            assert z.testzip() is None
            assert not any(f.lower().endswith(".gcode") for f in z.namelist())
        for n in names:
            part = info["parts"]["palm_10" if n == "palm_14" else n]
            mesh = tm.load_mesh(KIT.parent / part["part_stl"])
            assert mesh.is_volume, n
            mesh.apply_transform(np.array(part["print_to_hand"]))
            assert np.allclose(mesh.center_mass, part["center_mm"], atol=0.075), n
            assert np.isclose(mesh.volume, part["volume_mm3"], rtol=0.004), n
    assert len(assigned) == len(set(assigned)) == 22


def test_geometry_and_loaded_replay():
    nominal = report("geometry")
    ref = KIT.parent.parent / "assembly" / "hand_10.step"
    assert sha256(ref.read_bytes()).hexdigest() == nominal["reference_sha256"]
    for key, count in (("free", 65), ("locked", 17)):
        pose = nominal[key]
        assert pose["positions"] == count and not pose["intersections"]
        assert min(a for a, _ in pose["bottle_gap_mm"]) > 1.5
    actual = report("loaded")
    assert actual["samples"] >= 17 and actual["hold_s"] >= 29.999
    assert actual["min_mm"] > 0.65
    assert min(actual["foam_room_mm"].values()) > 0.1
    assert not actual["non_bearing_collisions"] and not actual["rigid_stop_replay"]
    assert max([0.0] + [x["volume_mm3"] for x in actual["overlaps"].values()]) < 0.21


@pytest.mark.parametrize("name,n", [("free", 65), ("seated", 17), ("loaded", 17)])
def test_routing(name, n):
    routes = report(name + "_lines")
    assert routes["positions"] == n
    assert routes["outside_starts"] == n * 14
    assert not routes["misses"]
    assert routes["locked"] == (name != "free")
    assert routes["loaded"] == (name == "loaded")
    assert min(x["mm"] for x in routes["line_pairs"].values()) > 0.75
    if routes["loaded"]:
        assert set(routes["bottle"]) == NAMES
        assert min(x["mm"] for x in routes["bottle"].values()) > 1.5
    assert len(routes["lengths"]) == n
    for pose, lens in routes["lengths"].items():
        assert set(lens) == NAMES
        assert min(lens.values()) > 0
        for x in routes["path_corrections"][pose].values():
            assert x["passes"] and x["bound_mm"] >= 0
            assert 0 <= x["max_move_mm"] < min(0.17, MAX_MOVEMENT)


def test_polyline_coverage():
    pts = np.array(
        [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.004], [1.0, 1.0, 1.0]]
    )
    idx, t, p = samples(pts, step=0.05)
    assert set(idx) == {0, 1, 2}
    assert np.allclose(p, pts[idx] + t * (pts[idx + 1] - pts[idx]))
    assert np.max(np.linalg.norm(np.diff(p, axis=0), axis=1)) <= 0.05
    for k in set(idx):
        assert (t[idx == k][[0, -1], 0] == [0.0, 1.0]).all()


def test_embedded_start_fails_even_with_clear_samples():
    from types import SimpleNamespace
    from hardware.grip.kit.routing import outside

    # A distance to the nearest surface alone can look safe in the middle
    # of a large block. Test in world coordinates on a translated link.
    box = tm.creation.box([5.0, 5.0, 5.0])
    t = np.array([9.0, 1.0, 5.0])
    inv = np.eye(4)
    inv[:3, 3] = -t
    e = SimpleNamespace(
        parts=[("block", "link", 1, box)],
        lo=[box.bounds[0] + t],
        hi=[box.bounds[1] + t],
        inverse={1: inv},
    )
    outside(e, {"braid": [t + 3.0]})
    with pytest.raises(ValueError, match="begins inside"):
        outside(e, {"braid": [t]})
