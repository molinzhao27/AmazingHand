"""python -m pytest -q test_wrist.py     (from this folder)"""

import json
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import parts as p  # noqa: E402
import route as r  # noqa: E402

C = r.load()


def test_ten_commands_and_the_old_ports():
    ports = json.loads((p.HERE.parents[1] / "assembly/hand_10.json").read_text())["wrist_ports_xz_mm"]
    assert {v["command"] for v in C["lines"].values()} == set(ports)
    assert all(C["lines"][n]["wrist_xz"] == xz and C["lines"][n]["stop_y"] == -2.5 for n, xz in ports.items())
    assert {n: C["lines"][n]["wrist_xz"] + [C["lines"][n]["stop_y"]] for n in p.wrist_names(C)} == {
        "index_assist": [-6.1, -3.6, 8.7], "middle_assist": [-2.7, -3.6, 8.7], "ring_assist": [2.7, -3.6, 8.7], "little_assist": [6.1, -3.6, 8.7]}


def test_same_fan_as_the_budget_study():
    from shopping.budget import motion
    old, new = motion.routes()[0], r.table(C)
    for n in ("thumb_side", "index_side", "middle_side", "thumb_flex", "ring_side", "little_side"):
        assert new[n]["tube_mm"] == pytest.approx(old[n]["tube_mm"], abs=0.02)
        assert new[n]["wrap_deg"] == pytest.approx(old[n]["wrap_deg"], abs=0.01)


def test_cut_length_reaches_both_stops():
    for n, row in C["lines"].items():
        q = r.path(C, n)
        assert q[0, 1] == -371 and q[-1, 1] == row["stop_y"]
        assert np.allclose(q[0, [0, 2]], row["rack_xz"]) and np.allclose(q[-1, [0, 2]], row["wrist_xz"])


def test_a_collision_is_seen():
    assert r.gaps(C)[0][0] > 1
    assert r.gaps(r.changed(C, turn_deg=90))[0][0] < 0
    assert r.gaps(r.changed(C, **{"lines.ring_assist.wrist_xz": [6.1, -3.6]}))[0][0] < 0


def test_new_coordinates_move_the_parts():
    k = r.changed(C, **{"rack.x_offset": -20.0, "rack.mount_below_line": 10.0, "lines.little_flex.rack_xz": [105.0, 3.3]})
    made, holes = p.build(k)
    old, _ = p.build(C)
    a, b = (m["breakout_right"].BoundingBox() for m in (made, old))
    assert a.xmin == pytest.approx(b.xmin - 20) and a.zmin == pytest.approx(-10)
    assert set(holes) == {"comb_rear", "comb_middle", "comb_front", "breakout_left", "breakout_right"}
    for n in ("index_flex", "little_flex", "ring_assist"):
        tube = p.tube_solid(k, n)
        assert all(tube.intersect(s).Volume() < 1e-3 for name, s in made.items() if name.startswith(("comb", "breakout")))


def test_bad_inputs_stop():
    with pytest.raises(ValueError, match="rub on the deck"):
        p.comb(r.changed(C, **{"rack.mount_below_line": 7.0}), "front")
    broken = r.changed(C, **{"combs.at": {"front": 0.8, "rear": 0.4}})
    path = Path(__file__).with_name("_bad.json")
    try:
        path.write_text(json.dumps(broken))
        with pytest.raises(ValueError, match="order"):
            r.load(path)
    finally:
        path.unlink()


def test_overload_model_does_not_hang_on_one_layout():
    """Neighbouring outer tubes bow in jumps, so the layout must also pass a little to either side."""
    from concurrent.futures import ProcessPoolExecutor
    import check
    names = ("little_side", "ring_side", "little_flex")  # the thumb side mirrors the first two
    sets = [r.changed(C, **{"combs.at": {"rear": 0.45, "middle": m, "front": f}}) for m, f in ((0.64, 0.84), (0.68, 0.88))]
    with ProcessPoolExecutor(6) as pool:
        runs = list(pool.map(check.loaded_tube, [(c, n, (12.0,), 600.0) for c in sets for n in names]))
    for i, c in enumerate(sets):
        q = {n: check.fine(v[12.0]["tube"]) for n, v in runs[3 * i:3 * i + 3]}
        assert r.gaps(c, q)[0][0] > 0.5


def test_files_are_current():
    saved = json.loads((p.HERE / "interface.json").read_text())
    assert saved["tubes"] == json.loads(json.dumps(r.table(C)))
    for n, s in p.build(C)[0].items():
        assert saved["parts"][n]["solid_petg_g"] == round(s.Volume() / 1000 * p.b.PETG, 1)
