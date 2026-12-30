"""python -m pytest -q test_equalizer.py   (a few seconds)"""

import csv
import json
from pathlib import Path

import numpy as np
import pytest
import trimesh

import balance as m
import card
import equalizer as e
import simulate

HERE = Path(__file__).resolve().parent


def test_virtual_work_matches_force_balance():
    for assist, main in ((4, 11), (10, 27), (13, 23)):
        s, h = m.solve(assist, main), 1e-4
        da = (m.solve(assist + h, main)["drum"] - s["drum"]) / h
        db = (m.solve(assist, main + h)["drum"] - s["drum"]) / h
        f = 11.7
        t = m.pull(f * m.SPLIT, f * (1 - m.SPLIT), mu=0, drag=0)
        assert f * m.SPLIT == pytest.approx(t * da, rel=1e-6)
        assert f * (1 - m.SPLIT) == pytest.approx(t * db, rel=1e-6)


@pytest.mark.parametrize("name", simulate.CASES)
def test_spring_model(name):
    r = simulate.sweep(**simulate.CASES[name])
    whole = r[:, 10:].sum(1) == 0
    assert r[:, 8].max() <= m.PIN_TARGET["assist"] and r[:, 9].max() <= m.PIN_TARGET["main"]
    if "seized" not in name:
        lit = whole & (r[:, 8] > 1)
        assert np.allclose(r[lit, 8] / r[lit, 8:10].sum(1), m.SPLIT, atol=1e-3)
        after = r[~whole]
        assert len(after) and after[:, 9].max() < 0.5          # the other tendon unloads too


def test_saved_report_passes_and_is_current():
    rep = json.loads((HERE / "report.json").read_text())
    assert all(rep["checks"].values()), rep["checks"]
    assert json.loads((HERE / "interface.json").read_text()) == json.loads(json.dumps(e.interface()))


def test_stls_are_current_and_watertight():
    want = {f"standard/{n}": s for n, s in e.print_parts().items()} | {f"mirrored/{n}": s for n, s in e.print_parts().items()}
    want |= {f"links/{n}": s for n, s in e.link_parts().items()} | {"bench_bracket": e.bracket()}
    assert {str(p.relative_to(HERE / "stl"))[:-4] for p in (HERE / "stl").rglob("*.stl")} == set(want)
    for n, s in want.items():
        mesh = trimesh.load(HERE / f"stl/{n}.stl")
        assert mesh.is_watertight and mesh.body_count == 1, n
        assert mesh.volume == pytest.approx(s.Volume(), rel=0.004), n


def test_plates():
    rows = json.loads((HERE / "slicing.json").read_text())["jobs"]
    assert len(rows) == 6 and all(all(r["checks"].values()) for r in rows.values())
    assert all((HERE / f"plates/{n}.3mf").exists() for n in rows)


def test_card_accepts_good_and_rejects_bad(tmp_path):
    good = dict(groove_ground_mm=22.3, groove_input_mm=10.9, groove_main_mm=22.25, groove_assist_mm=14.75, travel_ratio=1.5, lift_g=835,
                lower_g=790, tilt_main_g=35, tilt_assist_g=50, weakest_part_N=26, assist_work_N=7.4, main_work_N=4.9,
                proof_assist_g=950, proof_main_g=630)
    good |= {f"break_assist_{i}_N": 10.3 + 0.1 * (i % 4) for i in range(1, 11)} | {f"break_main_{i}_N": 8.3 + 0.1 * (i % 4) for i in range(1, 11)}
    assert all(p for _, p, _ in card.judge(good))
    for bad in (dict(break_assist_3_N=13.5), dict(break_main_2_N=5.0), dict(lift_g=950), dict(weakest_part_N=18), dict(proof_assist_g=700),
                dict(break_assist_1_N=""), dict(weakest_part_N="")):
        assert not all(p for _, p, _ in card.judge(good | bad)), bad
    rows = list(csv.DictReader((HERE / "setup_template.csv").open()))
    assert set(good) <= {r["field"] for r in rows}
