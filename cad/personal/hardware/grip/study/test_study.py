"""Headless regressions for the free bottle, cable limits and load transfer."""

from dataclasses import replace
import json
from zipfile import ZipFile

import mujoco as mj
import numpy as np
import pytest
from hardware.grip.study import (
    contact as c,
    drives,
    hangers,
    retuned,
    saddle,
    split,
    vertical as v,
)
from hardware.grip.kit.routing import route
from hardware.wear.travel import evaluate


def read(stem):
    return json.loads((c.HERE / (stem + ".json")).read_text())


def test_portable_bottle_is_a_free_body():
    with ZipFile(c.HERE / "hold.zip") as z:
        m = mj.MjModel.from_xml_string(
            z.read("hold.xml").decode(),
            {k: z.read(k) for k in z.namelist() if k != "hold.xml"},
        )
    assert m.neq == m.nmocap == 0 and m.nu == 5
    h, foam, b = c.addresses(m)
    assert len(h) == 19 and len(foam) == 15 and m.nq == 41
    assert m.joint("free_object").type[0] == mj.mjtJoint.mjJNT_FREE
    assert m.body("bottle").mass[0] == pytest.approx(0.53)
    assert all(m.geom(i).name != "stand" for i in range(m.ngeom))
    d = mj.MjData(m)
    mj.mj_resetDataKeyframe(m, d, 0)
    np.testing.assert_allclose(d.ctrl, c.PRELOAD)
    start = d.qpos[b : b + 3].copy()
    mj.mj_step(m, d, nstep=400)
    assert d.time == pytest.approx(0.1)
    assert (
        np.isfinite(d.qpos).all()
        and not d.warning.number.any()
        and np.linalg.norm(d.qpos[b : b + 3] - start) < 0.002
    )


@pytest.mark.parametrize(
    "kw",
    [
        {"mass": 0},
        {"mu": -1},
        {"mu": np.nan},
        {"transfer_steps": 0},
        {"diameter_error_mm": -65},
        {"line_n_mm": -1},
        {"stop_inset_deg": 1.1},
        {"ceilings_n": (3.0,) * 4},
        {"ceilings_n": (9.0,) * 5},
        {"opposition_nmm": 20.0, "net_thumb_nmm": (25.0, 10.0)},
        {"net_thumb_nmm": (1.0, 2.0)},
    ],
)
def test_bad_parameters(kw):
    with pytest.raises(ValueError):
        c.scene(c.Case(**kw))


def test_unloaded_drop_and_numerical_controls():
    rows = {q["label"]: q["result"] for q in read("trials")}
    assert len(rows) == 59
    a = rows["nominal"]
    assert (
        a["screen"]
        and a["transfer_end_support_n"] < 1e-6
        and a["max_travel_mm"] == pytest.approx(1.67, abs=0.02)
    )
    assert abs(a["max_travel_mm"] - rows["half_timestep"]["max_travel_mm"]) < 0.02
    assert not any(
        rows[n]["screen"]
        for n in (
            "low_friction",
            "double_mass",
            "no_pull",
            "perfectly_smooth",
            "coupon_limit",
        )
    )
    empty = c.trial(c.Case(no_pull=True, seat_s=0), duration=0.2)
    assert (
        not empty["screen"]
        and empty["max_travel_mm"] > 30
        and max(empty["peak_drive_n"]) == 0
    )


def test_exact_tube_angles_and_no_double_counting():
    _, a, theta, _ = evaluate(route.kin(), v.FITS[0]["angles_deg"], "thumb_side")
    assert a[0] == pytest.approx(v.OPPOSITION_ARM, abs=1e-6)
    assert np.deg2rad(theta[0]) == pytest.approx(v.OPPOSITION_TURN, abs=1e-6)
    _, rig, pulls, fit, wrist = v.setup(saddle.TUNED)
    assert rig.pulley_gain == rig.pulley_eff == 1 and len(pulls) == 5
    for i, n in enumerate(c.DIGITS):
        assert pulls[i] == pytest.approx(
            wrist[n + "_flex"] + wrist.get(n + "_assist", 0.0)
        )
        np.testing.assert_allclose(
            fit["revised"][n]["wrap_rad"] + v.TRAY[n + "_flex"],
            v.FITS[0]["revised"][n]["wrap_rad"],
        )
    for wrong in [
        dict(),
        saddle.TUNED | {"thumb_side": 670},
        saddle.TUNED | {"ring_assist": 500},
    ]:
        with pytest.raises(ValueError):
            v.setup(wrong)


def test_physical_core_and_replay_guard():
    assert len(read("vertical")) == 49
    r = read("saddle/geometry")
    assert r["offset_mm"] == saddle.LIFT and r["face_mm"] == 2
    for name, count in (("free", 65), ("locked", 17)):
        assert not r[name]["intersections"] and r[name]["positions"] == count
    assert all(read("saddle/slice")["checks"].values())
    runs = read("saddle/replay")
    assert (
        not runs["balanced"]["rigid_stop_replay"]
        and runs["balanced"]["line_gaps"]["poses"] == 17
    )
    assert (
        min(g["mm"] for g in runs["balanced"]["line_gaps"]["after_allowances"].values())
        > 0.89
    )
    assert "middle_distal/middle_middle" in runs["at stop"]["rigid_stop_replay"]
    assert not runs["earlier stops"]["rigid_stop_replay"]


def test_desk_ceiling_enforced():
    r = read("drives")
    assert len(r) == len(list(drives.jobs())) == 44 and not any(x["screen"] for x in r)
    for row in r:
        ceiling = drives.caps(row["mode"])
        assert tuple(row["caps_n"]) == ceiling and np.all(
            np.array(row["peaks_n"]) <= np.array(ceiling) + 1e-6
        )
    m, _ = c.build(c.Case(ceilings_n=drives.caps("linked")))
    np.testing.assert_allclose(m.actuator_forcerange[:, 1], drives.caps("linked"))
    with pytest.raises(ValueError):
        c.trial(c.Case(ceilings_n=drives.caps("linked")), ctrl=c.PRELOAD)


def test_split_independently_reproduces_drum_limits():
    for scenario, k in (("manual", "stop"), ("linked", "linked")):
        assert [split.drum_limit(n, 0.6, scenario) for n in c.DIGITS[:4]] == list(
            drives.caps(k)[:4]
        )
    r = read("split")
    assert len(r) == len(list(split.jobs())) == 81
    assert sum(x["screen"] for x in r) == 3
    assert not any(x["screen"] and x["mode"] != "ideal" for x in r)
    assert min(x["max_travel_mm"] for x in r if x["mode"] == "linked") > 9


def test_return_alternative_and_sensitivity():
    a, case, _, _, _ = retuned.prepare("nominal", 5, 390)
    assert case.opposition_nmm is None and a["grams"]["thumb_side"] == 390
    expected, _ = drives.side_law(
        "likely",
        390 * 0.001 * c.G * float(v.ROUTES["thumb_side"]["share_nominal"]),
        5,
        tube_rad=0.0,
    )
    np.testing.assert_allclose(case.net_thumb_nmm, expected)
    with pytest.raises(ValueError):
        retuned.prepare("nominal", 0, 395)
    r = read("retuned")
    assert len(r) == len(list(retuned.cases())) == 30
    by = {
        x["label"]: x
        for x in r
        if x["friction"] == "nominal"
        and x["web_nmm"] == 5
        and x["grams"]["thumb_side"] == 390
        and x["settings"]["mu"] == 1.2
    }
    assert (
        by["thumb sweep"]["clear_and_held"]
        and by["thumb sweep"]["max_travel_mm"] < 1.11
    )
    assert not by["stock"]["clear_and_held"] and not by["double mass"]["clear_and_held"]


def test_real_hangers_are_passive_and_can_go_slack():
    model = hangers.Hangers(slack_mm=5.0)
    seat, m, _, _, k, w, _ = hangers.setup(model)
    assert m.nu == m.neq == m.nmocap == 0 and m.ntendon == 10 and seat.nmocap == 1
    assert m.nq == 51 and m.nv == 50
    d = mj.MjData(m)
    mj.mj_resetDataKeyframe(m, d, 0)
    mj.mj_forward(m, d)
    i = hangers.NAMES.index(model.error_line)
    assert d.ten_length[i] < m.tendon_lengthspring[i, 1]
    assert (k > 0).all() and np.all(w < hangers.LIMIT)
    assert m.joint("drop_index_flex").range[1] == pytest.approx(0.015)
    mj.mj_step(m, d, nstep=20)
    assert not d.warning.number.any()
    result = hangers.run(replace(model, slack_mm=0.0), seconds=0.05)
    assert not result["within_limits"] and result["simulated_s"] == pytest.approx(0.05)


def test_free_weight_results_and_stops():
    report = json.loads((c.HERE / "hangers.json").read_text())
    assert "independent weights" in report["scope"]
    result = report["results"]
    assert len(result) == len(list(hangers.jobs())) == 70

    def pair(**kw):
        cases = [
            r
            for r in result
            if r["settings"]
            == vars(hangers.Hangers(**kw, lower_pull=r["settings"]["lower_pull"]))
        ]
        assert len(cases) == 2
        return cases

    assert report["paired_pass"] == [
        a["within_limits"] and b["within_limits"]
        for a, b in zip(result[::2], result[1::2], strict=True)
    ]
    for r in pair():
        assert r["within_limits"] and 0.75 < r["transfer_peak_mm"] < 0.90
        assert 1 < r["max_travel_mm"] < 1.2 and r["transfer_end_support_n"] < 1e-5
        assert r["hanger_clearance_mm"] > 0
    for params in [
        dict(mu=0.8),
        dict(mass=1.06),
        dict(backing_mm=0.0),
        dict(slack_mm=-1.0),
        dict(mu=1.0, web_nmm=22.0),
    ]:
        assert not any(r["within_limits"] for r in pair(**params))
    assert all("middle_assist" in r["over_limit"] for r in pair(slack_mm=-1.0))
    assert pair(imp=32000.0)[1]["free_drift_mm"] < pair()[1]["free_drift_mm"]
    solids = json.loads((c.HERE / "hanger_replay.json").read_text())
    assert set(solids) == {"nominal", "lighter", "adverse", "lower"}
    assert all(
        row["samples"] == row["line_gaps"]["poses"] == 17 for row in solids.values()
    )
    assert (
        not solids["nominal"]["rigid_stop_replay"]
        and solids["nominal"]["min_mm"] > 0.80
    )
    assert solids["lower"]["travel_mm"] == pytest.approx(
        pair(mu=1.0)[1]["max_travel_mm"]
    )
    stops = json.loads((c.HERE / "limits.json").read_text())
    assert stops["joint"] == "middle_dip"
    assert stops["at_stop_mm3"] < 0.001 < stops["scan"][0]["volume_mm3"]
    assert stops["replays"]["hanger_replay adverse"]["clipped_mm3"] < 0.001
