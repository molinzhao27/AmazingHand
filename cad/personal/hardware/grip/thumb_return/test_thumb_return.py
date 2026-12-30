"""timeout 60 python -m pytest -q test_thumb_return.py     needs no part cache"""

import hashlib
import json

import judge
import mujoco
import numpy as np
import pytest
import replay
import tune

BENCH = tune.TAUT_BENCH
SAVED = {k: json.loads((tune.HERE / f"{k}.json").read_text()) for k in ("report", "replay", "grip_check")}


def test_geometry_still_belongs_to_this_hand():
    for path, sha in tune.GEO["sources_sha256"].items():
        assert hashlib.sha256((tune.GRIP.parents[1] / path).read_bytes()).hexdigest() == sha, path


def test_line_agrees_with_the_travel_and_upright_studies():
    line = json.loads((tune.HW / "wear/travel.json").read_text())["lines"]
    for name, i in (("rest", 0), ("clear", -1)):
        p = line["thumb_side"]["poses"][name]
        assert [tune.ARM[i], np.degrees(tune.TURN[i])] == pytest.approx([p["moment_mm"][0], p["upstream_deg"][0]], abs=2e-3)
    assert tune.GEO["line_in_mm"][-1] == pytest.approx(line["thumb_side"]["stroke_mm"], abs=1e-3)
    # leverage has to equal line taken in per radian
    assert np.gradient(tune.GEO["line_in_mm"], np.radians(tune.SWING))[1:-1] == pytest.approx(tune.ARM[1:-1], rel=0.01)


@pytest.mark.parametrize("way", list(replay.UP))
def test_gravity_agrees_with_mujoco(way):
    m = mujoco.MjModel.from_xml_path(str(replay.DYN / "trimmed.xml"))
    d = mujoco.MjData(m)
    m.opt.gravity[:] = np.array(replay.UP[way]) * tune.G
    j = m.joint("thumb_side")
    for i in (0, 6, 12):
        mujoco.mj_resetDataKeyframe(m, d, 0)
        d.qpos[j.qposadr[0]] = np.radians(tune.SWING[i])
        mujoco.mj_forward(m, d)
        assert -d.qfrc_bias[j.dofadr[0]] * 1000 == pytest.approx(tune.DOWN[way][i], abs=0.15)  # pads are not in that model


def test_cord_passes_the_current_parts_and_a_fat_one_does_not():
    fit = tune.GEO["cord"]["fit"]
    assert fit["1.0 mm"]["worst_overlap_mm3"] == 0 and fit["2.2 mm"]["worst_overlap_mm3"] > 1


def test_statics_without_friction_is_plain_leverage():
    free = dict(mu=0.0, pin=0.0, rim=0.0, fade=0.0, drag=0.0)
    two = 2 * tune.strand(1.0, 1.0, free)
    assert tune.desk_pull(two, free, 0 * tune.ARM) * tune.ARM == pytest.approx(2 * tune.CORD_ARM)
    assert tune.homeward(two, free, 0 * tune.ARM) == pytest.approx(2 * tune.CORD_ARM)
    for k in tune.CASES.values():  # friction always costs, both ways
        assert (tune.strand(1.2, 1.35, k) > tune.strand(1.2, 1.35, k, back=True)).all()
        assert (tune.homeward(two, k, tune.DOWN[BENCH]) < tune.homeward(two, free, tune.DOWN[BENCH])).all()


def test_report_is_current():
    assert json.loads(json.dumps(tune.rounded(tune.report()))) == SAVED["report"]


def test_the_claim_and_its_limits():
    r = SAVED["report"]
    bench = r["each_way_up"][BENCH]
    assert bench["likely"]["desk_N"] < 2.7 and bench["bad"]["desk_N"] < tune.LIMIT
    assert all(v["likely"]["homeward_Nmm"] > tune.SPARE for v in r["each_way_up"].values())
    assert bench["bad"]["homeward_Nmm"] < 0 and not r["window"][BENCH]["bad"]["works"]  # said openly in the README
    assert all(v["homeward_Nmm"] > 0 for k, v in r["one_bad_value"].items() if k != "all of them")
    assert min(v["desk_N"] for v in r["today"]["guide_2N_per_strand"].values()) > tune.LIMIT
    assert r["upright"]["bad"]["g_needed_this_setting"] < 400 < 1000 * tune.LIMIT / tune.G


def test_replay_is_current():
    out = {(r["case"], r["friction"], r["way_up"]): r for r in SAVED["replay"]["runs"]}
    again = replay.run(("chosen cord", "cord", "likely", BENCH, {}))
    assert json.loads(json.dumps(again)) == out["chosen cord", "likely", BENCH]
    assert again["all_poses_within_1p5_deg"] and again["end_deg"] == pytest.approx(0, abs=0.05) and again["highest_desk_N"] < tune.LIMIT
    assert out["assumed spring", "likely", BENCH]["full_swing_deg"] < 1
    assert out["chosen cord", "bad", BENCH]["end_deg"] > 1


def test_grip_runs_start_from_the_committed_study():
    old, light = SAVED["grip_check"]["runs"][:2]
    ref = next(r for r in json.loads((tune.GRIP / "study/vertical.json").read_text()) if r["name"] == "traction study" and r["friction"] == "nominal"
               and r["settings"] == {"palm_backing_mm": 1.0, "mu": 1.2})
    assert old["max_travel_mm"] == pytest.approx(ref["max_travel_mm"], abs=1e-3)
    assert light["screen"] and light["max_travel_mm"] == pytest.approx(old["max_travel_mm"], abs=0.02)


# ------------------------------------------------------------------ the hand test
GOOD = {"cord_long_mm": "121", "cord_back_g": "110", "tails_g": "245", **{f"out_{i}_g": "290" for i in range(1, 6)}, "reached_seat": "yes",
        "home_of_10": "10", "home_with_coin": "10", "home_next_day_of_10": "10", "glove_out_g": "", "glove_reached_seat": "", "glove_home_of_10": ""}
WORN = {"glove_out_g": "370", "glove_reached_seat": "yes", "glove_home_of_10": "10"}


def test_good_readings_pass():
    assert judge.judge(GOOD)["bare_hand"] == "pass" and judge.judge(GOOD)["glove"] == "not tested"
    assert judge.judge(GOOD | WORN)["glove"] == "pass"


@pytest.mark.parametrize("fault", [{"cord_long_mm": "112"}, {"cord_back_g": "95"}, {"out_3_g": "400"}, {"out_3_g": ""}, {"out_3_g": "2.9"}, {"out_1_g": "nan"},
                                   {"reached_seat": "no"}, {"reached_seat": ""}, {"home_of_10": "9"}, {"home_with_coin": "0"}, {"home_next_day_of_10": ""}, {"tails_g": ""}])
def test_each_bad_reading_fails(fault):
    out = judge.judge(GOOD | WORN | fault)
    assert out["bare_hand"] == "fail" and out["glove"] != "pass"


@pytest.mark.parametrize("fault", [{"glove_out_g": "400"}, {"glove_out_g": ""}, {"glove_reached_seat": "no"}, {"glove_home_of_10": "9"}])
def test_bad_glove_fails_alone(fault):
    out = judge.judge(GOOD | WORN | fault)
    assert out["bare_hand"] == "pass" and out["glove"].startswith("fail")


def test_advice_points_the_right_way():
    say = lambda f: " ".join(judge.judge(GOOD | f)["next"])  # noqa: E731
    assert "Tighten to about 270" in say({"home_of_10": "7"})
    assert "Loosen to about 220" in say({"out_2_g": "395"})
    assert "No setting" in say({"out_2_g": "395", "home_of_10": "7"})
    assert "Reduce friction" in say({"home_of_10": "7", "tails_g": "300"})
    assert "4 N" in say({"out_2_g": "410"})


def test_blank_sheet_is_held(tmp_path):
    judge.blank(tmp_path / "x.csv")
    assert judge.main([str(tmp_path / "x.csv")]) == 2
