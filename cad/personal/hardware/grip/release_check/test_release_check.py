"""python -m pytest -q test_release_check.py      invented readings only. None of these are measurements."""

import copy
import csv
import json
import subprocess
import sys

import pytest

import limits as L
import sheets as S

HERE = L.HERE


# ------------------------------------------------------------------ the calculation
def test_report_is_current():
    assert json.loads((HERE / "report.json").read_text()) == json.loads(json.dumps(L.report()))


def test_corners_agree_with_the_equalizer():
    """Same corners as ../equalizer/check.py, which did not include the rubber strand."""
    t = L.data("equalizer/report.json")["tolerance"]
    assert max(12 * k[0] * k[1] for k in L.corners()[0]) == pytest.approx(t["at_12N_drum_pull"]["assist_max_N"], abs=2e-3)
    assert max(12 * k[0] * k[2] for k in L.corners()[0]) == pytest.approx(t["at_12N_drum_pull"]["main_max_N"], abs=2e-3)
    assert max(k[1] for k in L.corners()[0]) == pytest.approx(t["assist_share"][1], abs=1e-3)


def test_source_limits_have_not_moved():
    assert L.CAP == {"main": 8.0, "assist": 5.0, "thumb": 8.0} and L.CEILING == 12.0 and L.OVER == 1.25
    assert "8 N on the line or 5 N at the fingertip" in (L.HW / "START.md").read_text()
    assert "5 N (500 g) on the assist line" in (L.GRIP / "first_print/README.md").read_text()
    p = L.predicted()
    assert (p["long"], p["thumb"]) == (8.75, 5.75) and len(L.tubes()) == 14 and len(S.DRIVES) == 10
    assert {(t["command"], int(t["lane"])) for t in L.tubes().values()} == set(S.DRIVES)
    assert L.controller() == {"motors": 10, "motors_with_limits": 0, "limits_force": False}


def test_provisional_pull_keeps_every_cap_in_every_corner():
    p = L.provisional()
    hi = L.corners()[0]
    for f in L.FINGERS:
        cap = {"assist": 5 * L.carries(f + "_assist"), "main": 8 * L.carries(f + "_flex")}
        q = p[f + "_flex"]
        assert q["first"] < q["stop"] < 8.75
        for k in ("assist", "main"):
            assert L.branch(q["stop"], k) <= cap[k]
            assert L.branch(q["linked"], k) * L.OVER * L.SCATTER <= cap[k]
        assert L.branch(q["stop"] + 0.1, "assist") > cap["assist"]             # not needlessly low
        assert max(k[0] for k in hi) * q["first"] + L.EXTRA <= cap["assist"]
    assert all(p[s]["stop"] == 0 for s in L.SPREADS)


def test_main_findings():
    o = L.outputs()
    assert all(o[f + "_assist"]["working_N"] > 5 and o[f + "_assist"]["verdict"].startswith("impossible") for f in L.FINGERS)
    assert o["thumb_flex"]["verdict"].startswith("too narrow")
    assert not L.link_reach()["lead_fits_assist_cap"]
    w = L.without_caps()
    assert w["assist_as_drawn"]["ok"] and not w["assist_worst_unit"]["ok"]
    assert L.failures()["tendon_when_that_drum_link_parts_pulley_stuck_N"] > L.CEILING


# ------------------------------------------------------------------ the sheets
def good():
    d = {r["drive"]: {k: str(v) for k, v in r.items()} for r in S.blank_drives()}
    o = {r["output"]: {k: str(v) for k, v in r.items()} for r in S.blank_outputs()}
    for n, r in d.items():
        r["motor_unplugged"] = "yes"
        if n in L.SPREADS:
            r |= {"finger_lock_in": "yes", "spread_line_slack": "yes"}
        else:
            r["planned_stop_g"] = "340"
        if n in S.LONG:
            r["pulleys_free"] = "yes"
            r["planned_stop_g"] = "200"
    for n, r in o.items():
        if n not in L.SPREADS:
            r |= {"hang_g": "500", "lift_g": "510", "lower_g": "490"}
    for n in L.THUMB:
        o[n] |= {"weakest_part_N": "26", "link_type": "loop"} | {b: str(4.9 + 0.05 * (i % 3)) for i, b in enumerate(S.BREAKS)}
    unit = {"date": "x", "link_type": "lead", "lot": "x", "tongue_assist_mm": "1.0", "tongue_main_mm": "1.0", "groove_ground_mm": 22.3, "groove_input_mm": 10.9, "groove_main_mm": 22.3,
                "groove_assist_mm": 14.7, "travel_ratio": 1.5, "lift_g": 835, "lower_g": 790, "tilt_main_g": 35, "tilt_assist_g": 50, "weakest_part_N": 26, "assist_work_N": 2.6,
                "main_work_N": 1.85, "proof_assist_g": 332, "proof_main_g": 236}
    unit |= {f"break_{k}_{i}_N": (3.55 if k=="assist" else 4.45) + 0.03 * (i % 4) for k in ("assist", "main") for i in range(1, 11)}
    return d, o, {f: {"serial": S.card.UNITS[f]} | {k: str(v) for k, v in unit.items()} for f in L.FINGERS}


def test_blank_sheets_are_current_and_never_pass():
    for name, cols, rows in (("drives", S.D_COLS, S.blank_drives()), ("outputs", S.O_COLS, S.blank_outputs())):
        with (HERE / f"{name}_blank.csv").open(newline="") as f:
            r = csv.DictReader(f)
            assert r.fieldnames == cols
            assert list(r) == [{k: str(v) for k, v in q.items()} for q in rows]
    res = S.check(HERE / "drives_blank.csv", HERE / "outputs_blank.csv", L.GRIP / "equalizer/setup_template.csv")
    assert {v[0] for v in res.values()} == {"BLANK"}
    run = subprocess.run([sys.executable, HERE / "sheets.py", "check", HERE / "drives_blank.csv", HERE / "outputs_blank.csv"], capture_output=True, text=True, timeout=60, check=False)
    assert run.returncode == 1 and "Not ready" in run.stdout


def test_good_set_is_ready_then_done():
    d, o, c = good()
    res = S.judge(d, o, c)
    assert {v[0] for v in res.values()} == {"READY"}, res
    for n in d:
        if n not in L.SPREADS:
            d[n] |= {"peak_g": d[n]["planned_stop_g"], "fingertip_g": "150"}
    res = S.judge(d, o, c)
    assert all(res[n][0] == ("READY" if n in L.SPREADS else "DONE") for n in d), res
    assert all(v[1] / 1000 * 9.81 <= L.provisional()[n]["stop"] for n, v in res.items())


# sheet, row, changed cells, drive that must stop, words that must appear
FAULTS = [
    ("d", "index_flex", {"motor_unplugged": ""}, "index_flex", "unplugged"),
    ("d", "index_flex", {"motor_unplugged": "no"}, "index_flex", "unplugged"),
    ("d", "middle_flex", {"planned_stop_g": "890"}, "middle_flex", "over the limit"),       # 8.75 N, the study's input
    ("d", "little_flex", {"planned_stop_g": "400"}, "little_flex", "over the limit"),       # fine for index, not here
    ("d", "ring_flex", {"planned_stop_g": "3.4"}, "ring_flex", "newtons"),
    ("d", "ring_flex", {"planned_stop_g": "nan"}, "ring_flex", "no planned stop"),
    ("d", "ring_flex", {"planned_stop_g": "-340"}, "ring_flex", "no planned stop"),
    ("d", "ring_flex", {"pulleys_free": "no"}, "ring_flex", "pulleys"),
    ("d", "index_flex", {"peak_g": "520", "fingertip_g": "100"}, "index_flex", "went over"),
    ("d", "index_flex", {"peak_g": "340"}, "index_flex", "fingertip"),
    ("d", "thumb_flex", {"peak_g": "340", "fingertip_g": "560"}, "thumb_flex", "fingertip over"),
    ("d", "index_side", {"finger_lock_in": "no"}, "index_side", "lock"),
    ("d", "index_side", {"finger_lock_in": "no"}, "index_flex", "index_side is not ready"),
    ("d", "ring_side", {"spread_line_slack": "no"}, "ring_side", "slack"),
    ("d", "little_side", {"planned_stop_g": "700"}, "little_side", "never pull"),
    ("d", "little_side", {"peak_g": "700"}, "little_side", "never pull"),
    ("d", "thumb_side", {"lane": "4"}, "thumb_side", "label"),
    ("o", "middle_side", {"break_1_N": "9.6"}, "middle_side", "passive"),
    ("o", "little_assist", {"lift_g": "480", "lower_g": "530"}, "little_assist", "Swapped"),
    ("o", "little_assist", {"hang_g": "4.9", "lift_g": "5.2", "lower_g": "4.7"}, "little_assist", "newtons"),
    ("o", "index_flex", {"lift_g": "700"}, "index_flex", "Clear it"),
    ("o", "index_assist", {"lower_g": ""}, "index_flex", "not measured"),
    ("o", "index_assist", {"lower_g": "300"}, "index_flex", "over the limit"),              # sticky tube lowers the limit
    ("o", "index_assist", {"break_1_N": "10"}, "index_flex", "equalizer card"),
    ("o", "thumb_flex", {"weakest_part_N": ""}, "thumb_flex", "weakest"),
    ("o", "thumb_flex", {"weakest_part_N": "8"}, "thumb_flex", "too long"),
    ("o", "thumb_flex", {"break_4_N": ""}, "thumb_flex", "ten break"),
    ("o", "thumb_flex", {"break_4_N": "2.1"}, "thumb_flex", "too early"),
    ("o", "thumb_flex", {"break_4_N": "11.5"}, "thumb_flex", "too long"),
    ("o", "thumb_flex", {"link_type": "string"}, "thumb_flex", "loop or magnet"),
    ("c", "index", {f"break_assist_{i}_N":"6.0" for i in range(1,11)}, "index_flex", "after tube drag"),
    ("c", "index", {f"break_main_{i}_N":"8.2" for i in range(1,11)}, "index_flex", "after tube drag"),
    ("c", "index", {"break_assist_2_N":"inf"}, "index_flex", "nonfinite"),
    ("c", "index", {"main_work_N":"1.4", "proof_main_g":"180"}, "index_flex", "too low for this drum stop"),
    ("d", "thumb_flex", {"peak_g":"350","fingertip_g":"150"}, "thumb_flex", "planned stop"),
    ("c", "index", {"break_assist_3_N": "14"}, "index_flex", "highest break"),
    ("c", "index", {"break_main_3_N": "2"}, "index_flex", "above the floor"),
    ("c", "index", {"tilt_main_g": ""}, "index_flex", "balance test incomplete"),
    ("c", "index", {"weakest_part_N": ""}, "index_flex", "ceiling"),
    ("c", "index", {"assist_work_N": "1.5", "proof_assist_g": "192"}, "index_flex", "too low for this drum stop"),
    ("c", "little", {"tilt_assist_g": "400"}, "little_flex", "tilts"),
]


@pytest.mark.parametrize("sheet,row,cells,drive,words", FAULTS)
def test_planted_faults(sheet, row, cells, drive, words):
    drive = {"little_assist": "little_flex"}.get(drive, drive)
    clean = good()
    bad = copy.deepcopy(clean)
    bad["doc".index(sheet)][row].update(cells)
    assert bad != clean
    before, after = S.judge(*clean), S.judge(*bad)
    assert before[drive][0] == "READY"
    assert after[drive][0] == "HOLD" and any(words in b for b in after[drive][2]), after[drive]
    hit = {drive, L.tubes().get(row, {}).get("command", row), row.replace("_side", "_flex")}
    assert all(after[n] == before[n] for n in after if n not in hit)                 # and nothing else changes


def test_missing_card_and_worse_unit():
    d, o, c = good()
    assert all(S.judge(d, o, {})[n][0] == "HOLD" for n in S.LONG)
    c["index"]["lower_g"] = "560"                                                      # sticky unit: far more tendon pull per drum newton
    assert S.judge(d, o, c)["index_flex"][1] < S.judge(*good())["index_flex"][1]


def test_magnet_sheet(tmp_path):
    d, o, c = good()
    o["thumb_flex"] |= {"link_type": "magnet"} | dict.fromkeys(S.BREAKS, "")
    path = tmp_path / "pulls.csv"

    def pulls(module, force):
        path.write_text("module,bolt_flats,recess_mm,tab_position_mm,release_n,note\n" + "".join(f"{module},10,,{p},{force + 0.1 * i},\n" for p in (0, 18, 36) for i in range(4)))
        return S.judge(d, o, c, path)["thumb_flex"]

    assert pulls(4, 5.5)[0] == "READY"
    assert "too late" in str(pulls(4, 8.5))
    assert "too early" in str(pulls(4, 3.0))
    assert pulls(1, 5.5)[0] == "HOLD"                                                  # another lane's module
    assert "--magnet" in str(S.judge(d, o, c)["thumb_flex"])


@pytest.mark.parametrize("change", ["drop", "twice", "swap", "header", "extra"])
def test_broken_files_are_refused(tmp_path, change):
    lines = (HERE / "drives_blank.csv").read_text().splitlines()
    if change == "drop":
        lines.pop(3)
    elif change == "twice":
        lines[3] = lines[2]
    elif change == "swap":
        lines[2], lines[3] = lines[3], lines[2]
    elif change == "header":
        lines[0] = lines[0].replace("peak_g", "peak_N")
    else:
        lines[2] += ",1"
    p = tmp_path / "d.csv"
    p.write_text("\n".join(lines) + "\n")
    with pytest.raises(ValueError):
        S.check(p, HERE / "outputs_blank.csv")


def test_swapped_card_columns_are_refused(tmp_path):
    rows = [r.split(",") for r in (L.GRIP / "equalizer/setup_template.csv").read_text().splitlines()]
    p = tmp_path / "card.csv"
    p.write_text("\n".join(",".join([r[0], r[2], r[1], *r[3:]] if i else r) for i, r in enumerate(rows)) + "\n")
    with pytest.raises(ValueError, match="serial"):
        S.read_cards(p)
