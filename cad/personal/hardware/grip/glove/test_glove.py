"""python -m pytest -q test_glove.py      # about 15 s, one process. Needs the build cache for the geometry tests."""
import csv
import json
import math
import re

import numpy as np
import pytest
import trimesh as tm

import card
import cuff
import film
import fillers
import fit
import slip
from geometry import CAD, HERE, KIN, bodies, cut, fingerprint, girth, link, part, signed


def load(n):
    return json.loads((HERE / n).read_text())


# ---- film
def test_rubber_range_matches_published_300_percent_stress():
    for stress, e in ((2.5, "low"), (5.0, "nominal")):
        assert 3 * film.mu_from_300(stress) == pytest.approx(film.E_MPA[e], rel=0.02)
    assert film.E_MPA["high"] == pytest.approx(2 * 3 * film.mu_from_300(7.0), rel=0.02)


def test_film_never_pushes_and_scales_with_thickness():
    assert film.tension(-0.3, 0.12, 3.8) == 0
    assert film.tension(0.1, 0.24, 3.8) == pytest.approx(2 * film.tension(0.1, 0.12, 3.8))
    small = film.tension(1e-4, 1.0, 3.0, wide=False)
    assert small == pytest.approx(3e-4, rel=1e-3)  # E at small strain


def test_hoop_is_either_tight_or_loose():
    assert film.hoop(55, 50) == {"strain": pytest.approx(0.1), "spare_mm": 0, "fold_mm": 0}
    assert film.hoop(42, 50)["fold_mm"] == 4 and film.hoop(42, 50)["strain"] == 0


def test_bending_lengthens_the_back_and_shortens_the_palm():
    back, palm = film.finger_paths([40, 25, 24], [0, 90, 0], 5.5, 5.5)
    assert back == pytest.approx(89 + 5.5 * math.pi / 2) and palm == pytest.approx(89 - 11)
    m, *_ = film.closing_moment([40, 25, 24], [30, 40, 25], 5.5, 5.5, 80, 25, 0.12, 3.8)
    assert m > 0  # the glove opens the finger


# ---- hand
def test_girth_bridges_hollows():
    c = np.array([[0, 0], [4, 0], [4, 4], [2, 1], [0, 4]], float)
    assert girth(c) == pytest.approx(16)


def test_index_core_matches_the_earlier_fit_study():
    y = 0.6 * KIN.specs["index"].lengths[0]
    assert girth(cut(link(1), y)) == pytest.approx(41.6, abs=0.5)


def test_report_belongs_to_this_hand_and_these_fillers():
    r = load("report.json")
    assert r["hand_sha256"] == fingerprint()
    now = fit.stations(True)
    for n in now:
        assert r["digit_girth_wrapped"][n]["proximal"]["mid"] == pytest.approx(now[n]["proximal"]["mid"], abs=0.01)


def test_wraps_fix_the_two_loosest_shafts():
    r = load("report.json")
    s = r["sizes"][r["suggested_size"]]
    for n in ("index", "thumb"):
        assert s["digits"][n]["proximal"]["fold_mm"] < s["digits_unwrapped"][n]["proximal"]["fold_mm"] - 1
        assert not [m for m in s["misfits"] if m == f"{n} proximal loose"]
    assert r["metal_edge_on_film_mm"]["with_fillers"] < 0.7 * r["metal_edge_on_film_mm"]["bare"]


def test_thicker_film_reaches_no_shallower_gap_and_pulls_harder():
    thin, thick = (fit.nips(("index", t))[1]["PIP"]["fist"] for t in (0.08, 0.30))
    assert thick <= thin + 0.05
    g = fit.glove("S")
    a, b = (fit.axial(g, t)["index"]["poses"]["bottle"]["web_seated"]["opening_moment_Nmm"]["nominal"] for t in (0.12, 0.24))
    assert b == pytest.approx(2 * a)


def test_measured_glove_replaces_the_estimate():
    m = load("measured_glove_example.json")
    m["finger_flat_width_mid"]["ring"] = 32
    _, bad = fit.pick(fit.stations(False), fit.glove("S", m), fit.stations(True))
    assert "ring proximal loose" in bad


# ---- soft pieces
def test_changes_file_and_solids():
    ch = load("changes.json")
    assert set(ch) == {"wrap_index", "wrap_thumb", "patch_nuts", "patch_heads"}
    for n, r in ch.items():
        assert set(r) == {"bone", "op", "stl", "soft"} and r["op"] == "add" and r["soft"] is True and r["bone"] != 0
        assert not r["stl"].startswith("/")
        m = tm.load_mesh(HERE / r["stl"])
        assert m.is_watertight and m.is_volume and m.body_count == 1
        d = signed(m.vertices, bodies()[r["bone"]])
        assert -0.1 < d.min() < 0.3, f"{n} is not lying on its part in the rest pose"


def test_committed_solids_come_from_this_code():
    for n, (m, _) in fillers.build().items():
        old = tm.load_mesh(HERE / "stl" / f"{n}.stl")
        assert old.volume == pytest.approx(m.volume, rel=1e-3) and np.allclose(old.bounds, m.bounds, atol=0.01)


def test_wraps_leave_the_screw_and_both_joints_open():
    for n, (y0, y1) in fillers.WRAPS.items():
        b = fillers.LINKS[n][0]
        assert y0 >= 9 and y1 <= KIN.specs[n].lengths[0] - 8
        m = tm.load_mesh(HERE / f"stl/wrap_{n}.stl").apply_transform(KIN.neutral_inv[b])
        s = part(f"{n}_link_clamp0").copy().apply_transform(KIN.neutral_inv[b]).vertices
        out = np.r_[s[np.argmax(np.abs(s[:, 0])), 0], (s[:, 1:].min(0) + s[:, 1:].max(0)) / 2]
        ray = np.array([out + t * np.array([np.sign(out[0]), 0, 0]) for t in np.linspace(0, 12, 40)])
        assert signed(ray, m).min() > 1.6  # a 3 mm hex key goes straight in


def test_patches_are_as_thick_as_the_hardware_and_can_be_cut():
    for n, r in load("fillers.json").items():
        if n.startswith("patch"):
            assert r["proud_mm"] <= r["sheet_mm"]
            o = np.array(r["outline"])
            for x, y, rad in r["holes"]:
                assert min(x - o[:, 0].min(), o[:, 0].max() - x, y - o[:, 1].min(), o[:, 1].max() - y) - rad > 1.0


def test_motion_report_passed_with_these_files():
    c = load("clearance.json")
    assert c["passed"] and c["poses"] >= 40 and set(c["pieces"]) == set(load("changes.json"))


# ---- cuff
def test_heel_size_matches_the_palm_source():
    t = (CAD / "palm.py").read_text()
    assert f"0, {cuff.HEEL_X:g}, PLATE, {cuff.HEEL_Z}" in t and f".fillet({cuff.HEEL_R})" in t
    assert float(re.search(r"^PLATE\s*=\s*([\d.]+)", t, re.M)[1]) == cuff.HEEL_Y > cuff.BAND[1]
    assert girth(cut(bodies()[0], 4.0)) == pytest.approx(cuff.heel().length, abs=0.5)


def test_exits():
    good = cuff.check({"a": [-24, 0], "b": [20, -8.5]})
    assert good["a"]["ok"] and good["b"]["ok"]
    bad = cuff.check({"edge": [27, 0], "outside": [35, 0], "corner": [26, 10]})
    assert not any(r["ok"] for r in bad.values()) and bad["outside"]["room_to_band_mm"] < 0
    assert load("cuff.json")["passed"] and load("cuff.json")["exits_checked"] >= 10


# ---- card
def test_pdf_scale_and_blank_file(tmp_path):
    import pymupdf
    k = 25.4 / 72
    d = pymupdf.open(HERE / "test_card.pdf")
    assert len(d) == 2 and d[0].rect.width * k == pytest.approx(215.9, abs=0.05)
    longest = max(abs(q[2].x - q[1].x) * k for g in d[1].get_drawings() if len(g["items"]) == 1
                  for q in g["items"] if q[0] == "l" and g["rect"].y1 * k < 40)
    assert longest == pytest.approx(100, abs=0.05)
    box = [g["rect"] for p in d for g in p.get_drawings()]
    assert min(b.x0 for b in box) * k > 8 and max(b.x1 for b in box) * k < 208
    r = slip.reduce(HERE / "readings.csv")
    assert r["overall"] == "not finished"


# ---- readings
def write(path, rows):
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, slip.FIELDS)
        w.writeheader()
        w.writerows(rows)
    return path


def full(mu=(0.9, 0.7), slide=0.5, extra=6.0):
    rows = []
    for r in card.rows():
        r = dict(r)
        c = slip.CONDITIONS.index(r.get("condition", "dry"))
        if r["test"] == "slip":
            r |= {"normal_N": 2, "pull_N": 2 * mu[c], "slid_where": "outside"}
        elif r["test"] in ("return", "linepull"):
            r |= {"bare": 1, "gloved": 2, "caught_film": "no"}
        elif r["test"] == "hold":
            r |= {"seconds": 30, "slide_mm": slide, "catch": "yes"}
        else:
            r |= {"pull_N": extra, "catch": "yes"}
        rows.append(r)
    return rows


def test_complete_card_passes(tmp_path):
    p = write(tmp_path / "a.csv", full())
    r = slip.reduce(p)
    assert r["overall"] == "pass" and slip.main([str(p)]) == 0
    assert r["slip"]["dry"]["squeeze_needed_N"] == pytest.approx(2 * 0.53 * 9.81 / 0.9, abs=0.1)
    assert slip.reduce(p, squeeze=5)["slip"]["damp"]["result"] == "fail"
    assert slip.main([str(HERE / "readings.csv")]) == 2


@pytest.mark.parametrize("change, message", [
    ({"power": "on"}, "power off"), ({"catch": "no"}, "no catch"), ({"catch": ""}, "catch must"), ({"load_g": 400}, "weigh"),
    ({"seconds": "nan"}, "out of range"), ({"slide_mm": "x"}, "needs a number"), ({"slide_mm": -1}, "out of range")])
def test_unsafe_or_bad_hold_rows_stop(tmp_path, change, message):
    rows = full()
    next(r for r in rows if r["test"] == "hold").update(change)
    with pytest.raises(slip.CardError, match=message):
        slip.reduce(write(tmp_path / "a.csv", rows))


def test_loads_cannot_be_skipped(tmp_path):
    rows = [r for r in full() if not (r["test"] == "hold" and r["load_g"] == 265)]
    p = write(tmp_path / "a.csv", rows)
    with pytest.raises(slip.CardError, match="tried before 265"):
        slip.reduce(p)
    assert slip.main([str(p)]) == 3


def test_short_or_sliding_holds_and_low_margin_fail(tmp_path):
    only = [r for r in full() if r["test"] == "hold" and r["load_g"] == 30 and r["condition"] == "dry"]
    for bad in ({"seconds": 29}, {"slide_mm": 2.5}):
        rows = [dict(r) for r in only]
        rows[-1] |= bad
        r = slip.reduce(write(tmp_path / "a.csv", rows))
        assert r["hold"]["dry"]["30"]["result"] == "fail" and r["overall"] == "fail"
    assert slip.reduce(write(tmp_path / "b.csv", full(extra=4.0)))["margin"]["dry"]["result"] == "fail"


def test_caught_film_fails_even_when_travel_is_fine(tmp_path):
    rows = full()
    next(r for r in rows if r["test"] == "return")["caught_film"] = "yes"
    r = slip.reduce(write(tmp_path / "a.csv", rows))
    assert r["return"]["index"]["result"] == "fail" and r["overall"] == "fail"


@pytest.mark.parametrize("t", ["0", "0.6", "nan"])
def test_silly_thickness_is_refused_before_any_work(t):
    import subprocess
    import sys
    r = subprocess.run([sys.executable, "-B", "fit.py", "--thickness", t, "--out", "/dev/null"], cwd=HERE, capture_output=True, text=True, timeout=30)
    assert r.returncode and "0.05 to 0.5" in r.stderr
