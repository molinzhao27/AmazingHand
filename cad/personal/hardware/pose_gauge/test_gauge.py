"""Check the sheet against the trial parts and the poses. From cad/personal, about 15 s, writes report.json:

    python -m hardware.pose_gauge.test_gauge
"""

import json
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import cadquery as cq
import numpy as np
import pymupdf
from reportlab.lib.units import mm
from shapely.geometry import Polygon

from hardware.frames import JOINT_LIMITS, LINKS, write
from hardware.knuckles.module import _loc, build
from hardware.pose_gauge import gauge as G
from hardware.pose_gauge import limits as L
from hardware.pose_gauge import reduce as R
from rig import apply
from hardware.pose_gauge.geometry import BOARD, CARD_X, DOT, GAP, HERE, POSES, SOURCES, T, Scene, digest


def slab(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, cq.Vector(x0, y0, z0))


def sources():
    s, meta = Scene(), json.loads((HERE / "gauge.json").read_text())
    raw = json.loads(SOURCES["postures"].read_text())
    ok = {"gauge_built_from_current_files": meta["sources_sha256_16"] == {n: digest(p) for n, p in SOURCES.items()},
          "trial_foot_cut_from_current_hand": json.loads((T.DEST / "manifest.json").read_text())["palm_source"]["sha256_16"] == digest(SOURCES["hand"])}
    for k in POSES:
        ok[f"{k}_angles_are_the_files"] = meta["poses"][k]["model_deg"] == raw[k]["angles_deg"]["index"]
        ok[f"{k}_tip_agrees"] = bool(np.allclose(s.kin.points(s.full(s.poses[k]))["index"][-1], raw[k]["tips_mm"]["index"], atol=0.002))
        ok[f"{k}_travel_agrees"] = abs(s.pull(s.poses[k]) - s.pull(s.poses["straight"]) - s.travel[k]) < 0.001
    gap = s.pins_check()
    ok["pins_in_step_match_kinematics"] = gap < 0.001
    ok["poses_stay_off_the_joint_stops"] = all((q[1:] < JOINT_LIMITS["index"]).all() for q in s.poses.values())
    return {"travel_mm": s.travel, "step_pin_error_mm": gap}, ok


def fit():
    """Card, board and tab against the solids through the whole motion."""
    s = Scene()
    lip = slab(CARD_X, CARD_X + BOARD, G.LIP_Y, G.Y1, G.Z0, G.LIP_Z)
    face = slab(CARD_X, CARD_X + BOARD, G.FOLD + 0.01, G.Y1, G.LIP_Z, G.Z1)
    foot = min(p.distance(s.foot.intersect(slab(-60, 5, y, 100, -30, 30))) for p, y in ((lip, 40), (face, 60.05)))
    base = moving = 99.0
    for q in np.linspace(*s.kin.interfaces["index"]["limits"], 3):
        base = min(base, *(p.distance(s.solids["index_base"].moved(_loc(s.kin.side("index", q)))) for p in (lip, face)))
        for bend in ([10, 0, 0], *(p[1:] for p in s.poses.values()), JOINT_LIMITS["index"]):
            m = s.kin.transforms(s.full([q, *bend]))
            for i, n in zip(LINKS["index"], ("proximal", "middle", "distal")):
                b = s.solids["index_" + n].moved(_loc(m[i])).BoundingBox()
                moving = min(moving, CARD_X - b.xmax)
    lines = {}
    for n, (a, b) in T.foot_lines(build("index")).items():
        d = (b - a) / (b - a)[1]
        lines[n] = CARD_X - max((a + d * (y - a[1]))[0] for y in (G.LIP_Y - 6, 72)) - 0.6
    # the sticker lies flat on the last link: every point of it within 0.1 mm of the surface, so clear of the screw hole
    w = s.kin.world(s.kin.rest)[LINKS["index"][-1]]
    link = s.solids["index_distal"]
    off = [cq.Vertex.makeVertex(*apply(w, [DOT[0] + 0.047 * (y - DOT[1]), y, z])).distance(link)
           for y in np.linspace(*G.STICKER[:2], 6) for z in np.linspace(-1, 1, 5) * G.STICKER[2]]
    tab = Polygon(G.tab_outline())
    land = T.FOOT_X[1] - CARD_X - BOARD
    data = {"card_to_foot_mm": foot, "card_to_base_mm": base, "card_to_links_mm": moving, "card_to_lines_mm": lines, "clamp_land_mm": land, "sticker_off_surface_mm": max(off),
            "clevis_top_view_mm": s.solids["index_base"].BoundingBox().ymax}
    lo, hi = np.array(tab.bounds)[[0, 2]]
    return data, {"sticker_has_a_flat_seat": max(off) < 0.1, "card_clears_foot": foot > 0.5, "card_clears_base": base > 2, "card_clears_links": moving > 2, "card_clears_lines": min(lines.values()) > 2,
                  "clamp_fits_beside_board": land >= 14, "tab_is_the_foot_edge": bool(np.allclose([lo, hi], T.FOOT_Z) and G.TAB == 16)}


def sheet():
    """Read the PDF back: size, scale, outlines, labels."""
    s, doc = Scene(), pymupdf.open(HERE / "pose_gauge.pdf")
    draw = [[{**d, "width": d["width"] or 0} for d in p.get_drawings()] for p in doc]
    H = doc[0].rect.height
    ok = {"three_letter_pages": [tuple(p.rect)[2:] for p in doc] == [(612.0, 792.0)] * 3,
          "scaling_off": any("/PrintScaling/None" in doc.xref_object(i, compressed=True).replace(" ", "") for i in range(1, doc.xref_length()))}
    bars = [max(d["rect"].width, d["rect"].height) / mm for d in draw[0] if abs(d["width"] / mm - 0.6) < 1e-3]
    ok["two_100_mm_bars"] = len(bars) == 2 and np.allclose(bars, 100, atol=0.01)
    data = {"bars_mm": bars, "outline_air_mm": {}}
    for k, q in s.poses.items():
        rgb = tuple(int(G.STYLE[k][0][i:i + 2], 16) / 255 for i in (1, 3, 5))
        shape, = [d for d in draw[0] if d["color"] and np.allclose(d["color"], rgb, atol=0.003) and abs(d["width"] / mm - 0.5) < 1e-3 and len(d["items"]) > 20]
        pts = [i[1] for i in shape["items"]]
        poly = Polygon([(p.x / mm - G.OX, (H - p.y) / mm - G.OY) for p in pts])
        air = {}
        for name, at in (("0.7m", 700), ("1m", 1000), ("2m", 2000), ("far", None)):
            f = s.finger(q, None if at is None else np.r_[CARD_X - at, s.eye[1:]])
            air[name] = round(poly.exterior.distance(f), 2) if poly.contains(f) else -1.0
        data["outline_air_mm"][k] = air
        ok[f"{k}_finger_sits_inside_its_outline"] = min(air.values()) > 0.8 and abs(air["1m"] - GAP) < 0.05
    ticks = sorted({round(i[1].y / mm, 3) for d in draw[0] if abs(d["width"] / mm - 0.2) < 1e-3 for i in d["items"]
                    if i[0] == "l" and G.STRIP[0] < i[1].x / mm < G.STRIP[0] + G.STRIP[2] and i[1].y == i[2].y})
    ok["line_scale_is_1_mm"] = len(ticks) == G.STRIP_END + 6 and np.allclose(np.diff(ticks), 1, atol=0.005)
    ok["scale_reaches_the_stops"] = s.hard_stop < G.STRIP_END
    clash, outside = [], []
    for n, p in enumerate(doc):
        rows = [(pymupdf.Rect(sp["bbox"]), sp["text"]) for b in p.get_text("dict")["blocks"] for l in b.get("lines", []) for sp in l["spans"] if sp["text"].strip()]
        for r, t in rows:
            if not pymupdf.Rect(12 * mm, 6 * mm, 612 - 12 * mm, 792 - 6 * mm).contains(r):
                outside.append(t)
        for i, (a, t) in enumerate(rows):
            for b, u in rows[i + 1:]:
                x = a & b
                if not x.is_empty and x.width > 1 and x.height > 0.35 * min(a.height, b.height):
                    clash.append([n + 1, t, u])
    data["text_overlaps"], data["text_outside"] = clash, outside
    ok["text_is_clean"] = not clash and not outside
    svg = (HERE / "pose_card.svg").read_text()
    ok["svg_in_mm"] = 'width="103mm"' in svg and svg.count("<path") > 40
    return data, ok


def photo():
    """Fake photos through a tilted pinhole camera, read back by reduce.py, with and without 0.3 mm picking error."""
    s, meta = Scene(), json.loads((HERE / "gauge.json").read_text())
    rng, worst, noisy, aim_seen = np.random.default_rng(3), 0.0, [], []
    for q in s.poses.values():
        true = np.r_[q[1] - s.seat, q[2:]]
        for i in range(60):
            off = rng.uniform(-1, 1, 2)
            off *= 30 * rng.random() / max(np.linalg.norm(off), 1e-6)
            eye = np.r_[CARD_X - rng.uniform(700, 1500), s.eye[1] + off[0], s.eye[2] + off[1]]
            aim = np.array([CARD_X, 125, -25]) + rng.uniform(-15, 15, 3) - eye
            aim /= np.linalg.norm(aim)
            roll = np.radians(rng.uniform(-8, 8))
            up = np.array([0, np.cos(roll), np.sin(roll)])
            right = np.cross(aim, up)
            right /= np.linalg.norm(right)
            up = np.cross(right, aim)
            pts = {n: [CARD_X, y, z] for n, (z, y) in meta["card"]["marks_zy"].items()} | dict(zip(R.POINTS, s.marks(q)))
            def shoot(jitter):
                out = {}
                for n, p in pts.items():
                    v = np.asarray(p) - eye + rng.normal(0, 1, 3) * jitter
                    out[n] = (2000 + 9000 * v @ right / (v @ aim), 1500 - 9000 * v @ up / (v @ aim))
                return out
            got, aimed = R.photo_angles(shoot(0), meta["card"])
            worst, _ = max(worst, np.abs(got - true).max()), aim_seen.append(aimed)
            noisy.append(np.abs(R.photo_angles(shoot(0.3), meta["card"])[0] - true))
    data = {"worst_error_perfect_picks_deg": worst, "error_95pct_with_0.3mm_picks_deg": np.percentile(noisy, 95, axis=0), "aim_offset_seen_mm": max(aim_seen)}
    mirrored = {n: (-x, y) for n, (x, y) in shoot(0).items()}
    try:
        R.photo_angles(mirrored, meta["card"])
        caught = False
    except ValueError:
        caught = True
    return data, {"photo_error_within_the_printed_figure": worst <= meta["photo_error_deg"] + 0.05, "mirrored_photo_refused": caught,
                  "picking_error_below_rest_limit": (np.percentile(noisy, 95, axis=0) < L.REST_DEG).all()}


def readings():
    meta = json.loads((HERE / "gauge.json").read_text())
    full = meta["poses"]["fist"]["line_from_straight"]
    rows = lambda run, *v: [dict(zip(("run", "cycle", *R.FIELDS), (run, str(i), *map(str, v)))) for i in range(5)]
    good = R.pulls(rows("bare", 2.2, full + 0.3, 5, 1.7, 0.1), meta)["bare"]
    bad = R.pulls(rows("bare", 2.2, full, 5, 1.7, 0) + rows("glove", 3, full + 2, 9, 1, 1.2), meta)["glove"]
    with tempfile.TemporaryDirectory() as tmp:
        blank = Path(tmp) / "x.csv"
        blank.write_text((HERE / "pulls_template.csv").read_text())
        import csv
        empty = R.pulls(list(csv.DictReader(blank.open())), meta)
        shots = R.photos(list(csv.DictReader((HERE / "photo_template.csv").open())), meta)
    return {"synthetic_bad_run": bad["problems"]}, {"good_run_passes": good["problems"] == [], "bad_run_gets_five_flags": len(bad["problems"]) == 5,
                                                    "blank_templates_read": empty == {} and shots == {}}


def main():
    jobs = (sources, fit, sheet, photo, readings)
    with ProcessPoolExecutor(5) as pool:
        got = {j.__name__: pool.submit(j) for j in jobs}
        got = {n: f.result(timeout=100) for n, f in got.items()}
    checks = {n: {k: bool(v) for k, v in ok.items()} for n, (_, ok) in got.items()}
    good = all(all(c.values()) for c in checks.values())
    write(HERE / "report.json", {"status": "CAD only, nothing printed or pulled", "all_checks_pass": good,
                                 **{n: {"checks": checks[n], **d} for n, (d, _) in got.items()}})
    print((HERE / "report.json").read_text())
    print("ALL CHECKS PASS" if good else "CHECKS FAILED: " + ", ".join(k for c in checks.values() for k, v in c.items() if not v))
    return not good


if __name__ == "__main__":
    raise SystemExit(main())
