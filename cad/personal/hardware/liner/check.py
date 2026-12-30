"""Check the committed outlines, not the generator's grid: finer motion, a 1 mm cutting error, fitting path, print scale.

    $PY check.py [--cad ...]      # about 40 s, exits 1 on a failure, adds "checks" to report.json
"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np
from liner import BACK, BODY, CLOTH, HERE, KIN, LINES, POSES, motion, path_poses, pieces, plain, sd, skin_room
from hardware.cords import routes
from liner import to_segments  # noqa: E402
from shapely.geometry import Point, Polygon
from shapely.ops import unary_union

D = json.loads((HERE / "pads.json").read_text())
PADS = {n: unary_union([Polygon(q) for q in v]) for n, v in D["outlines_xy"].items()}


def cloud(grow, step=1.0):
    """Points over all faces of each foam sheet, with its outline grown by a cutting error."""
    out = []
    for n, g in PADS.items():
        a, b = D["z_mm"][n]
        for q in pieces(g.buffer(grow)):
            edge = np.array(q.exterior.segmentize(step).coords)
            x0, y0, x1, y1 = q.bounds
            grid = np.stack(np.meshgrid(np.arange(x0, x1, 1.5), np.arange(y0, y1, 1.5)), -1).reshape(-1, 2)
            face = np.array([p for p in grid if q.contains(Point(p))])
            out += [np.c_[edge, np.full(len(edge), z)] for z in np.linspace(a, b, 4)]
            out += [np.c_[face, np.full(len(face), z)] for z in (a, b)]
    return np.concatenate(out)


def insertion(name):
    """Slide the finished pad straight out of the palm by 0 to 45 mm with the hand held still."""
    p, res = cloud(0, 2.0), []
    for s in range(0, 46, 3):
        q = p - [0, 0, s]
        m, l = motion((q, POSES[name]))
        res.append((m.min(), l.min(), sd(q, BODY[0]).min()))
    return dict(zip(("moving", "line", "fixed"), np.min(res, 0)))


def pdf():
    import pymupdf
    doc = pymupdf.open(HERE / "pads_letter.pdf")
    k = 25.4 / 72
    shapes, longest = [], [0, 0]
    for d in doc[0].get_drawings():
        pts = [p for i in d["items"] if i[0] == "l" for p in i[1:3]]
        if len(d["items"]) > 3:
            shapes.append((abs(Polygon([(p.x * k, p.y * k) for p in pts]).area), d["dashes"] not in ("[] 0", "", None)))
        elif len(pts) == 2:
            dx, dy = abs(pts[1].x - pts[0].x) * k, abs(pts[1].y - pts[0].y) * k
            longest = [max(longest[0], dx), max(longest[1], dy)]
    solid = sorted(a for a, dashed in shapes if not dashed)
    want = sorted([q.area for g in PADS.values() for q in pieces(g)] + [Polygon(D["back"]["flat_xy"]).area])
    r = doc[0].rect
    box = [d["rect"] for d in doc[0].get_drawings()]
    return {"pages": len(doc), "size_mm": [r.width * k, r.height * k], "bars_mm": longest, "cut_paths": len(solid),
            "worst_area_error_mm2": max(abs(a - b) for a, b in zip(solid, want)) if len(solid) == len(want) else 1e9,
            "edge_margin_mm": min(min(b.x0, b.y0, r.width - b.x1, r.height - b.y1) for b in box) * k}


def main():
    poses = path_poses(8)
    exact, loose = cloud(0), cloud(1.0)
    with ProcessPoolExecutor(6) as pool:
        a = list(pool.map(motion, [(exact, p) for _, p in poses]))
        b = list(pool.map(motion, [(loose, p) for _, p in poses]))
        slide = dict(zip(("rest", "straight", "spread"), pool.map(insertion, ("rest", "straight", "spread"))))
    low = lambda r, i: float(np.min([x[i].min() for x in r]))  # noqa: E731
    who = poses[int(np.argmin([x[0].min() for x in a]))][0]
    out = {"poses": len(poses), "points": len(exact),
           "moving_part_mm": low(a, 0), "moving_part_at": who, "line_centre_mm": low(a, 1),
           "moving_part_1mm_overcut": low(b, 0), "line_centre_1mm_overcut": low(b, 1),
           "still_part_mm": sd(exact, BODY[0]).min(), "below_skin_mm": skin_room(exact).min(),
           "slide_out": slide}
    top = D["z_mm"]["F4"][1]
    f = np.array([(x, y, top + 0.6) for x in np.arange(-20, 15, 0.5) for y in np.arange(10, 55, 0.5)
                  if PADS["F4"].contains(Point(x, y))])
    out["rail_contact_mm2_at_0p6"] = float((sd(f, BODY[0]) < 0).sum() * 0.25)
    # thread holes: straight 2 mm holes through foam and between rails, from the pad face to the back
    zs = np.arange(D["z_mm"]["L1"][0], 16, 0.25)
    h = {}
    for k, (x, y) in D["holes_xy"].items():
        p = np.c_[np.full(len(zs), x), np.full(len(zs), y), zs]
        line = min(to_segments(p, v).min() for q in POSES.values() for v in routes(KIN, LINES, q).values())
        h[k] = {"to_line": line, "to_rail": sd(p, BODY[0]).min(),
                "to_foam_edge": min(g.exterior.distance(Point(x, y)) if g.contains(Point(x, y)) else -1
                                    for n, g in PADS.items() if n != "M")}
    (ax, ay), (bx, by) = D["holes_xy"].values()
    p = np.array([(ax, y, z) for y in np.arange(by, ay, 0.5) for z in np.arange(top, 14, 0.5)])
    h["loop_has_a_rail_or_tie_to_hold"] = bool(sd(p, BODY[0]).min() < -1) and ax == bx
    out["thread_holes"] = h
    out["pdf"] = pdf()
    svg = (HERE / "pads.svg").read_text()
    ok = {"moving parts clear": out["moving_part_mm"] > 2 and out["moving_part_1mm_overcut"] > 1,
          "lines clear": out["line_centre_mm"] > 2.5 and out["line_centre_1mm_overcut"] > 1.5,
          "no overlap with still parts": out["still_part_mm"] > 0,
          "inside every skin with cloth": out["below_skin_mm"] > CLOTH,
          "goes in and out in one pose": max(min(v.values()) for v in slide.values()) > 0,
          "stands on rails": out["rail_contact_mm2_at_0p6"] > 100,
          "thread holes": all(v["to_line"] > 1.5 and v["to_rail"] > 1 and v["to_foam_edge"] > 2 for k, v in h.items() if k in D["holes_xy"])
          and h["loop_has_a_rail_or_tie_to_hold"],
          "back sheet fits": json.loads((HERE / "report.json").read_text())["back_sheet"]["rail_to_skin_min"] >= BACK + CLOTH - 0.05,
          "pdf scale": all(abs(b - 100) < 0.05 for b in out["pdf"]["bars_mm"]) and out["pdf"]["pages"] == 1,
          "pdf outlines": out["pdf"]["worst_area_error_mm2"] < 1 and out["pdf"]["edge_margin_mm"] > 6,
          "svg scale": 'width="215.9mm" height="279.4mm" viewBox="0 0 215.9 279.4"' in svg and svg.count(" id=") == out["pdf"]["cut_paths"]}
    out["passed"] = ok
    report = json.loads((HERE / "report.json").read_text())
    report["checks"] = plain(out)
    (HERE / "report.json").write_text(json.dumps(report, indent=1) + "\n")
    print(json.dumps(plain(out), indent=1))
    if not all(ok.values()):
        sys.exit("FAILED: " + ", ".join(k for k, v in ok.items() if not v))


if __name__ == "__main__":
    main()
