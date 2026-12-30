"""One 603 x 1212 mm retail panel for all 12 mm plywood of the station. Straight edge-to-edge cuts only.

    python layout.py            check the layout, replay every cut, write sheet_603x1212.dxf and cut_order.csv
    python layout.py --check    check only, and compare with the files on disk
"""
import csv
import io
import sys
from collections import Counter
from functools import lru_cache
from pathlib import Path

import ezdxf

HERE = Path(__file__).resolve().parent
CUT_LIST = HERE.parent.parent / "station" / "cut.csv"
SHEET = (603.0, 1212.0)
KERF = 4.0  # reserved per cut. A 3.2 mm blade leaves 0.8 spare each time
TRIM = 5.0  # kept free on all four edges
E = 1e-6
# id, x, y, size x, size y. Origin is the lower left corner of the untrimmed panel
NEST = [
    ("B1", 5, 5, 504, 100), ("C4", 513, 5, 85, 23.3), ("C5", 513, 32.3, 85, 10.3), ("A9", 5, 109, 200, 267), ("A3", 209, 109, 37, 105),
    ("A2", 250, 109, 326, 105), ("C6", 580, 109, 18, 40), ("C3", 209, 218, 365, 60), ("C3", 209, 282, 365, 60), ("D1", 209, 346, 30, 30),
    ("A5", 243, 346, 19, 30), ("C2", 5, 380, 290, 114), ("A6", 299, 380, 36, 110), ("A7", 339, 380, 230, 102), ("C1", 5, 498, 290, 140),
    ("A8", 299, 498, 24, 120), ("A8", 327, 498, 24, 120), ("A8", 355, 498, 24, 120), ("A8", 383, 498, 24, 120), ("A8", 411, 498, 24, 120),
    ("A8", 439, 498, 24, 120), ("A8", 467, 498, 24, 120), ("A8", 495, 498, 24, 120), ("A8", 523, 498, 24, 120), ("A4", 299, 622, 131, 11),
    ("A1", 5, 642, 582.8, 450), ("B1", 5, 1096, 504, 100), ("A6", 513, 1096, 36, 110),
]


def wanted():
    rows = [r for r in csv.DictReader(open(CUT_LIST, encoding="utf-8")) if r["stock"] == "ply 12"]
    return {r["id"]: r["piece"] for r in rows}, Counter({(r["id"], *sorted((float(r["length_mm"]), float(r["width_mm"])))): int(r["quantity"]) for r in rows})


def check():
    """Same pieces as cut.csv, inside the panel, a full kerf between any two."""
    names, want = wanted()
    assert Counter((i, *sorted((w, h))) for i, _, _, w, h in NEST) == want, "pieces differ from cut.csv"
    for n, (i, x, y, w, h) in enumerate(NEST):
        assert min(x, y) >= TRIM - E and x + w <= SHEET[0] - TRIM + E and y + h <= SHEET[1] - TRIM + E, i
        for j, a, b, c, d in NEST[:n]:
            assert max(x - a - c, a - x - w, y - b - d, b - y - h) >= KERF - E, (i, j)
    return names


def cut_tree():
    """Fewest cuts as (count, axis, at, low side, high side or None). None if edge-to-edge cuts cannot free every piece."""
    lo = lambda i, ax: NEST[i][1 + ax]  # noqa: E731
    hi = lambda i, ax: NEST[i][1 + ax] + NEST[i][3 + ax]  # noqa: E731

    @lru_cache(None)
    def go(ids, box):
        if len(ids) == 1:
            i = next(iter(ids))
            for ax in (0, 1):
                if box[2 + ax] - hi(i, ax) > E:
                    t = go(ids, tuple(hi(i, ax) if k == 2 + ax else v for k, v in enumerate(box)))
                    return t and (1 + t[0], ax, hi(i, ax), t, None)
            return (0, i) if all(abs(box[ax] - lo(i, ax)) < E for ax in (0, 1)) else None
        best = None
        for ax in (0, 1):
            for at in sorted({hi(i, ax) for i in ids}):
                a = frozenset(i for i in ids if hi(i, ax) <= at + E)
                b = ids - a
                if not b or abs(min(lo(i, ax) for i in b) - at - KERF) > E:
                    continue
                p = go(a, tuple(at if k == 2 + ax else v for k, v in enumerate(box)))
                q = p and go(b, tuple(at + KERF if k == ax else v for k, v in enumerate(box)))
                if q and (best is None or 1 + p[0] + q[0] < best[0]):
                    best = (1 + p[0] + q[0], ax, at, p, q)
        return best

    return go(frozenset(range(len(NEST))), (TRIM, TRIM, *SHEET))


def steps(names):
    """Saw steps in order, each measured from the clean left or bottom edge of the panel in hand. Also the blade paths."""
    tree, out, lines, done, count = cut_tree(), [], [], [], iter(range(1, 999))
    assert tree, "not cuttable with edge-to-edge cuts"
    size = lambda b: f"{round(b[2] - b[0], 1):g} x {round(b[3] - b[1], 1):g}"  # noqa: E731

    def label(t):
        whole = t[0] == 0
        while t[0] and t[4] is None:
            t = t[3]
        return f"P{next(count)}" if t[0] else f"{NEST[t[1]][0]} {names[NEST[t[1]][0]]}" + ("" if whole else " blank")

    def walk(t, box, name):
        if t[0] == 0:
            i, x, y, w, h = NEST[t[1]]
            assert all(abs(a - b) < E for a, b in zip(box, (x, y, x + w, y + h))), i
            return done.append(t[1])
        _, ax, at, a, b = t
        low, high = list(box), list(box)
        low[2 + ax], high[ax] = at, at + KERF
        la, lb = label(a), label(b) if b else "waste"
        out.append((len(out) + 1, name, size(box), "vertical" if ax == 0 else "horizontal", f"{round(at - box[ax], 1):g}", la, size(low), lb, size(high) if b else ""))
        lines.append((box[0], at, box[2] - box[0], KERF) if ax else (at, box[1], KERF, box[3] - box[1]))
        walk(a, low, la)
        if b:
            walk(b, high, lb)

    walk(tree, [TRIM, TRIM, *SHEET], "trimmed panel")
    assert sorted(done) == list(range(len(NEST))) and len(out) == tree[0]
    for x, y, w, h in lines:  # no blade path touches a finished piece
        assert not any(x < a + c - E and a < x + w - E and y < b + d - E and b < y + h - E for _, a, b, c, d in NEST)
    return out, lines


def order_text(out):
    s = io.StringIO()
    w = csv.writer(s, lineterminator="\n")
    w.writerow(["step", "take", "take_mm", "cut", "set_mm", "left_or_bottom", "size_mm", "right_or_top", "about_mm"])
    w.writerows(out)
    return s.getvalue()


def write_dxf(path, names, lines):
    doc = ezdxf.new("R2010", setup=True)
    doc.units = ezdxf.units.MM
    for n, c in (("SHEET", 8), ("CUT", 7), ("TEXT", 5), ("ORDER", 1), ("DIM", 3)):
        doc.layers.add(n, color=c)
    m = doc.modelspace()
    box = lambda x, y, a, b, n: m.add_lwpolyline([(x, y), (x + a, y), (x + a, y + b), (x, y + b)], close=True, dxfattribs={"layer": n})  # noqa: E731
    text = lambda s, x, y, h, n, r=0: m.add_text(s, height=h, rotation=r, dxfattribs={"layer": n}).set_placement((x, y))  # noqa: E731
    box(0, 0, *SHEET, "SHEET")
    for i, x, y, w, h in NEST:
        box(x, y, w, h, "CUT")
        up, long, short = h > w, max(w, h), min(w, h)
        s = f"{i} {names[i]} {w:g} x {h:g}" if long >= 100 else f"{i} {w:g}x{h:g}"
        t = min(9.0, short * 0.45, (long - 16 if long >= 100 else long - 5) / (0.75 * len(s)))
        text(s, x + (short + t) / 2 if up else x + 3, y + 3 if up else y + (short - t) / 2, t, "TEXT", 90 if up else 0)
    for n, (x, y, w, h) in enumerate(lines, 1):  # finished edge of each cut, numbered as in cut_order.csv. Blade goes above or right of it
        m.add_line((x, y), (x + w, y) if w > h else (x, y + h), dxfattribs={"layer": "ORDER"})
        text(str(n), x + w - 6 if w > h else x + 0.3, y + 0.5 if w > h else y + h - 4, 3, "ORDER")
    for p, base, ang in (((SHEET[0], 0), (0, -30), 0), ((0, SHEET[1]), (-30, 0), 90)):
        m.add_linear_dim(base=base, p1=(0, 0), p2=p, angle=ang, override={"dimtxt": 10, "dimasz": 6, "dimlfac": 1}, dxfattribs={"layer": "DIM"}).render()
    text(f"603 x 1212 panel, 12 mm. Finished sizes in mm. Kerf {KERF:g} reserved, {TRIM:g} edge trim", 0, SHEET[1] + 12, 9, "TEXT")
    doc.saveas(path)


def read_back(path):
    out, doc = [], ezdxf.readfile(path)
    shown = {t.plain_text() for d in doc.modelspace().query("DIMENSION") for t in d.virtual_entities() if t.dxftype() == "MTEXT"}
    assert shown == {f"{v:g}" for v in SHEET}, shown
    for p in doc.modelspace().query("LWPOLYLINE"):
        xs, ys = zip(*((q[0], q[1]) for q in p.get_points()))
        out.append((p.dxf.layer, *(round(v, 4) for v in (min(xs), min(ys), max(xs) - min(xs), max(ys) - min(ys)))))
    assert Counter(out) == Counter([("SHEET", 0, 0, *SHEET), *(("CUT", *q[1:]) for q in NEST)]), "DXF differs from the layout"


if __name__ == "__main__":
    names = check()
    out, lines = steps(names)
    dxf, order = HERE / "sheet_603x1212.dxf", HERE / "cut_order.csv"
    if "--check" in sys.argv:
        assert order.read_text(encoding="utf-8") == order_text(out), "cut_order.csv is stale"
    else:
        order.write_text(order_text(out), encoding="utf-8")
        write_dxf(dxf, names, lines)
    read_back(dxf)
    print(f"ok: {len(NEST)} pieces, 2 edge trims + {len(out)} cuts, kerf {KERF:g}, trim {TRIM:g}, uses {sum(q[3] * q[4] for q in NEST) / SHEET[0] / SHEET[1]:.1%}")
