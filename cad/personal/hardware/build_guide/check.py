"""Check hand_assembly.pdf against the design and for print faults. Exits 1 on a failure.

    python hardware/build_guide/check.py
"""

import re
import sys
import warnings
from collections import Counter

import numpy as np

warnings.filterwarnings("ignore")
import pymupdf  # noqa: E402
from shapely.geometry import LineString, Polygon  # noqa: E402
from shapely.ops import unary_union  # noqa: E402

import guide  # noqa: E402
import model as m  # noqa: E402
from page import M  # noqa: E402

FAILED = []


def check(name, ok, detail=""):
    print("ok  " if ok else "FAIL", name, detail)
    if not ok:
        FAILED.append(name)


def counts():
    """Quantities on page 2 against the solids in the STEP file."""
    got = Counter()
    for n, p in m.PARTS.items():
        v = p["volume_mm3"]
        if p["group"] == "pin" or n.endswith("pivot_pin"):
            got[f"Steel dowel, smooth, Ø2 x {v / np.pi:.0f}"] += 1
        elif n == "thumb_hinge_pin":
            got[f"Steel dowel, smooth, Ø3 x {v / np.pi / 2.25:.0f}"] += 1
        elif "clamp" in n:
            got["M2 x 4 set screw, cup point"] += 1
        elif "play_screw" in n:
            got["M2 x 5 set screw, cup point"] += 1
        elif "bolt" in n:
            got["M2 x 16 cap screw"] += 1
        elif "nut" in n:
            got["M2 plain nut, 4 mm across flats"] += 1
        else:
            got["printed"] += 1
    listed = {a: c for a, _, c, _ in guide.COUNTS if "ine" not in a[:12] and "lastic" not in a and "cord" not in a}
    check("hardware quantities match the STEP", listed == {k: v for k, v in got.items() if k != "printed"}, dict(got))
    check("21 printed parts", got["printed"] == 21)
    want = {k: m.DATA["wrist_ports_xz_mm"][k] for k in guide.TAGS}
    z = [-7.2, -3.6, 0, 3.6, 7.2]
    check("port tags match the port map", len(want) == 10 and all(
        (x < 0) == (guide.TAGS[k][0] == "T") and z[int(guide.TAGS[k][1]) - 1] == h for k, (x, h) in want.items()))


def routes():
    """The index line and elastic drawn on page 4 stay in the open tunnels of the cut parts."""
    F = m.SPEC["index"].frame
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = np.column_stack([F[:3, 1], F[:3, 2], F[:3, 0]]), F[:3, 3]
    inv = np.linalg.inv(T)
    parts = [Polygon(o, h).buffer(0) for n in ("palm_10", "index_base", "index_proximal", "index_middle", "index_distal")
             for o, h in m.section(n, T, guide.STRAIGHT)]
    solid = unary_union(parts)
    cord, _ = m.elastic("index", m.STRAIGHT["index"][1:])
    curl = m.move(m.route("index_flex", guide.STRAIGHT)[3:], inv)
    for name, p, d in (("curl line", curl[:, :2], 0.5), ("elastic", cord, 1.0)):
        hit = LineString(p).buffer(d / 2 - 0.03, cap_style=2).intersection(solid)
        check(f"index {name} drawn inside its tunnel", hit.area < 0.02, f"{hit.area:.3f} mm2 over solid")
    check("curl line is on the drawing plane", np.abs(curl[:, 2]).max() < 0.05)


def pages():
    doc = pymupdf.open(guide.PDF)
    text = [p.get_text() for p in doc]
    flat = "\n".join(text)
    check("nine Letter pages", len(doc) == 9 and all(tuple(p.rect)[2:] == (612, 792) for p in doc))
    check("no colon or semicolon", not re.search("[:;]", flat), re.findall(".*[:;].*", flat)[:4])
    check("no first person", not re.search(r"\b(I|we|our|my|us|me)\b", flat, re.I))
    check("no personal path or address", not re.search(r"/Users|@|molin|\.t3|worktree", flat + str(doc.metadata), re.I))
    check("no missing glyph", not re.search("[\ufffd\u25a0]", flat))
    fonts = {f[3]: f[1] for p in doc for f in p.get_fonts()}
    check("fonts embedded", all(e != "n/a" for e in fonts.values()), sorted(fonts))
    for i, p in enumerate(doc, 1):
        g = p.get_pixmap(dpi=100, colorspace=pymupdf.csGRAY)
        a = np.frombuffer(g.samples, np.uint8).reshape(g.h, g.stride)[:, :g.w] < 235
        ys, xs = np.nonzero(a)
        gap = np.array([xs.min(), g.w - 1 - xs.max(), ys.min(), g.h - 1 - ys.max()]) * 0.72
        body = [w for w in p.get_text("words")]
        low = max(w[3] for w in body if w[3] < 792 - M - 12)
        img = [r["image"] if False else min(r["width"] / (r["bbox"][2] - r["bbox"][0]), 9) * 72 for r in p.get_image_info()]
        # words that print over each other
        clash = [(u[4], v[4]) for k, u in enumerate(body) for v in body[k + 1:]
                 if min(u[2], v[2]) - max(u[0], v[0]) > 1 and min(u[3], v[3]) - max(u[1], v[1]) > 3.2]
        check(f"page {i} margins, text and images", gap.min() > M - 4 and low < 792 - M - 11 and not clash and all(d >= 250 for d in img),
              f"ink {gap.round().astype(int).tolist()} pt from left, right, top, bottom, images {[round(d) for d in img]} dpi {clash[:3]}")


if __name__ == "__main__":
    counts()
    routes()
    pages()
    print("failed", len(FAILED))
    sys.exit(bool(FAILED))
