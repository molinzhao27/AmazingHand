# /// script
# requires-python = ">=3.11"
# dependencies = ["shapely>=2.0", "pymupdf>=1.24"]
# ///
"""Checks on the printed output: uv run test_glove.py   (a few seconds, needs no printer)

Reads the finished SVG/PDF files back instead of trusting the generator's own numbers.
"""
import copy, json, re, subprocess, sys, tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import pymupdf
from shapely import affinity
from shapely.geometry import LineString
from shapely.ops import unary_union

import make_glove as mg

HERE = Path(__file__).resolve().parent
BASE = json.loads((HERE / "hand_input.json").read_text())


def run(params, out):
    f = Path(out) / "in.json"
    f.write_text(json.dumps(params))
    return subprocess.run([sys.executable, HERE / "make_glove.py", f, "--out", out],
                          capture_output=True, text=True, timeout=60)


def lines(svg, cls):
    return [LineString([tuple(map(float, p.split(","))) for p in re.findall(r"-?[\d.]+,-?[\d.]+", d)])
            for d in re.findall(rf'<path class="{cls}" d="([^"]+)"', svg)]


def ink_span(page, clip_mm, axis, dpi=600):
    """Extent in mm of dark pixels inside a page rectangle."""
    k = 72 / 25.4
    px = page.get_pixmap(dpi=dpi, clip=pymupdf.Rect(*[v * k for v in clip_mm]), colorspace="gray")
    n = px.width if axis == "x" else px.height
    dark = [i for i in range(n) if any(
        px.samples[(j * px.stride + i) if axis == "x" else (i * px.stride + j)] < 128
        for j in range(px.height if axis == "x" else px.width))]
    return (dark[-1] - dark[0] + 1) * 25.4 / dpi


def test_scale(out):
    for f in sorted((out / "pages").glob("*.svg")):
        head = f.read_text()[:300]
        w, h, vw, vh = map(float, re.search(
            r'width="([\d.]+)mm" height="([\d.]+)mm" viewBox="0 0 ([\d.]+) ([\d.]+)"', head).groups())
        assert (w, h) == (vw, vh) == (215.9, 279.4), f"{f.name}: page is not Letter at 1:1"
    doc = pymupdf.open(out / "glove_letter.pdf")
    # rulers on page 1 start at (20, 24); 100 mm plus the 0.25 mm line width
    x = ink_span(doc[0], (15, 23.7, 125, 24.4), "x")
    y = ink_span(doc[0], (19.7, 23, 20.4, 130), "y")
    assert abs(x - 100.25) < 0.15 and abs(y - 100.25) < 0.15, f"rulers rasterise to {x:.2f} x {y:.2f} mm"
    for p in doc:
        assert abs(p.rect.width - 612) < 0.1 and abs(p.rect.height - 792) < 0.1
    return f"rulers rasterise to {x:.2f} x {y:.2f} mm (100 + line width), {len(doc)} Letter pages"


def test_tiles(out):
    """Move the trank tiles together by their diamonds and compare with the untiled sheet."""
    tiles = {}
    for f in sorted((out / "pages").glob("*.svg")):
        t = f.read_text()
        m = re.search(r">tile ([A-F])(\d)<", t)
        if m:
            tiles["ABCDEF".index(m[1]), int(m[2]) - 1] = t
    if not tiles:
        return "trank fits one page, nothing to rejoin"
    g = BASE["page"]
    step = (g["width"] - 2 * g["margin_x"] - g["overlap"],
            g["height"] - g["margin_top"] - g["margin_bottom"] - g["overlap"])
    whole = unary_union([affinity.translate(l, c * step[0], r * step[1])
                         for (r, c), t in tiles.items() for l in lines(t, "cut")])
    full = max(lines((out / "full_pattern.svg").read_text(), "cut"), key=lambda l: l.length)
    b, f = whole.bounds, full.bounds
    moved = affinity.translate(whole, f[0] - b[0], f[1] - b[1])
    d = max(moved.distance(full.interpolate(i / 400, normalized=True)) for i in range(401))
    assert d < 0.02, f"tiles miss the untiled outline by {d:.3f} mm"
    return f"{len(tiles)} trank tiles rejoin the full outline within {d:.3f} mm"


def test_inside_pages(out):
    """No cut line may leave the printable area, or it would silently vanish."""
    g = BASE["page"]
    for f in sorted((out / "pages").glob("*.svg")):
        for l in lines(f.read_text(), "cut"):
            b = l.bounds
            assert b[0] >= g["margin_x"] - 0.01 and b[2] <= g["width"] - g["margin_x"] + 0.01 \
                and b[1] >= g["margin_top"] - 0.01 and b[3] <= g["height"] - g["margin_bottom"] + 0.01, \
                f"{f.name}: cut line outside the margins {b}"
    return "all cut lines inside the printable area"


def test_finger_variants():
    """Any finger can be the test finger: valid pieces whose edges and tip lobes match when sewn."""
    worst = 0
    for name in mg.FINGERS:
        P = changed(fit__test_finger=name)
        for scale in P["fit"]["test_girth_scales"]:
            pcs, fg, E = mg.test_finger_pieces(P, scale, "x", 0.24)
            assert all(p.stitch.is_valid and p.cut.is_valid and p.cut.geom_type == "Polygon" for p in pcs), name
            for side in pcs[2:]:
                worst = max(worst, *(abs(mg.plen(E[k]) - mg.plen(getattr(side, k))) for k in ("palm", "back")))
            lobes = [mg.plen(mg.tip_arc(fg, 0, lambda s, k=k: s + k * fg.back_shift(s, P), -1)) for k in (-1, 1)]
            worst = max(worst, abs(lobes[0] - lobes[1]))
            # palm longer than back at the tip by the measured amount, on top of the resting curl
            got = 2 * (fg.curl_shift(fg.S, P) - fg.back_shift(fg.S, P))
            assert abs(got - P["fingers"]["tip_pad_extra"]) < 1e-9
    assert worst < 0.01, f"test finger seams differ by {worst:.3f} mm"
    return f"4 test fingers x 3 sizes, seams match within {worst:.3f} mm"


def changed(**kw):
    p = copy.deepcopy(BASE)
    for path, v in kw.items():
        *head, last = path.split("__")
        d = p
        for k in head:
            d = d[k]
        d[last] = v
    return p


def scaled(k):
    p = copy.deepcopy(BASE)
    for sec in ("hand", "thumb"):
        for key in p[sec]:
            if not key.endswith(("_deg", "ratio")):
                p[sec][key] = round(p[sec][key] * k, 2)
    for n in ("index", "middle", "ring", "little"):
        p["fingers"][n] = {a: round(b * k, 2) for a, b in p["fingers"][n].items()}
    return p


def main():
    with tempfile.TemporaryDirectory() as t:
        t = Path(t)
        r = run(BASE, t)
        assert r.returncode == 0, r.stderr
        for fn in (test_scale, test_tiles, test_inside_pages):
            print("ok  ", fn(t))
    print("ok  ", test_finger_variants())
    good = {"hand 10 % smaller": scaled(0.9), "hand 10 % larger": scaled(1.1),
            "girth scale 0.88": changed(fit__girth_scale=0.88), "girth scale 1.0": changed(fit__girth_scale=1.0),
            "stretch across": changed(fabric__greatest_stretch="width"), "no rest curl": changed(rest_pose__pattern_curl_share=0),
            "3 mm seams": changed(sewing__seam_allowance=3), "long cuff": changed(cuff__length_past_wrist=120),
            "thick cloth": changed(fabric__thickness_mm=1.2), "round fingertips": changed(fingers__tip_pad_extra=0),
            "very long pads": changed(fingers__tip_pad_extra=6)}
    bad = {"text for a number": changed(hand__palm_width_mcp="87"), "tip does not add up": changed(hand__hand_length=BASE["hand"]["hand_length"]+20),
           "fingers too fat for palm": changed(hand__palm_width_mcp=60),
           "thumb hole off the palm": changed(thumb__base_center_y=88),
           "pad length out of range": changed(fingers__tip_pad_extra=9),
           "joint past the tip": changed(fingers__little__dip_from_web=BASE["fingers"]["little"]["exposed_length"]+2)}
    def accepts(name, p):
        with tempfile.TemporaryDirectory() as t:
            r = run(p, t)
            assert r.returncode == 0, f"{name}: {r.stderr}"
            for fn in (test_scale, test_tiles, test_inside_pages):
                fn(Path(t))

    def rejects(name, p):
        with tempfile.TemporaryDirectory() as t:
            r = run(p, t)
            assert r.returncode == 1 and r.stderr.startswith("input error"), f"{name}: {r.returncode} {r.stderr[-300:]}"
            return r.stderr.strip()[13:110]

    with ThreadPoolExecutor(4) as pool:              # each case is its own generator process
        ok = {n: pool.submit(accepts, n, p) for n, p in good.items()}
        no = {n: pool.submit(rejects, n, p) for n, p in bad.items()}
        for name, f in ok.items():
            f.result()
            print("ok   accepts:", name)
        for name, f in no.items():
            print("ok   rejects:", name, "->", f.result())


if __name__ == "__main__":
    main()
