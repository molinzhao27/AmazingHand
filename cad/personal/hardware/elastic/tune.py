"""Fit return strands to hanging-weight readings. mm, g, N, MPa.

    python tune.py targets                                  # what each span must do in the hand, all digits
    python tune.py window                                   # which material stiffness a printed strand could work with
    python tune.py design readings.csv --digit index        # coupon or strand readings -> strand STL, marks, 1:1 guide
    python tune.py design --assume 52 --digit index         # first trial shape before any reading exists
    python tune.py verify strand.csv --digit index          # does a hung strand meet the targets, span by span
    python tune.py cord cord.csv --digit index              # bought cord of one gauge: best marks and what they miss

readings: specimen,span,width_mm,layers,dir,mass_g,gap_mm  (templates/). gap = distance between two marks, or from the
head's face to the first mark for the MCP span. One mass 0 row per specimen and span gives the relaxed gap.
Cord readings leave width_mm and layers empty. --scale 0.8 tunes for 80 % of the model's flexor tension.
"""

import argparse
import csv
import json
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

import strand as S

G = 9.80665e-3
OUT = S.HERE / "out"
READ, MARK, BEAD = 0.1, 0.3, 0.04  # assumed 1-sigma: caliper on the marks, mark placing (mm), printed width (mm). Replace with yours
DRAWS = 60


def read(path):
    """{(specimen, span): dict(area, e, f, up, gap0)}"""
    with open(path, newline="") as fh:
        rows = [r for r in csv.DictReader(fh) if (r.get("gap_mm") or "").strip()]
    if not rows:
        raise SystemExit(f"{path}: no readings yet")
    groups = defaultdict(list)
    for r in rows:
        groups[r["specimen"].strip(), (r.get("span") or "").strip()].append(r)
    out = {}
    for key, rs in groups.items():
        m, gap = (np.array([float(r[c]) for r in rs]) for c in ("mass_g", "gap_mm"))
        if not (m == 0).any() or (m > 0).sum() < 4:
            raise SystemExit(f"{key}: needs a mass 0 row and at least 4 loads")
        w, n = rs[0].get("width_mm"), rs[0].get("layers")
        on = m > 0
        out[key] = dict(area=S.area(float(w), int(n)) if w and n else 1.0, gap0=float(gap[m == 0].mean()), gap=gap[on], f=m[on] * G,
                        up=np.array([r["dir"].strip() != "unload" for r in rs])[on])
    return out


def fit(data, rng=None):
    """One stress curve for all specimens. With rng: resample specimens and jitter the readings."""
    items = list(data.values())
    if rng is not None:
        items = [items[i] for i in rng.integers(len(items), size=len(items))]
    jit = (lambda x: x + rng.normal(0, READ, np.shape(x))) if rng is not None else (lambda x: x)
    a = np.concatenate([np.full(len(d["f"]), d["area"]) for d in items])
    e = np.concatenate([jit(d["gap"]) / jit(d["gap0"]) - 1 for d in items])
    f = np.concatenate([d["f"] for d in items])
    sure = np.concatenate([1 / np.hypot(0.05, 1.4 * READ / np.maximum(d["gap"] - d["gap0"], 0.01)) for d in items])  # small stretches read badly
    keep = e > 0.005
    a, e, f, sure = a[keep], e[keep], f[keep], sure[keep] / sure[keep].max()
    free = len({round(v, 3) for v in a}) > 1  # dead area shows only across sizes

    def miss(p):
        return (a - (p[2] if free else 0)) * np.exp(p[0]) * e / (1 + e * p[1]) / f - 1

    fit_miss = lambda p: miss(p) * sure
    s = least_squares(fit_miss, [np.log(np.median(f / a / e)), 1.0, 0.0], bounds=([-5, 0, -0.15], [9, 60, 0.25]), loss="soft_l1", f_scale=0.05)
    c = S.Curve(float(np.exp(s.x[0])), float(1 / s.x[1]) if s.x[1] > 1e-6 else np.inf, float(s.x[2]) if free else 0.0)
    return c, float(np.sqrt(np.average(miss(s.x) ** 2, weights=sure**2))), float(e.max())


def loss(d):
    """Share of the loading force missing on the way back, at mid stretch."""
    if d["up"].all() or not d["up"].any():
        return None
    f = [np.interp(np.median(d["gap"]), np.sort(d["gap"][k]), d["f"][k][np.argsort(d["gap"][k])]) for k in (d["up"], ~d["up"])]
    return round(float(1 - f[1] / f[0]), 2)


def achieved(targets, L, areas, curve, plain=False):
    out = []
    for i, t in enumerate(targets):
        nb = (None, None) if plain else (areas[i - 1] if i else None, areas[i + 1] if i + 1 < len(areas) else None)
        out.append([curve.force(l, S.pieces(L[i], areas[i], *nb)) for l in t["length"]])
    return np.array(out)


def errors(targets, forces):
    return forces / np.array([t["force"] for t in targets]) - 1


def plan(digit, curve, scale=1.0, samples=(), plain=False):
    """Design plus what it should do, with a 90 % band from the readings, the marks and the bead width."""
    t = S.spans(digit, scale)
    L, A, _ = S.solve(t, curve, areas=[1.0] * len(t) if plain else None)
    if plain:
        sec = [(None, None)] * len(t)
    else:
        sec = [(n, round(w, 2)) for n, w, _ in map(S.section_for, A)]
        A = np.array([S.area(w, n) for n, w in sec])
    L = L.round(1)
    mid = achieved(t, L, A, curve, plain)
    rng, band = np.random.default_rng(1), []
    for c in samples:
        a = A if plain else np.array([S.area(w + rng.normal(0, BEAD), n) for n, w in sec])
        band.append(errors(t, achieved(t, L + np.diff(np.r_[0, rng.normal(0, MARK, len(t))]), a, c, plain)))
    lo, hi = np.percentile(band, (5, 95), axis=0) if band else (None, None)
    rows = []
    for i, q in enumerate(t):
        e = errors(t, mid)[i]
        rows.append(dict(span=q["span"], layers=sec[i][0], width_mm=sec[i][1], laid_mm2=None if plain else round(float(A[i]), 3),
                         mark_gap_mm=float(L[i]), stretch_when_straight_mm=round(q["straight"] - float(L[i]), 1),
                         strain_at_stop=round(q["stop"] / float(L[i]) - 1, 2),
                         rest_n=[round(q["force"][0], 2), round(float(mid[i, 0]), 2)], fist_n=[round(q["force"][1], 2), round(float(mid[i, 1]), 2)],
                         joint_off_at_rest_deg=round(float(q["force"][0] - mid[i, 0]) * q["deg_per_n"], 1), deg_per_n=round(q["deg_per_n"], 1),
                         error_pct=[round(100 * float(v), 1) for v in e],
                         band_90_pct=None if lo is None else [[round(100 * float(lo[i, k])), round(100 * float(hi[i, k]))] for k in (0, 1)]))
    return rows


def show(rows):
    print(f"{'span':5}{'layers':>7}{'width':>7}{'gap':>7}{'strain@stop':>13}   rest N want/get   fist N want/get   error %      90 % band %")
    for r in rows:
        print(f"{r['span']:5}{r['layers'] or '-':>7}{r['width_mm'] or '-':>7}{r['mark_gap_mm']:7.1f}{r['strain_at_stop']:13.2f}"
              f"   {r['rest_n'][0]:6.2f} {r['rest_n'][1]:6.2f}    {r['fist_n'][0]:6.2f} {r['fist_n'][1]:6.2f}     "
              f"{r['error_pct'][0]:5.1f} {r['error_pct'][1]:5.1f}   {r['band_90_pct'] or 'no readings'}")


def worst(rows):
    return max(abs(v) for r in rows for v in r["error_pct"])


def guide(path, title, rows, note):
    """1:1 card: lay the relaxed strand on it and mark it. Prints the outline too when the strand has one."""
    from reportlab.lib.pagesizes import letter
    from reportlab.lib.units import mm
    from reportlab.pdfgen.canvas import Canvas

    c = Canvas(str(path), pagesize=letter, invariant=1)
    c.setTitle(title)
    c.setViewerPreference("PrintScaling", "None")
    c.scale(mm, mm)
    text = lambda x, y, s, pt=9: (c.setFont("Helvetica", pt / mm), c.drawString(x, y, s))
    text(20, 262, title, 14)
    for i, s in enumerate(note):
        text(20, 254 - 5 * i, s)
    c.setLineWidth(0.3)
    c.line(20, 222, 120, 222)
    for i in range(11):
        c.line(20 + 10 * i, 222, 20 + 10 * i, 225 if i % 5 == 0 else 224)
    text(20, 216, "This bar must measure exactly 100 mm. If not, print again at 100 %, without fit to page.")
    x, y, marks = 20, 190, np.cumsum([r["mark_gap_mm"] for r in rows])
    if rows[0]["width_mm"]:
        prof, _ = S.profile([r["mark_gap_mm"] for r in rows], [(r["layers"], r["width_mm"]) for r in rows])
        for s in (-1, 1):
            p = c.beginPath()
            p.moveTo(x, y)
            for q in prof:
                p.lineTo(x + q[0], y + s * q[1] / 2)
            c.drawPath(p)
        c.rect(x - S.HEAD[1], y - S.HEAD[0] / 2, S.HEAD[1], S.HEAD[0])
    else:
        c.line(x, y, x + marks[-1] + S.TAIL, y)
        text(x - 2, y - 14, "0: front of knot", 8)
    c.line(x, y - 9, x, y + 9)
    for m, r in zip(marks, rows):
        for s in (-1, 1):
            c.line(x + m, y + 1.5 * s, x + m, y + 10 * s)
        text(x + m - 9, y + 12, f"{r['span'].upper()} clamp", 8)
        text(x + m - 5, y - 14, f"{m:.1f}", 8)
    cut = marks[-1] + S.TAIL
    c.setDash(1, 1)
    c.line(x + cut, y - 6, x + cut, y + 6)
    text(x + cut + 1, y - 7, "cut", 8)
    c.save()


def save(name, digit, rows, status, printed=True):
    OUT.mkdir(exist_ok=True)
    info = dict(status=status, digit=digit, spans=rows, marks_from_zero_mm=np.cumsum([r["mark_gap_mm"] for r in rows]).round(1).tolist())
    (OUT / f"{name}.json").write_text(json.dumps(info, indent=1) + "\n")
    guide(OUT / f"{name}.pdf", f"{digit.capitalize()} return {'strand' if printed else 'cord'}: marks at 1:1", rows,
          [status, "Lay it relaxed and straight. Zero is the face of the head (or knot). Mark every line with a fine pen.",
           "Stretch happens at assembly: each mark goes under its own M2 clamp screw."])
    if printed:
        import cadquery as cq

        prof, _ = S.profile([r["mark_gap_mm"] for r in rows], [(r["layers"], r["width_mm"]) for r in rows])
        cq.exporters.export(cq.Workplane(obj=S.solid(prof)), str(OUT / f"{name}.stl"), tolerance=0.01, angularTolerance=0.1)
    print("wrote", ", ".join(p.name for p in sorted(OUT.glob(name + ".*"))), "in out/")


def window(digit, tol=5.0):
    """Range of straight-line stiffness (MPa of laid section) that meets both forces on every span within tol %."""
    good = [E for E in range(20, 121) if worst(plan(digit, S.Curve(float(E)))) <= tol]
    return [good[0], good[-1]] if good else None


def constant(digit):
    """Best a cord of one gauge can do: stiffness in N per unit strain, and the error left in each span."""
    t = S.spans(digit)
    runs = {EA: errors(t, achieved(t, S.solve(t, S.Curve(float(EA)), areas=[1.0] * len(t))[0], [1.0] * len(t), S.Curve(float(EA)), True))
            for EA in range(12, 70)}
    EA = min(runs, key=lambda k: abs(runs[k]).max())
    return EA, (100 * runs[EA]).round().astype(int).tolist()


def verify(digit, data, scale):
    out = []
    for q in S.spans(digit, scale):
        hit = [d for (_, s), d in data.items() if s == q["span"]]
        if not hit:
            raise SystemExit(f"no readings with span = {q['span']}")
        for d in hit:
            got = []
            for k in (d["up"], ~d["up"]):  # a smooth gap-against-force curve each way, then the mean of the two forces
                if k.sum() < 4:
                    continue
                f = np.r_[0, d["f"][k]]
                fine = np.linspace(0, f.max(), 400)
                got.append(np.interp(q["length"], np.maximum.accumulate(np.polyval(np.polyfit(f, np.r_[d["gap0"], d["gap"][k]], 2), fine)), fine, right=np.nan))
            got = [None if np.isnan(v) else float(v) for v in np.mean(got, axis=0)]
            err = [None if v is None else round(100 * (v / w - 1), 1) for v, w in zip(got, q["force"])]
            out.append(dict(span=q["span"], stretched_to_mm=[round(v, 1) for v in q["length"]], want_n=[round(v, 2) for v in q["force"]],
                            got_n=[None if v is None else round(v, 2) for v in got], error_pct=err, lost_on_return=loss(d),
                            joint_off_at_rest_deg=None if got[0] is None else round((q["force"][0] - got[0]) * q["deg_per_n"], 1),
                            ok=all(v is not None and abs(v) <= 10 for v in err)))
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("what", choices=("targets", "window", "design", "verify", "cord"))
    p.add_argument("csv", nargs="?")
    p.add_argument("--digit", default="index", choices=tuple(S.FLEXOR))
    p.add_argument("--scale", type=float, default=1.0, help="share of the model's flexor tension to tune for")
    p.add_argument("--assume", type=float, help="MPa, a guess, only for a first trial shape")
    a = p.parse_args()
    if a.what == "targets":
        for n in S.FLEXOR:
            for q in S.spans(n, a.scale):
                print(f"{n:7}{q['span']:4} stretched {q['length'][0]:6.2f} -> {q['length'][1]:6.2f} mm, force {q['force'][0]:5.2f} -> {q['force'][1]:5.2f} N,"
                      f" straight {q['straight']:6.2f}, at stop {q['stop']:6.2f}" + (f", span {q['shift']:.1f} mm shorter than the model's" if q["shift"] else ""))
        return
    if a.what == "window":
        with ProcessPoolExecutor(5) as pool:  # digits are independent
            wide, plain = pool.map(window, S.FLEXOR), pool.map(constant, S.FLEXOR)
        for n, w, (EA, e) in zip(S.FLEXOR, wide, plain):
            print(f"{n:7} printed strand works from {w} MPa | one-gauge cord: best {EA} N per unit strain, rest/fist error % per span {e}")
        return
    if a.what == "design" and a.assume:
        curve, samples, status = S.Curve(a.assume), (), f"TRIAL SHAPE: assumes {a.assume:g} MPa, straight line. Not measured."
        name = f"trial_{a.digit}"
    else:
        if not a.csv:
            p.error("give the CSV with the readings")
        data = read(a.csv)
        if a.what == "verify":
            rows = verify(a.digit, data, a.scale)
            print(json.dumps(rows, indent=1))
            print("PASS: every span within 10 %" if all(r["ok"] for r in rows) else
                  "Not there. Run design on this same file: its spans work as coupons, and it gives the next strand.")
            return
        curve, rms, top = fit(data)
        rng = np.random.default_rng(0)
        samples = [fit(data, rng)[0] for _ in range(DRAWS)]
        print(f"{len(data)} specimens, fit scatter {100 * rms:.1f} %, start stiffness {curve.E:.1f}, softening strain {curve.c:.2f}, "
              f"dead area {curve.dead:.3f} mm2, measured to {top:.0%} strain, force lost on return {[loss(d) for d in data.values()]}")
        status, name = f"Fitted to {Path(a.csv).name}, {len(data)} specimens", f"{'cord' if a.what == 'cord' else 'strand'}_{a.digit}"
    rows = plan(a.digit, curve, a.scale, samples, plain=a.what == "cord")
    show(rows)
    if samples and max(r["strain_at_stop"] for r in rows) > top + 0.01:
        print("WARNING: the strand will stretch further than the readings went. Add heavier loads.")
    if a.what == "design" and worst(rows) > 5:
        s = S.best_scale(a.digit, curve)
        print(f"WARNING: this material cannot meet the targets at --scale {a.scale:g}. " +
              (f"Largest that works: --scale {s:g} (rebalance the model at that tension first)." if s else "No tension from 0.3 up works: use another material."))
    save(name, a.digit, rows, status, printed=a.what != "cord")


if __name__ == "__main__":
    main()
