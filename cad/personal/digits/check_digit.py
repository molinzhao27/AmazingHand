# /// script
# requires-python = ">=3.12,<3.13"
# dependencies = ["cadquery==2.5.2"]
# ///
"""Geometry checks on the real solids. Run: uv run --script check_digit.py [index pinky middle thumb]

Runs one process per variant (about 1 min in total) and exits non-zero on any failure.
"""

import itertools
import subprocess
import sys
from collections import Counter

from digit import (EXT_STOP_GAP, SKIN, STOP_GAP, TAB_Y, Dims, _box, _envelope, _rod, base_pocket,
                   build_digit, flexor_guides, names, pose_digit, skin_zone)

VARIANTS = {
    "index": ([44, 25, 22], [18, 16, 15], [14, 27, 9]),
    "pinky": ([33, 18, 17], [15, 13.5, 12.5], [14, 27, 9]),
    "middle": ([49, 29, 23], [18, 16.5, 15.5], [14, 27, 9]),
    "thumb": ([32, 26], [21, 19], [10, 15]),
}
EPS = 1e-3  # mm^3


def overlap(a, b):
    p, q = a.BoundingBox(), b.BoundingBox()
    if (p.xmin > q.xmax or q.xmin > p.xmax or p.ymin > q.ymax or q.ymin > p.ymax
            or p.zmin > q.zmax or q.zmin > p.zmax):
        return 0.0
    return a.intersect(b).Volume()


def open_edges(s):
    """Edges not shared by exactly two triangles in the mesh an STL export would write."""
    verts, tris = s.tessellate(0.02, 0.1)
    ids, count = {}, Counter()
    key = [ids.setdefault(tuple(round(c, 4) + 0.0 for c in v.toTuple()), len(ids)) for v in verts]
    for t in tris:
        a, b, c = (key[i] for i in t)
        if len({a, b, c}) == 3:
            count.update(tuple(sorted(e)) for e in ((a, b), (b, c), (c, a)))
    return sum(n != 2 for n in count.values())


def clashes(parts):
    return {f"{a}/{b}": round(v, 3) for a, b in itertools.combinations(parts, 2)
            if (v := overlap(parts[a], parts[b])) > EPS}


def check(name):
    L, W, rest = VARIANTS[name]
    d, parts, bad = Dims(L, W), build_digit(L, W, rest), []
    seg, n = ("base", *names(len(L))), len(L)

    def expect(ok, msg):
        if not ok:
            bad.append(msg)

    # solids: symmetric apart from the set-screw hole (a lost ear shows up here), inside the core width
    for k, s in parts.items():
        half = s.intersect(_box(-30, 0, -40, 200, -30, 30)).Volume()
        expect(s.isValid() and -0.5 < 2 * half - s.Volume() < 40, f"{k}: invalid or lopsided")
        expect((gaps := open_edges(s.copy())) == 0, f"{k}: {gaps} open mesh edges")
        w = W[max(seg.index(k) - 1, 0)] if k in seg else W[int(k[3:])]
        b = s.BoundingBox()
        expect(max(-b.xmin, b.xmax) <= w / 2 - SKIN + 0.01, f"{k}: wider than the core allowance")
    expect(abs(parts["distal"].BoundingBox().ymax - (sum(L) - SKIN)) < 0.05, "fingertip length")
    tab = parts["base"].intersect(_box(-30, 30, -40, TAB_Y[1], -30, 30))
    expect(tab.cut(base_pocket(L, W)).Volume() < EPS, "tab does not fit base_pocket()")

    # whole digit: straight, rest, and closing with all joints together
    poses = {"straight": [0] * n, "rest": rest,
             **{f"closed {int(f * 100)}%": [f * m for m in d.flex_max] for f in (.25, .5, .75, 1)}}
    for label, ang in poses.items():
        c = clashes(pose_digit(parts, L, ang))
        print(f"{name:7} {label:12} {[round(a) for a in ang]!s:15} {'clear' if not c else c}")
        expect(not c, f"{label}: {c}")

    # rigid covers of SKIN thickness, trimmed with skin_zone(), must not cost any motion
    covers = {}
    for i, k in enumerate(seg):
        y0, y1 = (d.piv[i - 1] if i else -8.0), (d.piv[i] if i < n else d.tip)
        (w0, r0), (w1, r1) = [(d.W[q], d.R[q]) for q in (max(i - 1, 0), min(i, n - 1))]
        ends = (y0 - (8 if i else 0), y1 + (8 if i < n else 0))
        full, core = [_envelope(y0, w0 + 2 * g, 2 * (r0 + g), y1, w1 + 2 * g, 2 * (r1 + g), *ends)
                      for g in (SKIN, 0.01)]
        covers[k] = full.cut(core).intersect(skin_zone(L, W, k))
    for label in ("straight", "rest", "closed 50%", "closed 100%"):
        cov, core = pose_digit(covers, L, poses[label]), pose_digit(parts, L, poses[label])
        c = clashes({f"cover {k}": s for k, s in cov.items()})
        c.update({f"cover {k}/{q}": round(v, 3) for k in cov for q in seg
                  if q != k and (v := overlap(cov[k], core[q])) > EPS})
        print(f"{name:7} {label:12} with {SKIN} mm covers: {'clear' if not c else c}")
        expect(not c, f"covers {label}: {c}")

    # each joint alone every 5 deg, both hard stops, and the free span of the flexor
    for j in range(n):
        a, b = parts[seg[j]], parts[seg[j + 1]]
        turn = lambda t: b.rotate((0, d.piv[j], 0), (1, d.piv[j], 0), -t)
        steps = [5 * i for i in range(int(d.flex_max[j] // 5) + 1)]
        worst = max(overlap(a, turn(t)) for t in steps)
        gap = min(a.distance(turn(t)) for t in (0, rest[j], d.flex_max[j]))
        expect(worst <= EPS, f"joint {j}: sweep overlap {worst:.3f} mm^3")
        lo, hi = overlap(a, turn(-EXT_STOP_GAP - 1)), overlap(a, turn(d.flex_max[j] + STOP_GAP + 1))
        expect(lo > 0.05 and hi > 0.05, f"joint {j}: missing hard stop ({lo:.3f}, {hi:.3f})")
        line = 0.0
        for t in (0, rest[j], d.flex_max[j] / 2, d.flex_max[j]):
            p, q = flexor_guides(d, j, t)
            rod = _rod((0, d.piv[j] + p[0], p[1]), (0, d.piv[j] + q[0], q[1]), 0.6)
            line = max(line, overlap(rod, a) + overlap(rod, turn(t)))
        expect(line <= EPS, f"joint {j}: flexor rubs, {line:.3f} mm^3")
        grip = (d.pin_len[j] - d.t[j] - 0.6) / 2
        expect(grip >= 2.0, f"joint {j}: pin grip {grip:.2f} mm")
        print(f"{name:7} joint {j}: 0..{d.flex_max[j]:.0f} deg clear, min gap {gap:.2f} mm, stops at "
              f"-{EXT_STOP_GAP:.0f}/+{d.flex_max[j] + STOP_GAP:.0f} deg, pin 2x{d.pin_len[j]} "
              f"grips {grip:.1f} mm per ear")
    print(f"{name:7} {'PASS' if not bad else 'FAIL: ' + '; '.join(bad)}")
    return not bad


if __name__ == "__main__":
    todo = sys.argv[1:] or list(VARIANTS)
    if len(todo) == 1:
        sys.exit(0 if check(todo[0]) else 1)
    jobs = [subprocess.Popen([sys.executable, __file__, v], stdout=subprocess.PIPE, text=True) for v in todo]
    ok = True
    for job in jobs:
        try:
            out, _ = job.communicate(timeout=300)
        except subprocess.TimeoutExpired:
            job.kill()
            out, ok = "TIMEOUT\n", False
        print(out)
        ok &= job.returncode == 0
    sys.exit(0 if ok else 1)
