# /// script
# requires-python = ">=3.11"
# dependencies = ["numpy", "scipy", "trimesh", "networkx", "shapely>=2.0", "pymupdf>=1.24"]
# ///
"""Compare the finger caps of the pattern with the modelled fingertips: uv run check_tips.py

Measures ../models/spread.stl (fingers straight) and reads ../rig.py for the bone axes. Changes
nothing. Geometry only: it knows nothing about how a real cloth stretches or slips.
"""
import argparse, math, sys
from pathlib import Path

import numpy as np
import trimesh

import make_glove as mg

HERE = Path(__file__).resolve().parent
sys.path.insert(1, str(HERE.parent))
from rig import Hand, apply  # noqa: E402

REACH = 18.0                       # mm of finger looked at, back from the tip
DEPTHS = (1, 2, 3, 4, 6, 8, 10, 12, 15, 18)


def body_tip(mesh, frame):
    """Pad path, nail path and girth at each depth below the highest point of a straight finger."""
    m = trimesh.Trimesh(apply(np.linalg.inv(frame), mesh.vertices), mesh.faces, process=False)
    v = m.vertices
    near = v[(abs(v[:, 0]) < 9) & (abs(v[:, 2]) < 12) & (v[:, 1] > 0)]
    end = near[:, 1].max()
    line = max((p for p in m.section([1, 0, 0], [0, 0, 0]).discrete if p[:, 1].max() > end - 1),
               key=lambda p: p[:, 1].max())[:-1]
    line = np.roll(line, -line[:, 1].argmax(), axis=0)
    paths = []
    for c in (line, np.r_[line[:1], line[:0:-1]]):
        c = c[:np.argmax(c[:, 1] < end - REACH - 2) + 1]
        s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(c, axis=0), axis=1))]
        down = np.maximum.accumulate(line[0, 1] - c[:, 1])
        paths.append((c[-1, 2], [float(np.interp(d, down, s)) for d in DEPTHS]))
    (_, pad), (_, nail) = sorted(paths)                    # the pad is on the -z side
    girth = []
    for d in DEPTHS:
        rings = [p for p in m.section([0, 1, 0], [0, end - d, 0]).discrete
                 if np.linalg.norm(p.mean(axis=0)[[0, 2]]) < 6]
        girth.append(max(np.linalg.norm(np.diff(p, axis=0), axis=1).sum() for p in rings))
    return np.array(pad), np.array(nail), np.array(girth), line[0, 2]


def fingers_of(P):
    sc, H = P["fit"]["girth_scale"], P["hand"]
    fs = {n: mg.Finger(n, P, sc) for n in mg.FINGERS}
    half = sc * (mg.ellipse_girth(H["palm_width_mcp"], H["palm_depth_mcp"])
                 + math.pi * P["fabric"]["thickness_mm"]) / 2
    h, _ = mg.solve_fourchette_width(P, fs, half)
    for f in fs.values():
        f.h0 = h
    return fs


def compare(P):
    hand, mesh, out = Hand(), trimesh.load(HERE.parent / "models/spread.stl"), {}
    for (n, f), frame in zip(fingers_of(P).items(), hand.frames("spread")[:, 1]):
        pad, nail, girth, apex = body_tip(mesh, frame)
        mid = (pad + nail) / 2
        # palm and back panel length over the tip; the resting curl is left out, this finger is straight
        palm, back = mid[-1] + f.tip_shift(f.S), mid[-1] - f.tip_shift(f.S)
        cloth = np.array([2 * f.f(f.S - p) + f.sides * f.h(f.S - p) for p in mid])
        ease = 100 * (cloth / girth - 1)
        out[n] = dict(apex=apex, extra=pad[-1] - nail[-1],
                      seam=pad[-1] - palm * (pad[-1] + nail[-1]) / (palm + back),
                      ease=ease, ratio=girth[7] / math.pi / f.q["diameter"])
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("input", nargs="?", default=HERE / "hand_input.json")
    r = compare(mg.load(ap.parse_args().input))
    print("Model: tip apex above the bone axis, pad side longer than nail side over the last 18 mm,\n"
          "girth 12 mm below the tip / base diameter. Pattern: where the tip seam lands (+ = down on the pad)\n")
    print("          apex   pad extra   tip ratio   seam off apex")
    for n, d in r.items():
        print(f"{n:<8} {d['apex']:5.1f} {d['extra']:9.1f} {d['ratio']:11.2f} {d['seam']:+13.1f}")
    print("\nCloth girth against the model's girth in %, by mm below the tip (+ = loose, - = stretched)")
    print("        " + "".join(f"{d:>7}" for d in DEPTHS))
    for n, d in r.items():
        print(f"{n:<8}" + "".join(f"{e:+7.0f}" for e in d["ease"]))
    bad = [n for n, d in r.items() if abs(d["seam"]) > 0.5 or d["ease"][-4:].max() > 5]
    if bad:
        sys.exit(f"\nre-measure tip_pad_extra / tip_diameter_ratio: {', '.join(bad)} "
                 "(seam more than 0.5 mm off the apex, or more than 5 % loose 10 to 18 mm below the tip)")
    print("\nok: tip seams within 0.5 mm of the apex, no more than 5 % loose 10 to 18 mm below the tip")


if __name__ == "__main__":
    main()
