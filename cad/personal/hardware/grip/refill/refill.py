"""Choose break-link tongue widths from test breaks and print more of just those. mm, N, MPa.

    python refill.py pick --tongue 1.8 --grams 1010 985 1030      widths for this lead lot, from splitter-link breaks
    python refill.py pick --web 3.1 --grams 480 505 512           the same from spread-lane breaks
    python refill.py make                                         slice both plates for choice.json
    python refill.py make --assist 1.8 --main 1.4 [--copies 3]    change the splitter widths, then slice that plate only
    python refill.py make --spread 3.8 3.45 3.1 3.1               index middle ring little, slice that plate only
    python refill.py check                                        open the saved plates and list what is short

The shapes are the existing STLs of ../equalizer and ../spread_tune, not redrawn. Predicted breaks are bending sums for
sorting widths. They are not a strength claim: ten breaks with the chosen width decide.
"""

import argparse
import importlib.util
import json
import sys
import tempfile
from collections import Counter
from math import pi
from pathlib import Path
from statistics import mean, stdev

import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
GRIP = HERE.parent
sys.path[:0] = [p for p in (str(GRIP / "equalizer"), str(GRIP.parents[1])) if p not in sys.path]
import balance as eq  # noqa: E402

FINGERS = eq.FINGERS
CHOICE, PLATES = HERE / "choice.json", HERE / "plates"
TONGUES = tuple(sorted(float(p.stem.rsplit("_", 1)[1]) for p in (GRIP / "equalizer/stl/links").glob("link_hand_*.stl")))
SPREAD = json.loads((GRIP / "spread_tune/parts.json").read_text())
WEBS, FORK = tuple(SPREAD["webs"]), SPREAD["fork_inside"]
AIM = json.loads((GRIP / "spread_tune/report.json").read_text())["break_target_N"]
BAND = json.loads((GRIP / "equalizer/report.json").read_text())["break_pins"]
K_UPPER = 2.91          # as ../equalizer/card.py, ten breaks
LEAST_SCATTER = 0.03    # ASSUMED, as ../weak_link: do not count on breaks closer together than this
G = 9.81e-3             # N per gram


def newton(width, mpa, inside):
    """The formula of ../equalizer/balance.py and ../spread_tune/model.py for either link."""
    return 4 * pi * eq.LEAD_D**3 / 32 * mpa / (inside - width)


def lead(width, grams, inside):
    """Bending strength that explains these breaks in this link, and their scatter (None under three readings)."""
    if not grams or min(grams) <= 0:
        raise ValueError("break readings must be above zero")
    return mean(grams) * G / newton(width, 1.0, inside), stdev(grams) / mean(grams) if len(grams) > 2 else None


def splitter(kind, mpa):
    """(width or None, predicted N, largest scatter it can take). Predicted break stays in the CAD band for the worst printed unit."""
    b, rows = BAND[kind], []
    for t in TONGUES:
        f = newton(t, mpa, eq.CLEVIS)
        room = (b["ceiling_N"] / f - 1) / K_UPPER
        if f >= b["floor_worst_unit_N"] and room >= LEAST_SCATTER:
            rows.append((abs(f - b["target_N"]), t, f, room))
    return min(rows)[1:] if rows else (None, None, None)


def spread(finger, mpa):
    """(web or None, predicted N). Nearest break to the lane's aim, as ../spread_tune/bench.py."""
    ideal = FORK - newton(FORK - 1, mpa, FORK) / AIM[finger]
    if not WEBS[0] - 0.2 <= ideal <= WEBS[-1] + 0.2:
        return None, None
    w = min(WEBS, key=lambda w: abs(newton(w, mpa, FORK) - AIM[finger]))
    return w, newton(w, mpa, FORK)


def pick(width, grams, inside):
    mpa, cv = lead(width, grams, inside)
    print(f"Lead lot: about {mpa:.0f} MPa" + (f", scatter {100 * cv:.1f} %" if cv is not None else ". Break at least three to see the scatter"))
    got, good = {}, True
    for k in ("assist", "main"):
        t, f, room = splitter(k, mpa)
        got[k] = t
        fits = t is not None and (cv is None or cv <= room)
        good &= fits
        print(f"  {k:7s}" + ("NO WIDTH FITS this lot. Use another lead or link" if t is None else
              f"{t:.1f} mm, predicted {f:.1f} N, scatter must stay under {100 * room:.1f} %" + ("" if fits else "  YOURS IS LARGER")))
    webs = {f: spread(f, mpa) for f in FINGERS}
    for f, (w, n) in webs.items():
        print(f"  {f:7s}" + ("no web fits" if w is None else f"{w:.2f} mm, predicted {n:.1f} N"))
    if good:
        print(f"python refill.py make --assist {got['assist']} --main {got['main']}")
    if all(w for w, _ in webs.values()):
        print("python refill.py make --spread", *(w for w, _ in webs.values()))
    print("Predictions only. Break ten with each chosen width before fitting it.")
    return good


# ---------------------------------------------------------------- what a choice needs, and what a plate holds
def validate(c):
    s = c["splitter"]
    for k in ("assist_mm", "main_mm"):
        if s[k] not in TONGUES:
            raise ValueError(f"{k} {s[k]}: choose one of {TONGUES}")
    if type(s["copies_of_each"]) is not int or not 1 <= s["copies_of_each"] <= 24:
        raise ValueError("copies_of_each must be a whole number from 1 to 24")
    if set(c["spread"]) != set(FINGERS) or any(w not in WEBS for w in c["spread"].values()):
        raise ValueError(f"spread needs {FINGERS}, each one of {WEBS}")
    return c


def wanted(c):
    """{plate: Counter of (kind, width)}. One assist and one main tongue per finger, whatever number the plate was asked for."""
    s = c["splitter"]
    return {"splitter_tongues": Counter({("splitter", s["assist_mm"]): 4}) + Counter({("splitter", s["main_mm"]): 4}),
            "spread_tongues": Counter(("spread", w) for w in c["spread"].values())}


def jobs(c):
    """{plate: Counter of source STL}."""
    s, n = c["splitter"], c["splitter"]["copies_of_each"]
    link = lambda t: GRIP / f"equalizer/stl/links/link_hand_{t:.1f}.stl"  # noqa: E731
    web = lambda w: GRIP / ("spread_tune/stl/tongue_" + f"{w:.2f}".replace(".", "p") + ".stl")  # noqa: E731
    return {"splitter_tongues": Counter({link(s["assist_mm"]): n}) + Counter({link(s["main_mm"]): n}),
            "spread_tongues": Counter(web(w) for w in c["spread"].values())}


def gauge(mesh):
    """(kind, width) measured on the mesh where it carries the lead, in any quarter turn. File names are not trusted."""
    length = max(mesh.extents[:2])
    kind, sizes = ("splitter", TONGUES) if length < 12 else ("spread", WEBS)
    axis = int(np.argmax(mesh.extents[:2]))
    normal, ends = np.eye(3)[axis], []
    for at in (mesh.bounds[0, axis] + 0.5, mesh.bounds[1, axis] - 0.5):
        p = mesh.section(normal, normal * at).vertices
        ends.append(np.ptp(p[p[:, 2] > mesh.bounds[1, 2] - 0.5][:, 1 - axis]))   # the spread web stands on a full-width floor
    w = min(ends)
    near = min(sizes, key=lambda s: abs(s - w))
    if abs(near - w) > 0.02:
        raise ValueError(f"{kind} tongue is {w:.3f} mm wide, not a listed size")
    return kind, near


def held(path):
    from hardware.grip.reconcile.check import objects
    return Counter(gauge(mesh) for _, mesh in objects(path))


def short(have, want):
    return {f"{k} {w:g} mm": n - have[k, w] for (k, w), n in want.items() if have[k, w] < n}


def check(c=None, plates=PLATES):
    """{plate: what is missing} for four fingers. The one-of-each sample plates are not counted."""
    return {n: short(held(plates / f"{n}.3mf"), want) for n, want in wanted(validate(c or json.loads(CHOICE.read_text()))).items()}


# ---------------------------------------------------------------- slicing
def make(c, names):
    spec = importlib.util.spec_from_file_location("hand_slicing", GRIP.parents[1] / "printing/check_slicing.py")
    hand = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(hand)              # 240 s limit on every slicer call, network denied, G-code thrown away
    PLATES.mkdir(exist_ok=True)
    good = True
    for name in names:
        with tempfile.TemporaryDirectory() as t:
            root, files = Path(t), []
            for src, n in sorted(jobs(c)[name].items()):
                for k in range(1, n + 1):
                    files.append(root / f"{src.stem}_{k}.stl")
                    files[-1].write_bytes(src.read_bytes())
            r = hand.job(name, files, False, root, False)
            clean = root / name / "clean.3mf"
            missing = short(held(clean), wanted(c)[name])
            r["checks"]["widths_and_count_measured_in_3mf"] = held(clean) == Counter({gauge(trimesh.load(s)): n for s, n in jobs(c)[name].items()})
            bad = [k for k, v in r["checks"].items() if not v]
            good &= not bad
            if not bad:
                (PLATES / f"{name}.3mf").write_bytes(clean.read_bytes())
                r = {"status": "sliced only, nothing printed or loaded", "choice": c["splitter" if name.startswith("splitter") else "spread"], **r}
                (PLATES / f"{name}.json").write_text(json.dumps(r, indent=1, default=str) + "\n")
        print(name, r["time"], r["grams_total"], "g", r["slicer_warnings"], bad or "all checks pass", f"SHORT for four fingers: {missing}" if missing else "enough for four fingers")
    return good


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="do", required=True)
    p = sub.add_parser("pick")
    link = p.add_mutually_exclusive_group(required=True)
    link.add_argument("--tongue", type=float, choices=TONGUES, help="splitter link you broke")
    link.add_argument("--web", type=float, choices=WEBS, help="spread-lane tongue you broke")
    p.add_argument("--grams", type=float, nargs="+", required=True, help="everything hanging on the link at the break")
    p = sub.add_parser("make")
    p.add_argument("--assist", type=float)
    p.add_argument("--main", type=float)
    p.add_argument("--copies", type=int)
    p.add_argument("--spread", type=float, nargs=4, metavar=("INDEX", "MIDDLE", "RING", "LITTLE"))
    sub.add_parser("check")
    a = ap.parse_args()
    if a.do == "pick":
        return not (pick(a.tongue, a.grams, eq.CLEVIS) if a.tongue else pick(a.web, a.grams, FORK))
    c = json.loads(CHOICE.read_text())
    if a.do == "check":
        r = check(c)
        for n, miss in r.items():
            print(n, f"SHORT {miss}" if miss else "enough for four fingers")
        return any(r.values())
    new = {k: v for k, v in (("assist_mm", a.assist), ("main_mm", a.main), ("copies_of_each", a.copies)) if v is not None}
    c["splitter"] |= new
    if a.spread:
        c["spread"] = dict(zip(FINGERS, a.spread))
    try:
        validate(c)
    except ValueError as e:
        ap.error(str(e))
    if a.assist or a.main or a.spread:
        c["basis"] = "Widths given on the command line. Write the lead brand, box and ten breaks on the setup card"
    names = [n for n, on in (("splitter_tongues", new), ("spread_tongues", a.spread)) if on] or list(jobs(c))
    if not make(c, names):
        return 1                               # choice.json still describes the saved plates
    CHOICE.write_text(json.dumps(c, indent=1) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
