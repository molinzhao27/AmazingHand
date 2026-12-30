"""Turn the filled-in test card into plain results. Standard library only.

    python slip.py readings.csv [--squeeze N] [--out results.json]

Exit codes: 0 every gate passed, 1 something failed, 2 not finished, 3 the file or the setup is wrong.
Blank rows are ignored. Rows count in the order written. --squeeze is the measured sum of all contact forces on the
bottle in newtons. Leave it out and the report says how much would be needed.
"""
import argparse
import csv
import json
import statistics as st
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
TARGET = json.loads((HERE.parent / "target.json").read_text())
G = 9.81
MASS, HOLD, MARGIN = TARGET["filled_mass_g"], TARGET["hold_seconds"], TARGET["static_margin"]
STEPS = (30, 265, MASS)          # g: empty, half, full bottle
CONDITIONS = ("dry", "damp")
FINGERS = ("index", "middle", "ring", "little", "thumb")
MIN_PULLS, REPEATS = 5, 3
SLIDE_LIMIT = 2.0                # mm in one hold
RETURN_LIMIT = 3.0               # mm further from open than the bare finger, after 20 cycles
PULL_LIMIT = 3.0                 # N extra on a bend line at the bottle pose
MASS_TOL = 5                     # g
FIELDS = ["test", "condition", "item", "normal_N", "pull_N", "load_g", "seconds", "slide_mm", "slid_where", "bare", "gloved",
          "power", "catch", "caught_film", "notes"]


class CardError(ValueError):
    pass


def number(row, key, line, low=0.0):
    text = (row.get(key) or "").strip()
    try:
        v = float(text)
    except ValueError:
        raise CardError(f"line {line}: {key} needs a number, found '{text}'") from None
    if not low <= v < 1e5:  # also rejects nan
        raise CardError(f"line {line}: {key} = {text} is out of range")
    return v


def word(row, key, line, allowed):
    v = (row.get(key) or "").strip().lower()
    if v not in allowed:
        raise CardError(f"line {line}: {key} must be one of {', '.join(allowed)}, found '{v}'")
    return v


def read(path):
    with open(path, newline="") as f:
        rd = csv.DictReader(f)
        missing = [k for k in FIELDS if k not in (rd.fieldnames or [])]
        if missing:
            raise CardError("missing columns: " + ", ".join(missing))
        measured = ("normal_N", "pull_N", "slide_mm", "bare", "gloved", "seconds")
        return [(rd.line_num, r) for r in rd if any((r.get(k) or "").strip() for k in measured)]


def verdict(done, good):
    return "not finished" if not done else "pass" if good else "fail"


def slip(rows, squeeze):
    out = {}
    for c in CONDITIONS:
        mu, inside = [], 0
        for line, r in rows:
            if r["test"].strip().lower() == "slip" and word(r, "condition", line, CONDITIONS) == c:
                mu.append(number(r, "pull_N", line) / number(r, "normal_N", line, 0.2))
                inside += word(r, "slid_where", line, ("outside", "inside")) == "inside"
        if len(mu) < MIN_PULLS:
            out[c] = {"pulls": len(mu), "result": "not finished"}
            continue
        low = max(0.0, min(min(mu), st.mean(mu) - 2 * st.stdev(mu)))
        need = MARGIN * MASS / 1000 * G / low if low > 0.01 else None
        ok = None if squeeze is None else need is not None and squeeze >= need
        out[c] = {"pulls": len(mu), "mean": round(st.mean(mu), 3), "sd": round(st.stdev(mu), 3), "low": round(low, 3),
                  "slid_inside_glove": inside, "squeeze_needed_N": need and round(need, 1),
                  "result": "measured" if ok is None else "pass" if ok else "fail"}
    return out


def returns(rows):
    out = {}
    for kind, limit in (("return", RETURN_LIMIT), ("linepull", PULL_LIMIT)):
        for n in FINGERS:
            v, caught = [], 0
            for line, r in rows:
                if r["test"].strip().lower() == kind and word(r, "item", line, FINGERS) == n:
                    if word(r, "power", line, ("off", "on")) != "off":
                        raise CardError(f"line {line}: this card is for unpowered tests only")
                    v.append(number(r, "gloved", line) - number(r, "bare", line))
                    caught += word(r, "caught_film", line, ("no", "yes")) == "yes"
            done = len(v) >= REPEATS
            out.setdefault(kind, {})[n] = {"readings": len(v), "worst_change": round(max(v), 2) if v else None, "limit": limit,
                                           "film_caught": caught, "result": "fail" if caught else verdict(done, done and max(v) <= limit)}
    return out


def holds(rows):
    """Each load needs three passes in a row before the next one may be tried."""
    out = {}
    for c in CONDITIONS:
        good, tries = dict.fromkeys(STEPS, 0), dict.fromkeys(STEPS, 0)
        for line, r in rows:
            if r["test"].strip().lower() != "hold" or word(r, "condition", line, CONDITIONS) != c:
                continue
            if word(r, "power", line, ("off", "on")) != "off":
                raise CardError(f"line {line}: holds are unpowered. Take the reading out and repeat with power off")
            if word(r, "catch", line, ("no", "yes")) != "yes":
                raise CardError(f"line {line}: no catch under the bottle. Do not continue")
            g = number(r, "load_g", line)
            step = next((s for s in STEPS if abs(g - s) <= MASS_TOL), None)
            if step is None:
                raise CardError(f"line {line}: weigh the bottle to {', '.join(map(str, STEPS))} g within {MASS_TOL} g")
            for lower in STEPS[: STEPS.index(step)]:
                if good[lower] < REPEATS:
                    raise CardError(f"line {line}: {step} g tried before {lower} g {c} passed {REPEATS} times")
            if step == MASS and c == "damp" and out["dry"][str(MASS)]["result"] != "pass":
                raise CardError(f"line {line}: full damp bottle tried before the dry one passed")
            tries[step] += 1
            ok = number(r, "seconds", line) >= HOLD and number(r, "slide_mm", line) <= SLIDE_LIMIT
            good[step] = good[step] + 1 if ok else 0
            if not ok:  # a failed step also withdraws the steps above it
                for higher in STEPS[STEPS.index(step) + 1:]:
                    good[higher] = 0
        out[c] = {str(s): {"tries": tries[s], "passes_in_a_row": good[s],
                           "result": "not finished" if not tries[s] else "pass" if good[s] >= REPEATS else
                           "fail" if good[s] == 0 else "not finished"} for s in STEPS}
    return out


def margins(rows, held):
    """Pull down on the held full bottle until it slips. Bottle weight plus pull must reach twice the weight."""
    out, w = {}, MASS / 1000 * G
    for c in CONDITIONS:
        v = []
        for line, r in rows:
            if r["test"].strip().lower() == "margin" and word(r, "condition", line, CONDITIONS) == c:
                if word(r, "power", line, ("off", "on")) != "off" or word(r, "catch", line, ("no", "yes")) != "yes":
                    raise CardError(f"line {line}: margin pulls need power off and the catch in place")
                if held[c][str(MASS)]["result"] != "pass":
                    raise CardError(f"line {line}: margin pull before the {MASS} g {c} holds passed")
                v.append(1 + number(r, "pull_N", line) / w)
        done = len(v) >= REPEATS
        out[c] = {"pulls": len(v), "lowest_margin": round(min(v), 2) if v else None, "wanted": MARGIN,
                  "result": verdict(done, done and min(v) >= MARGIN)}
    return out


def reduce(path, squeeze=None):
    rows = read(path)
    known = ("slip", "return", "linepull", "hold", "margin")
    for line, r in rows:
        word(r, "test", line, known)
    if squeeze is not None and not 0 < squeeze < 500:
        raise CardError("--squeeze must be between 0 and 500 N")
    held = holds(rows)
    out = {"slip": slip(rows, squeeze), **returns(rows), "hold": held, "margin": margins(rows, held)}
    marks = [v["result"] for v in out["slip"].values()] + [v["result"] for k in ("return", "linepull", "margin") for v in out[k].values()]
    marks += [v["result"] for c in held.values() for v in c.values()]
    out["overall"] = "fail" if "fail" in marks else "not finished" if "not finished" in marks else "pass"
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("csv", type=Path)
    ap.add_argument("--squeeze", type=float)
    ap.add_argument("--out", type=Path)
    a = ap.parse_args(argv)
    try:
        out = reduce(a.csv, a.squeeze)
    except (CardError, OSError) as e:
        print("STOP:", e, file=sys.stderr)
        return 3
    if a.out:
        a.out.write_text(json.dumps(out, indent=1) + "\n")
    for k, rows in out.items():
        if isinstance(rows, dict):
            for n, v in rows.items():
                for s, r in ([(n, v)] if "result" in v else [(f"{n} {g} g", w) for g, w in v.items()]):
                    print(f"{k:9}{s:14}{r['result']:13}" + "  ".join(f"{x}={y}" for x, y in r.items() if x != "result"))
    print("overall:", out["overall"])
    return {"pass": 0, "fail": 1}.get(out["overall"], 2)


if __name__ == "__main__":
    sys.exit(main())
