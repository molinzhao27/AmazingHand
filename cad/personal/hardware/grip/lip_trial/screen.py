"""Weights and pass rules for breaking throwaway knuckle ends by hand. Plain Python, no motor, nothing on the hand.

    python screen.py                    writes a blank readings.csv
    python screen.py my_readings.csv    judges a filled copy

Exit code 0 only for SCREEN PASSED. That word means "no reason found to stop". It is not a load rating and raises no
limit by itself.
"""

import csv
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
G = 9.81
WORK, LINK_MOST = 7.9, 12.0  # N: asked of the assist line; most the desk break link may let through
FLOOR = 2 * LINK_MOST  # the equalizer allows its link at most half the weakest part, so the part must hold twice the link
STEPS = (200, 510, 810, 1225, 1500, 1750, 2000, 2250, 2450)  # g, one minute each
STOP = 2650  # g with hook and bottle. The last step is the end even if nothing broke
HOLD_G, HOLD_H = 810, 24  # the working pull, one day
FINGERS = ("index", "middle", "ring", "little")
PRINTS = (1, 2, 3)  # the same plate printed three times, not three copies on one plate
LINE_ONLY = 3
CREEP = 0.30  # mm more movement in a day than the line and knot alone
SEEN = 0.15  # mm, what a phone photo with a scale resolves. Repeat photos must agree this well
WEAK_SHARE = 0.75  # the weak control must break at or below this share of the good index samples
FIELDS = ["sample", "print", "hold_mm_start", "hold_mm_end", "hold_hours", "largest_held_g", "broke_at_g", "what_broke", "photo_repeat_mm", "marks_before", "notes"]
BREAKS = ("lip", "slot_wall", "knot_pocket", "layers", "line", "knot", "clamp", "nothing")
PLASTIC = BREAKS[:4]


def grams(newton):
    return 1000 * newton / G


def blank():
    rows = [("line_only", i) for i in range(1, LINE_ONLY + 1)]
    for p in PRINTS:
        rows += [(n, p) for n in (*FINGERS, "index_no_wall", "index_weak")]
    return [{"sample": n, "print": p} for n, p in rows]


def number(row, key):
    try:
        return float(row[key])
    except (KeyError, TypeError, ValueError):
        return None


def moved(row):
    a, b, h = (number(row, k) for k in ("hold_mm_start", "hold_mm_end", "hold_hours"))
    return None if None in (a, b, h) or h < HOLD_H else b - a


def strength(row):
    """Largest weight held for its full minute, and the name of what let go."""
    return number(row, "largest_held_g") or 0.0, (row.get("what_broke") or "").strip()


def judge(rows):
    """(verdict, reasons, facts). Faults of the method come first: with one of them no sample counts."""
    void, reject, facts = [], [], {}
    pick = lambda n: [r for r in rows if r["sample"] == n and number(r, "largest_held_g") is not None]
    for n in ("line_only", *FINGERS, "index_no_wall", "index_weak"):
        got, want = {r["print"] for r in pick(n)}, {str(p) for p in (range(1, LINE_ONLY + 1) if n == "line_only" else PRINTS)}
        if got != want or len(pick(n)) != len(want):
            void.append(f"{n}: needs one full row for each of {', '.join(sorted(want))}")
    for r in rows:
        name = f"{r['sample']} {r['print']}"
        held, broke = strength(r)
        if number(r, "largest_held_g") is None:
            continue
        if broke not in BREAKS:
            void.append(f"{name}: what_broke must be one of {', '.join(BREAKS)}")
        if held > STOP:
            void.append(f"{name}: hung {held:.0f} g, the test ends at {STOP} g")
        if broke == "nothing" and held < STEPS[-1]:
            void.append(f"{name}: stopped at {held:.0f} g without a break")
        at = number(r, "broke_at_g")
        if broke != "nothing" and (at is None or at < held):
            void.append(f"{name}: write down the weight at which it broke")
        if moved(r) is None and not (broke in PLASTIC and at is not None and at <= HOLD_G) and r["sample"] != "index_weak":
            void.append(f"{name}: no {HOLD_H} h hold")
        if moved(r) is not None and (number(r, "photo_repeat_mm") is None or number(r, "photo_repeat_mm") > SEEN):
            void.append(f"{name}: two photos of the same state must agree within {SEEN} mm")
    # The line, its knot and the clamp must outlive the samples.
    lines = pick("line_only")
    if any(strength(r)[0] < STEPS[-1] for r in lines):
        void.append(f"the line and knot alone must hold {STEPS[-1]} g every time, or a broken line hides the plastic")
    base = [m for r in lines if (m := moved(r)) is not None]
    for n in (*FINGERS, "index_no_wall"):
        for r in pick(n):
            held, broke = strength(r)
            if broke in ("line", "knot", "clamp") and held < STEPS[-1]:
                void.append(f"{n} {r['print']}: the {broke} let go first, print and test that one again")
    # The test must be able to see a bad lip.
    good, weak = [strength(r)[0] for r in pick("index")], [strength(r) for r in pick("index_weak")]
    if good and weak:
        facts["weak_control_g"], facts["index_g"] = [w for w, _ in weak], good
        if max(w for w, _ in weak) > WEAK_SHARE * min(good) or any(b not in PLASTIC for _, b in weak):
            void.append("the weak control did not break clearly earlier than the real index, so this test cannot tell a bad lip")
    if void:
        return "NO RESULT", void, facts
    for n in FINGERS:
        for r in pick(n):
            held, _ = strength(r)
            if held < grams(FLOOR):
                reject.append(f"{n} {r['print']}: held {held:.0f} g, needs {STEPS[-1]} g")
            more = (moved(r) if moved(r) is not None else 99) - sum(base) / len(base)
            if more > CREEP:
                reject.append(f"{n} {r['print']}: the lip or knot seat moved {more:.2f} mm more than the line alone in {HOLD_H} h" if more < 50 else f"{n} {r['print']}: broke at or below the working pull")
            if (r.get("marks_before") or "").strip().lower() not in ("", "none", "no"):
                reject.append(f"{n} {r['print']}: {r['marks_before']} seen after the hold")
    facts["lowest_real_g"] = min(strength(r)[0] for n in FINGERS for r in pick(n))
    count = len(FINGERS) * len(PRINTS)
    facts["still_possible_bad_share"] = round(1 - 0.05 ** (1 / count), 2)
    wall = [strength(r)[0] for r in pick("index_no_wall")]
    facts["slot_wall_matters"] = min(wall) < 0.8 * min(good)
    return ("REJECT" if reject else "SCREEN PASSED"), reject, facts


def main():
    if len(sys.argv) < 2:
        with open(HERE / "readings.csv", "w", newline="") as f:
            w = csv.DictWriter(f, FIELDS)
            w.writeheader()
            w.writerows(blank())
        print(f"readings.csv: {len(blank())} rows. {WORK} N is {grams(WORK):.0f} g, {FLOOR:.0f} N is {grams(FLOOR):.0f} g")
        return
    with open(sys.argv[1], newline="") as f:
        verdict, why, facts = judge(list(csv.DictReader(f)))
    print(verdict, *why, sep="\n  ")
    print(facts)
    if verdict == "SCREEN PASSED":
        print(f"No sample gave a reason to stop. With this few, up to {facts['still_possible_bad_share']:.0%} of parts could still be bad.\n"
              "This is no load rating. The assist cap on the hand stays at 5 N until its owner changes it.")
    raise SystemExit(0 if verdict == "SCREEN PASSED" else 1)


if __name__ == "__main__":
    main()
