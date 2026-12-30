"""Setup cards for the four units, and the pass or fail sums for a filled one.

    python card.py                 writes setup_cards.pdf and setup_template.csv
    python card.py check my.csv    judges a filled copy of the template
"""

import csv
import sys
from statistics import mean, stdev

import balance as m

G = 9.81
UNITS = {f: f"EQ-{i}-{f.upper()}" for i, f in enumerate(m.FINGERS, 1)}
K_UPPER = 2.91                    # one-sided 95 % / 95 % tolerance factor for ten normal samples
LIFT_MAX_G, SPREAD_MAX_G = 880, 90
ROWS = [                          # key, label, unit, what to expect
    ("groove_ground_mm", "Input pulley, large groove floor diameter", "mm", "22.30 +-0.20"),
    ("groove_input_mm", "Input pulley, small groove floor diameter", "mm", "10.90 +-0.20"),
    ("groove_main_mm", "Output pulley, large groove floor diameter", "mm", "22.30 +-0.20"),
    ("groove_assist_mm", "Output pulley, small groove floor diameter", "mm", "14.70 +-0.20"),
    ("travel_ratio", "Drum line moved / carriage moved, over 20 mm of carriage", "", "1.48 to 1.52"),
    ("lift_g", "Steady pull that lifts 714 g + 479 g", "g", f"about 830, at most {LIFT_MAX_G}"),
    ("lower_g", "Steady pull that lets them down slowly", "g", f"about 790, within {SPREAD_MAX_G} of the lift"),
    ("tilt_main_g", "Extra on main until it sinks", "g", "at most 60"),
    ("tilt_assist_g", "Extra on assist until it sinks", "g", "at most 90"),
    ("weakest_part_N", "Weakest measured part in either tendon", "N", "ceiling is half of this, or 12 N"),
    ("assist_work_N", "Highest working pull, assist", "N", "floor is 1.25 x this"),
    ("main_work_N", "Highest working pull, main", "N", "floor is 1.25 x this"),
    ("proof_assist_g", "Fitted assist link held for 10 s", "g", "at least the floor, about 960"),
    ("proof_main_g", "Fitted main link held for 10 s", "g", "at least the floor, about 640"),
]
TEXT = [("serial", "Serial"), ("date", "Date"), ("link_type", "Link: lead or loop"), ("lot", "Lead or line, brand, size, lot"),
        ("tongue_assist_mm", "Tongue, assist"), ("tongue_main_mm", "Tongue, main")]
BREAKS = [f"break_{k}_{i}_N" for k in ("assist", "main") for i in range(1, 11)]


def judge(d):
    """List of (check, passed, detail). A blank or unreadable reading fails."""
    def num(k):
        try:
            return float(d[k])
        except (KeyError, TypeError, ValueError):
            return float("nan")
    ceiling = min(m.CAP, num("weakest_part_N") / 2) if num("weakest_part_N") > 0 else float("nan")
    out = [(k, abs(num(k) - want) <= 0.20001, f"{num(k)} mm") for k, want in
           (("groove_ground_mm", 22.30), ("groove_input_mm", 10.90), ("groove_main_mm", 22.30), ("groove_assist_mm", 14.70))]
    out += [("travel ratio", 1.48 <= num("travel_ratio") <= 1.52, f"{num('travel_ratio')}"),
            ("lifting pull", 0 < num("lift_g") <= LIFT_MAX_G, f"{num('lift_g')} g"),
            ("friction", 0 <= num("lift_g") - num("lower_g") <= SPREAD_MAX_G, f"{num('lift_g') - num('lower_g')} g"),
            ("main tilts", 0 <= num("tilt_main_g") <= 60, f"{num('tilt_main_g')} g"),
            ("assist tilts", 0 <= num("tilt_assist_g") <= 90, f"{num('tilt_assist_g')} g")]
    for k in ("assist", "main"):
        floor, b = m.TRIP_FACTOR * num(f"{k}_work_N"), [num(f"break_{k}_{i}_N") for i in range(1, 11)]
        whole = all(v > 0 for v in b)
        top = mean(b) + K_UPPER * stdev(b) if whole else float("nan")
        proof = num(f"proof_{k}_g") * G / 1000
        out += [(f"{k} link: likely highest break under the ceiling", top <= ceiling, f"{top:.2f} N, ceiling {ceiling:.2f} N"),
                (f"{k} link: every test break above the floor", whole and floor > 0 and min(b) >= floor, f"floor {floor:.2f} N"),
                (f"{k} link: proof load", proof >= floor > 0 and proof <= 1.03 * floor, f"{proof:.2f} N, wanted {floor:.2f} N")]
    return out


def template():
    with (m.HERE / "setup_template.csv").open("w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["field", *UNITS])
        w.writerow(["serial", *UNITS.values()])
        for k in [k for k, _ in TEXT[1:]] + [r[0] for r in ROWS] + BREAKS:
            w.writerow([k, "", "", "", ""])


def pdf():
    from reportlab.lib.pagesizes import letter
    from reportlab.pdfgen import canvas
    c = canvas.Canvas(str(m.HERE / "setup_cards.pdf"), pagesize=letter, invariant=1)
    c.setTitle("Equalizer setup cards")
    for f, serial in UNITS.items():
        c.setFont("Helvetica-Bold", 17)
        c.drawString(50, 740, serial)
        c.setFont("Helvetica", 9.5)
        c.drawString(50, 724, f"{f.capitalize()} finger, {'mirrored' if f in m.MIRRORED else 'standard'} unit.  UNPOWERED BENCH ONLY. "
                     "Break links are a trial part, not a safety device.")
        y = 700
        for _, label in TEXT[1:]:
            c.drawString(50, y, label)
            c.line(235, y - 2, 540, y - 2)
            y -= 18
        y -= 8
        c.setFont("Helvetica-Bold", 9.5)
        for x, t in ((50, "Measure"), (345, "Reading"), (415, "Expect")):
            c.drawString(x, y, t)
        c.setFont("Helvetica", 9)
        for _, label, unit, want in ROWS:
            y -= 18
            c.drawString(50, y, label)
            c.line(345, y - 2, 390, y - 2)
            c.drawString(393, y, unit)
            c.drawString(415, y, want)
        for k in ("assist", "main"):
            y -= 26
            c.drawString(50, y, f"Ten test breaks, {k}, N")
            for i in range(10):
                c.rect(165 + 37.5 * i, y - 6, 37.5, 18)
        y -= 28
        for t in ("Floor = 1.25 x working pull. Ceiling = the lower of 12 N and half the weakest measured part.",
                  f"Pass when average + {K_UPPER} x standard deviation is under the ceiling, no test break is under the floor,",
                  "and the fitted link then holds the floor load for 10 s. Run: python card.py check my.csv",
                  "New lead box, line spool, tongue print or pulley: start a new card. After any break: replace BOTH links and repeat the proof loads."):
            c.drawString(50, y, t)
            y -= 13
        c.drawString(50, y - 14, "Both pulleys spin freely by hand, no fragments in the lanes, lid on:  yes / no")
        c.drawString(400, y - 14, "Signed")
        c.line(435, y - 16, 540, y - 16)
        c.showPage()
    c.save()


def check(path):
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    good = True
    for u in UNITS:
        d = {r["field"]: r[u] for r in rows}
        if not any(v for k, v in d.items() if k != "serial"):
            print(f"{d['serial']}: not filled in")
            continue
        res = judge(d)
        good &= all(p for _, p, _ in res)
        print(f"{d['serial']}: {'PASS' if all(p for _, p, _ in res) else 'DO NOT USE'}")
        for name, p, detail in res:
            print(f"   {'ok  ' if p else 'FAIL'} {name}: {detail}")
    return good


if __name__ == "__main__":
    if sys.argv[1:2] == ["check"]:
        sys.exit(0 if check(sys.argv[2]) else 1)
    template()
    pdf()
