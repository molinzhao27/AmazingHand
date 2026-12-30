"""Combine installed supply lists. Money is integer cents, whole packs, US sourcing.

Run from cad/personal with python -m hardware.grip.order.build
"""

import csv
import json
import re
from decimal import Decimal
from pathlib import Path
from urllib.parse import quote_plus

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
STAGES = (
    "Pin and lip",
    "Index trial",
    "Rest of hand",
    "White skin",
    "Desktop mechanics",
    "Ten motors",
    "Electronics",
    "Bench stock",
    "Check tools",
)
GROUPS = dict(zip("AIHGDMPWT", STAGES, strict=True))
EXCLUDES = "Before shipping and tax. PETG excluded. Tooling, spare stock, trial failures and local prices vary."
PRICE_DATE = "2026-12-29"
SHAMROCK = "https://www.medpluspro.com/exam-and-diagnostic/shamrock-latex-exam-gloves-powder-free-textured.html"
SERIES = (
    "https://smcgloves.com/products/10000-series-shamrock-latex-exam-powder-free-gloves"
)
LEE = "https://www.leespring.com/product/compression-spring-lc026e12m-music-wire"
CENTURY = "https://www.mwcomponents.com/shop/71041cs"
CHEAP = "https://www.ebay.com/itm/204235423105"


def read(name):
    with (ROOT / name).open(newline="", encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def money(value):
    cents = Decimal(str(value)) * 100
    if cents != int(cents):
        raise ValueError(value)
    return int(cents)


def usd(c):
    return f"${c / 100:,.2f}"


def pair(lo, hi):
    return usd(lo) if lo == hi else usd(lo) + "–" + usd(hi)


def hardware_counts():
    """BOM entries are used once. The equalizer cover screws double as mount screws."""
    fasteners = {}

    def add(who, screw, n):
        row = fasteners.setdefault(screw, {})
        row[who] = row.get(who, 0) + n

    for r in read("rack/bom.csv"):
        match = re.match(r"(M[23]x\d+|M[23] nut|M3 washer)\b", r["item"])
        if match:
            key = match[1]
            if "cup set" in r["item"]:
                key += " cup"
            if "with washer" in r["item"]:
                add("rack", "M2 washer", int(r["qty"]))
            add("rack", key, int(r["qty"]))
    for group, rows in {
        "hand": {
            "M2x4 cup": 19,
            "M2x5 cup": 4,
            "M3x4 cone": 4,
            "M2x16": 2,
            "M2 nut": 2,
            "M2x8 button": 1,
        },
        "wrist": {"M3x10": 8, "M3x20": 2, "M3x25": 4, "M3 nut": 2},
        "splitters": {"M3x8": 4, "M3 washer": 4, "M3 nut": 4},
        "panel": {"M3x16": 4, "4x30 wood": 4},
        "stand and deck": {"4x30 wood": 24, "4x16 wood": 10},
    }.items():
        for key, n in rows.items():
            add(group, key, n)
    return {
        key: dict(parts=parts, count=sum(parts.values()))
        for key, parts in fasteners.items()
    }


def catalog():
    parts = []
    economy = {r["id"]: r for r in read("economy/bom.csv")}

    def add(
        id, group, item, need, low, high, why="", link="", query="", basis="allowance"
    ):
        amazon = (
            link
            if "amazon.com/dp/" in link
            else "https://www.amazon.com/s?k=" + quote_plus(query or item)
        )
        parts.append(
            dict(
                id=id,
                group=GROUPS[group],
                item=item,
                need=need,
                low=money(low),
                high=money(high),
                note=why,
                source=link,
                amazon=amazon,
                match="listing" if "/dp/" in amazon else "search",
                basis=basis,
            )
        )

    def same(id, group, item, need, note, query=""):
        old = economy[id]
        add(
            id,
            group,
            item,
            need,
            Decimal(old["low_usd"]) * int(old["packs"]),
            Decimal(old["high_usd"]) * int(old["packs"]),
            note,
            old["link"],
            query,
            old["basis"],
        )

    tube = read("bench_fit/lines.csv")
    assert len(tube) == 14
    rough = sum(int(t["rough_cut_mm"]) for t in tube)
    assert 5000 < rough < 10000
    qty = {k: v["count"] for k, v in hardware_counts().items()}
    same(
        "H1",
        "A",
        "2 mm smooth steel pins",
        "1 assortment · 3 × 10, 13 × 12, 2 × 14 mm",
        "Start with one 2 × 12 mm pin. The complete index takes four. Deburr both ends.",
    )
    same(
        "H5",
        "A",
        "0.50 mm low-stretch PE braid",
        "1 spool · allow about 21 m plus samples",
        "Select 0.50 mm, 100 m, 90 lb Dorisea. Verify diameter with the coupon. Line rating says nothing about knot, fatigue or print strength.",
    )
    same(
        "H3",
        "I",
        "M2 cup-point set screws",
        "1 assortment · 19 × 4 mm, 10 × 5 mm",
        "Includes six 5 mm rack screws. The index starts with three 4 mm screws and one 5 mm screw.",
    )
    same(
        "H6",
        "I",
        "1.0 mm white round elastic",
        "1 roll · 4.5 m",
        "Allow 250 mm for the index bend. Measure the spring rate. Avoid 1.2 mm in these channels.",
        "1mm white round elastic cord beading",
    )
    same(
        "S4",
        "I",
        "M3 × 4 cone-point set screws",
        "4 · one per spread stop",
        "Check the actual drive. Choose a matching key. Cup points damage this seat.",
        "M3 x 4 cone point set screw DIN 914",
    )
    same(
        "H2",
        "H",
        "3 × 12 mm smooth steel pins",
        "9 · 8 for splitters and one cut to 10 mm",
        "Use a separate 3 × 10 mm dowel if available. Otherwise shorten and chamfer one 12 mm pin for the thumb.",
    )
    same(
        "H4",
        "H",
        "M2 socket-head screw assortment",
        "1 kit · 6 mm × 20, 8 × 12, 10 × 28, 12 × 4, 16 × 2",
        "Also need 22 plain nuts and 12 washers. Check the pack. A low horn or thick shim can change the screw length.",
    )
    add(
        "H8",
        "H",
        "M2 × 8 button head and M2 washers",
        "1 button head, 12 washers",
        0,
        6,
        "Use spare stock if possible. The assist clamp needs a low head through 4.4 mm access. Washers are for the small motor ears.",
        query="M2 x 8mm button head socket screws washers kit",
    )
    same(
        "H7",
        "H",
        "PTFE tube · 2 mm OD, 1 mm ID",
        f"2 × 5 m · rough cuts {rough / 1000:.2f} m, plus guides",
        "Lengths are for the horizontal rack only. Trim after fitting. The upright test uses its own cuts.",
    )
    same(
        "D1",
        "H",
        "M3 button-head assortment",
        "1 kit · 8, 10, 12, 16, 20, 25, 30 mm",
        "Check every bin against fasteners.csv. Includes four shared splitter lids with 20 long screws, plus four fixed line screws. Reserve the arm's fasteners.",
    )
    add(
        "D4",
        "H",
        "M3 stand fasteners and shortfalls",
        "Stand needs 2 × M3×20 and 4 × M3×25. Count spares first.",
        0,
        12,
        "Plan on two extra M3×20 unless already in stock. The rack takes all 30. Reserve 30 × M3×16 too. Confirm at least 18 × M3×12, 4 × M3×25 and 20 × M3×30 before buying. The low price assumes all shortfalls are on hand.",
        query="M3 x 20 25 30 socket head cap machine screw assortment",
    )
    add(
        "C1",
        "G",
        "Shamrock 10111 · S · textured natural white latex",
        "1 sample first · budget for 100",
        7.99,
        10.00,
        "Look for 10000 Series, 85 ± 5 mm laid flat. Natural white can look ivory. Avoid latex with sensitivity. A smooth palm on a different glove changes the friction test.",
        SHAMROCK,
        "Shamrock 10111 small powder free fully textured white latex gloves",
        "US box listings, check variant",
    )
    same(
        "C2",
        "G",
        "3 mm firm white EVA",
        "1 sheet",
        "For tapered finger pads. Glue 3 + 2 mm where the template says 5 mm. Test compression with the film in place.",
        "3 mm white high density EVA foam",
    )
    add(
        "C3",
        "G",
        "White EVA · 1 and 2 mm",
        "Firm 1 and 2 mm, soft 2 mm",
        3,
        12,
        "The 2 mm palm face needs firm foam. The four fillers use soft sheet. Split or sand thicker stock if needed. The linked craft sheet is a soft trial only.",
        "https://www.hobbylobby.com/crafts-hobbies/basic-crafts/craft-foam/white---foam-sheet---12-x-18---2mm/p/28625",
        "white EVA foam 1mm 2mm sheets high density",
    )
    add(
        "C4",
        "G",
        "Thin transfer tape, tie thread and cuff",
        "0.1 mm tissue tape, 6 mm band, white thread",
        0,
        8,
        "Also allow compatible foam glue, paper and a drop of glue for the loose threading tail. Keep adhesive away from hinges.",
        query="0.1mm tissue double sided tape 6mm thin",
    )
    same(
        "D2",
        "D",
        "0.7 mm HB mechanical pencil leads",
        "One lot · 8 installed pieces plus destructive samples",
        "Experimental links only. No protective rating. The desk study exceeds the present anchor cap.",
        "Pentel 0.7 HB lead refill",
    )
    same(
        "D3",
        "D",
        "2 lb clear nylon monofilament",
        "Trial loops and spare samples",
        "Six short positions. No link selected yet. The measured break range must fit each lane. Hold this purchase.",
        "Berkley Trilene XL clear 2lb mono",
    )
    add(
        "D5",
        "D",
        "Clear tape and light rubber bands",
        "4 strands, 1.5–2 mm wide",
        0,
        3,
        "Splitter returns and link retention. Check the return force.",
        query="thin light rubber bands 1.5mm",
    )
    add(
        "D6",
        "D",
        "Compression springs for the four spreads",
        "4 · Century 71041CS or Lee LC 026E 12 M",
        29.96,
        32.16,
        "Hold this purchase. The preload is too high for the present release window. Try one low-force elastic spread lane first.",
        CENTURY,
        "LC 026E 12 M music wire compression spring",
        "manufacturer part listings",
    )
    same(
        "M1",
        "M",
        "MG996R positional servo",
        "4 · fingers",
        "180° variant. Round horns and centre screws included. Verify fit, current and travel on one unit before buying a batch.",
        "Waveshare MG996R servo 180 degree 15299",
    )
    same(
        "M2",
        "M",
        "MG90S positional servo",
        "6 · spreads and thumb",
        "Two-arm horns and centre screws. Check the actual sweep and under-ear height. No continuous-rotation variants.",
        "Waveshare MG90S 180 degree servo",
    )
    quantities = {p["ref"]: p for p in read("power/bom.csv") if p["ref"] != "PANEL"}
    value = read("power_value/basket.csv")
    assert set(quantities) == {r["ref"] for r in value}
    for r in value:
        ref = r["ref"]
        original = quantities[ref]
        notes = {
            "K1": "G2RL model. Check pinout and drill for this relay. Requires the matched G2RL drawing.",
            "A1": "USB power only. No integrated motor position or temperature readout.",
            "S1": "Normally closed contact. Prove operation before attaching motors.",
            "F0-F6 holders": "Confirm holder dimensions and pin spacing before drilling.",
            "F0-F6 fuses": "The source link is for the 3 A part. Order each value separately, including one spare of each.",
            "P1-P10": "At least 3 A per contact. Verify the servo plug orientation.",
            "W": "Brown on bank B, red on A. Use the specified parallel strands for the high-current paths.",
            "PS1": "Keep the enclosed adapter and matched 2.1 mm jack together.",
            "B1": "Use the 120 × 80 mm site plan and check actual parts before drilling.",
        }
        # The power sheet already gives extended amounts for each row.
        add(
            "E-" + ref,
            "P",
            r["item"] if ref in {"CORD", "K1", "USB", "P1-P10"} else original["item"],
            original["qty"]
            + (" lot" if ref in {"R", "D1 D2 Q1", "HS", "P1-P10"} else ""),
            r["low_usd"],
            r["high_usd"],
            notes.get(ref, r["note"] or original["note"]),
            r["link"] or original["link"],
            basis=r["seller"] + " · " + r["basis"],
        )
    add(
        "W1",
        "W",
        "Plywood and blocks for the horizontal desk",
        "610 × 914 × 12 mm and a 376 × 109.5 × 6 mm sled",
        0,
        38,
        "Plus 505 mm of 38 × 89 mm stud. Low assumes offcuts. No old M4 bolt pattern.",
        query="12mm plywood sheet 24 x 36",
    )
    add(
        "W2",
        "W",
        "4 mm wood screws and adhesive",
        f"{qty['4x30 wood']} × 30 countersunk, {qty['4x16 wood']} × 16 pan",
        0,
        10,
        "Includes four 30 mm screws for the power panel. Check actual wood thickness.",
        query="4x30mm countersunk wood screw 4x16 pan screw",
    )
    same(
        "T1",
        "T",
        "Force scale, 10 g divisions",
        "At least 2.5 kg range or weighed test masses",
        "Verify with a known mass. The release screen needs more range than the first finger alone.",
        "digital hanging scale 5 kg 10 g",
    )
    same(
        "T2",
        "T",
        "2.2 Ω and 3.3 Ω load resistors",
        "One of each · 25 W or more",
        "For the regulator bench test. Use rated cooling or borrow a proper DC load.",
        "2.2 ohm 3.3 ohm 25W wirewound resistors",
    )
    same(
        "T3",
        "T",
        "Multimeter",
        "1",
        "Budget assumes one can be borrowed. A meter alone cannot measure start transients and ripple.",
        "digital multimeter",
    )
    same(
        "T4",
        "T",
        "0.9 mm straight hex driver",
        "16 mm reach minimum",
        "Check the set screw kit first. Also match the cone screw's actual drive.",
        "0.9mm hex key long",
    )
    add(
        "T5",
        "T",
        "Two clamps",
        "Opening at least 83 mm plus desk thickness",
        0,
        22,
        "Use these for the index and later for the mounted desk. Check reach.",
        query="bar clamps 6 inch pair",
    )
    add(
        "T6",
        "T",
        "Digital servo tester with pulse-width readout",
        "1 borrowed or bought · for separate bench calibration",
        0,
        "12.99",
        "A loose motor needs its first measured calibration before any live controller build. Confirm the tester displays microseconds and use a suitable separate bench supply.",
        "https://www.redwingrc.com/product.php?productid=1975",
        query="digital LED servo tester display pulse width 4.8 6V 50Hz",
        basis="Borrow or RedwingRC digital LED tester",
    )
    return parts


# "Reuse" is deliberately explicit. No ownership or supply qualification is inferred.
REUSE = {
    "H1",
    "H2",
    "H3",
    "H4",
    "H8",
    "S4",
    "D1",
    "D4",
    "C3",
    "C4",
    "D5",
    "W1",
    "W2",
    "E-CORD",
    "E-USB",
    "E-W",
    "E-HS",
    "E-R",
    "E-D1 D2 Q1",
    "E-P1-P10",
    "E-B1",
}
TRIAL_SPRING = 315


def estimate(items):
    def total(stages, omit=(), trial=False):
        kept = [
            p
            for p in items
            if p["group"] in {GROUPS[k] for k in stages} and p["id"] not in omit
        ]
        return [
            sum((TRIAL_SPRING if trial and p["id"] == "D6" else p[key]) for p in kept)
            for key in ("low", "high")
        ]

    return {
        "by_section": {v: total(k) for k, v in GROUPS.items()},
        "coupon": total("A"),
        "index": total("AI"),
        "hand_only": total("AIHG"),
        "bench_and_drives": total("AIHGDMPW"),
        "incl_listed_tools": total("AIHGDMPWT"),
        "trial_springs": total("AIHGDMPW", trial=True),
        "elastic_spreads": total("AIHGDMPW", {"D6"}),
        "reuse_elastic_spreads": total("AIHGDMPW", REUSE | {"D6"}),
        "reuse": total("AIHGDMPW", REUSE),
        "reuse_trial_springs": total("AIHGDMPW", REUSE, True),
        "spare_ids": sorted(REUSE),
        "spring_trial_cents": TRIAL_SPRING,
        "currency": "USD cents, whole line totals",
    }


def write_csv(path, rows):
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def render_md(items, summary):
    lines = [
        "# Shopping for the 14-cord hand",
        "",
        "Start with a [5 g PETG coupon](../first_print/README.md). The rest is a planning list. **Leave the drives unplugged.** The load at which the simulated hand holds a full bottle exceeds the current release limits. A suitable break link is still unqualified. Do not place an order for the complete machine on the strength of these numbers.",
        "",
        "[Check off supplies and recalculate](shopping.html) · [Full CSV](parts.csv) · [Fastener counts by assembly](fasteners.csv) · [Bench geometry](../bench_fit/README.md) · [Release check](../release_check/README.md)",
        "",
        "US price examples and allowances compiled from the project sourcing sheets around "
        + PRICE_DATE
        + ". Amazon links marked **search** are searches, not verified products or prices. Check the seller, pack count, actual dimensions, horn, selected variant and shipping. No cart was created. "
        + EXCLUDES,
        "",
        "Use [the G2RL layout](../power_value/installed/layout.svg), [matched wire list](../power_value/installed/wires.csv) and [parts by seller](../power_value/basket.csv). The original G2R drill pattern differs. No motor power until the release, return, grip and electrical checks are complete.",
        "",
        "## What the estimates include",
        "",
        "| Build stage or alternative | USD |",
        "|---|---:|",
    ]
    for caption, k in [
        ("Pin and cord for the first coupon", "coupon"),
        ("Through one index, including both assortments for it", "index"),
        ("Covered hand, wrist fittings and stocks of fasteners and tube", "hand_only"),
        (
            "Horizontal build with ten motors, electronics and catalog springs",
            "bench_and_drives",
        ),
        ("Same, including the listed check tools", "incl_listed_tools"),
        ("Horizontal build, substituting one unqualified spring pack", "trial_springs"),
        ("Loop trial on four spread lanes, one roll of elastic", "elastic_spreads"),
        ("Already stocked workshop, loop trial", "reuse_elastic_spreads"),
        ("Already stocked workshop, catalog springs", "reuse"),
        ("Already stocked workshop, unverified spring pack", "reuse_trial_springs"),
    ]:
        lines.append(f"| {caption} | {pair(*summary[k])} |")
    lines += [
        "",
        "The first three totals are cumulative. Later rows are alternatives. The horizontal build includes one manual lock on each long finger, one set of four splitters, ten PWM servos, a solid white glove and the entire [two-bank electrical plan](../power/README.md). It includes test material for the link experiments. A future replacement release may cost extra. The small [upright dead-weight fixture](../upright/README.md) and [catch](../catch/README.md) are a different experiment, estimated at $25–50 of local stock in addition to the hand. They replace the motor rack for that test. They are excluded here.",
        "",
        "The low end can use offcuts and some consumables. The stocked-workshop example additionally removes exactly these rows from the hardware budget (no claim you own them) — "
        + ", ".join(sorted(REUSE))
        + ". It includes every servo, both regulators, the controller, wall supply, fuses, switches and relay. Do not count a screw allocated to the arm a second time. No shipping or tax allowance is buried in any section.",
        "",
        "For the [elastic spread trial](../spread_tune/README.md), omit D6 and eight M2 × 6 screws. Budget the same screw assortment. Use one 4.5 m roll of H6 if it lasts, or allow $2.79 for another. Add four 10 mm D2 lead pieces plus destructive samples. This is the first route to test. The index still needs a measured break and return window. Neither spring option solves this on its own. D2 and D3 are samples for comparison and have no release rating.",
        "",
        "A [trial spring pack]("
        + CHEAP
        + ") was indexed at $3.15 for ten. The exact variant and rate need confirmation. It would need four passing samples of **0.7 mm wire, 9 mm OD, 35 mm long**, checked with the [cartridge procedure](../spring_options/README.md). The catalog options are [Century]("
        + CENTURY
        + ") or [Lee]("
        + LEE
        + "). No spring substitutes for a release. For the [Shamrock 10000 Series]("
        + SERIES
        + ") select S / 10111, powder-free and fully textured. [Another box listing](https://www.mcguff.com/gloves-exam-latex-powder-free-shamrock-100box?productId=5849) and a [white nitrile alternative](https://www.ansell.com/gb/en/products/microflex-soft-white-nitrile-tq-601) are available. The nitrile example has textured fingers only. Measure friction with the actual glove.",
        "",
        "Plan to borrow tools before buying. In addition to the rows below, the project assumes a printer, drill, clamps, bits and reamers (1.6, 2.0, 2.2, 2.3, 2.5, 3.4 and 8 mm as needed), 1.8 mm punch, driver keys, cutters, files, PPE, scale or known masses, calipers, saw, glue, sandpaper, soldering equipment, leads, a current-limited bench supply, a scope for rail transients and a temperature probe. The meter cannot replace these measurements. Borrow a suitable load or use rated, cooled resistors. The controller has no direct motor temperature measurement. Tool checkout can exceed the example above.",
    ]
    for name in STAGES:
        lines += [
            "",
            f"## {name} · {pair(*summary['by_section'][name])}",
            "",
            "| ID | Item | Need | US estimate | Check |",
            "|---|---|---|---:|---|",
        ]
        for p in items:
            if p["group"] != name:
                continue
            title = p["item"]
            if p["source"]:
                title = f"[{title}]({p['source']})"
            if p["match"] == "search":
                title += f" · [Amazon search]({p['amazon']})"
            else:
                title += " · Amazon"
            lines.append(
                f"| {p['id']} | {title} | {p['need']} | {pair(p['low'], p['high'])} | {p['note']} |"
            )
    return "\n".join(lines) + "\n"


def main():
    items = catalog()
    assert len(items) == len({r["id"] for r in items})
    summary = estimate(items)
    (HERE / "totals.json").write_text(json.dumps(summary, indent=2) + "\n")
    write_csv(
        HERE / "parts.csv",
        [
            {
                **{k: p[k] for k in ("id", "group", "item", "need")},
                "low_usd": f"{p['low'] / 100:.2f}",
                "high_usd": f"{p['high'] / 100:.2f}",
                **{k: p[k] for k in ("amazon", "match", "source", "basis", "note")},
            }
            for p in items
        ],
    )
    write_csv(
        HERE / "fasteners.csv",
        [
            dict(
                fastener=key,
                count=row["count"],
                by_assembly=" + ".join(f"{k} {v}" for k, v in row["parts"].items()),
            )
            for key, row in sorted(hardware_counts().items())
        ],
    )
    (HERE / "README.md").write_text(render_md(items, summary))
    if (HERE / "index.template").is_file():
        content = (
            (HERE / "index.template")
            .read_text()
            .replace(
                "__JSON__",
                json.dumps(
                    dict(
                        rows=items,
                        groups=STAGES,
                        reuse=sorted(REUSE),
                        spring=TRIAL_SPRING,
                    ),
                    ensure_ascii=False,
                ).replace("<", "\\u003c"),
            )
        )
        (HERE / "shopping.html").write_text(content)
    print(summary)


if __name__ == "__main__":
    main()
