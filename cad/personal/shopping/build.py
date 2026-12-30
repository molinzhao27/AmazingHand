"""Rebuild offline after editing shopping.csv or the page around its catalog."""
import argparse
import csv
import json
import re
from decimal import Decimal
from pathlib import Path
from urllib.parse import quote_plus

HERE = Path(__file__).resolve().parent
HW = HERE.parent / "hardware"
PAGE = HERE / "index.html"


def read(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.reader(stream))[1:]


def get_catalog():
    parts, covered, keys = [], set(), set()
    for group, item, need, pack, price, url, note, rows in read(HERE / "shopping.csv"):
        key = group[0], item
        assert key not in keys and re.fullmatch(r"[AHGTKWBROEX] · .+", group), key
        keys.add(key)
        assert all([item, need, pack, note, rows])
        covered.update(map(int, rows.split()))
        assert re.fullmatch(r"https://www\.amazon\.com/(dp/[A-Z0-9]{10}|s\?k=\S+)", url), url
        if price:
            assert "/dp/" in url and re.fullmatch(r"\d+\.\d\d", price)
        if group[0] in "AHGTK":
            assert price, item
        cents = int(Decimal(price or 0) * 100)
        parts.append(dict(g=group, name=item, need=need, pack=pack, cents=cents, url=url, note=note))
    bom = read(HW / "bom.csv")
    assert covered == set(range(2, len(bom) + 2)), "Refresh the mechanical list cross-reference"
    # Keep circuit parts in the engineering reference tab, out of order totals.
    for qty, label, value, refs in read(HW / "distribution/bom.csv"):
        key = label + " · " + refs.split(" ")[0]
        query = quote_plus(label + " " + value)
        parts.append(dict(g="X · Distribution board · hold", name=key, need=qty + " × " + value,
                          pack="Engineering reference only", cents=0, url="https://www.amazon.com/s?k=" + query,
                          note="Do not order. Confirm ratings, package and footprint after review. " + refs))
    assert len({(p['g'][0], p['name']) for p in parts}) == len(parts)
    return parts


def money(cents):
    return "$" + f"{cents / 100:.2f}"


def markdown(parts):
    def price(codes):
        return money(sum(p["cents"] for p in parts if p['g'][0] in codes))

    no_spool = money(sum(p["cents"] for p in parts if p["g"][0] == "A" and "PETG" not in p["name"]))
    lines = [
        "# Right hand · Amazon US shopping list",
        "",
        "[Interactive checklist](index.html) · [CSV](shopping.csv) · [Build guide](../hardware/build_guide/hand_assembly.pdf) · [First print](../hardware/START.md)",
        "",
        "For the proposed lower-cost drive system, see the [cost audit](budget/README.md) and [budget calculator](budget/index.html). "
        "Keep these alternatives separate from the reference rack and electronics below.",
        "",
        f"Start with the five packs in the first section. **{price('A')}** includes a full spool. "
        f"With PETG on hand, the other four cost **{no_spool}**. Reuse the trial parts if they pass inspection.",
        "",
        f"Hand plus wrist **{price('AH')}**. Including the white cover **{price('AHG')}**. "
        "These are cumulative totals before tools, workshop supplies, desk hardware, taxes and shipping. "
        "Check the arm kit for eight M3×10 button heads and two M2×16 socket heads with matching nuts.",
        "",
        "Amazon US prices observed 29 December 2026 Pacific time. Recheck selected options. "
        "No parts have been fit-tested. Search links are leads for unconfirmed or custom items. "
        "Open the local HTML file in a browser to deduct owned items and export a filtered CSV.",
        "",
        "**Before ordering**, check for a straight 0.9 mm hex key, two clamps, calipers, a 0–10 N scale, and the other tools listed below. "
        "The M2 cup points are small headless screws. Regular arm bolts cannot clamp the elastic in those recesses.",
    ]
    workshop = [
        "",
        "## Tools and bench tests",
        "",
        "**Use hand pulls only.** Check the Kobra X PETG profile against your spool and bed before slicing. "
        "Print the [pin coupon](../hardware/printing/plates/coupon.3mf) first. Keep the 0.6 mm blind floor intact. "
        "Stop early for binding, slippage, damage or loose pins. Trial cutoffs are 8 N at the line and 5 N at the tip. "
        "Use the [pose gauge](../hardware/pose_gauge/pose_gauge.pdf) for the first five cycles. "
        "Repeat with one knit finger. The [palm pad](../hardware/liner/pads_letter.pdf) goes under the glove. "
        "Keep the joints and fingertips free of extra pads.",
        "",
        f"Borrow tools where possible. The priced index tools add up to {price('T')} and the extra thumb and hand tools to {price('K')}. "
        f"The cable test adds {price('B')} in priced packs, plus feet and any cutting or drilling. Unpriced items are excluded.",
        "",
        "For the [one-line test](../hardware/lane/README.md), use the [board](../hardware/layout/board.dxf), "
        "four M3×20 button screws and nuts from the wrist pack, the stand and the empty housing. "
        "Defer the [shelf](../hardware/layout/shelf.dxf), motors and powered components. The middle finger’s "
        "[loaded bend estimate](../hardware/layout/README.md) reaches 10.28 N against a provisional 9.6 N ceiling.",
    ]
    reference = [
        "",
        "## Later designs · hold purchases",
        "",
        "The desk rack, optional experiments and electrical designs are separate choices. "
        "Treat each listed price as the cost of one pack. The two servo listings are alternatives. "
        "Check one sample before selecting any batch of ten.",
        "",
        "Spring references include [LC 026E 14 M](https://www.leespring.com/product/compression-spring-lc026e14m-music-wire), "
        "[LEM050AB 03 M](https://www.leespring.com/product/extension-spring-lem050ab03m-music-wire) and "
        "[LE 016B 03 M](https://www.leespring.com/product/extension-spring-le016b03m-music-wire). Confirm exact parts with the manufacturer.",
        "",
        "The [mechanical list](../hardware/bom.csv) supplies the CSV row numbers, counting the header as 1. "
        "The [optional sleeve cuts](../hardware/coil/bom.csv), [return jig](../hardware/return_tuning/README.md), "
        "[electrical review](../hardware/electrical/README.md) and [unreleased circuit parts](../hardware/distribution/bom.csv) "
        "have additional detail. The HTML board tab also generates search links for each circuit line.",
    ]
    for g in dict.fromkeys(p['g'] for p in parts):
        code = g[0]
        group = [p for p in parts if p['g'] == g]
        if code == 'T':
            lines.extend(workshop)
        if code == 'R':
            lines.extend(reference)
        fold = code not in 'AHG'
        if fold:
            lines.extend(["", "<details>", f"<summary>{g[4:]} ({len(group)})</summary>"])
        else:
            lines.extend(["", "## " + g[4:] + " · " + price(code)])
        lines.extend(["", "| Amazon US | Need | Pack price | Fit and use |", "|---|---|---:|---|"])
        for p in group:
            title = ("Search · " if "/s?" in p["url"] else "") + p['name']
            link = "[" + title + "](" + p['url'] + ")"
            cost = money(p['cents']) if p['cents'] else "—"
            lines.append(f"| {link}<br>{p['pack']} | {p['need']} | {cost} | {p['note']} |")
        if fold:
            lines.extend(["", "</details>"])
    lines.extend(["", "To refresh the list, edit shopping.csv and run `python3 build.py` here. "
                  "Use `python3 build.py --check` to compare both outputs against the source files."])
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="Validate without changing files")
    args = parser.parse_args()
    parts = get_catalog()
    data = json.dumps(parts, ensure_ascii=False, separators=(',', ':')).replace("<", r"\u003c")
    start = '<script type="application/json" id="catalog">'
    before, rest = PAGE.read_text(encoding="utf-8").split(start)
    _, after = rest.split('</script>', 1)
    outputs = {PAGE: before + start + data + '</script>' + after,
               HERE / "README.md": markdown(parts)}
    for path, content in outputs.items():
        refs = re.findall(r'(?:href="|\]\()(\.\./[^"\)]+)', content)
        missing = [ref for ref in refs if not (HERE / ref).is_file()]
        if missing:
            raise SystemExit(f"Missing references in {path.name}: {missing}")
        if args.check:
            if not path.is_file() or path.read_text(encoding="utf-8") != content:
                raise SystemExit(f"Run build.py to refresh {path.name}")
        else:
            path.write_text(content, encoding="utf-8")
    print(len(parts), 'catalog rows,', len({p['url'] for p in parts if '/dp/' in p['url']}), 'unique products')


if __name__ == "__main__":
    main()
