"""Reconcile the budget study with the existing hand, cart and hold-only circuit.

Run with the personal CAD environment. All inputs are local. Never talks to a board.
"""

import argparse
import csv
import io
import json
import re
from collections import Counter
from decimal import Decimal
from pathlib import Path

import motion

HERE = Path(__file__).resolve().parent
HW = HERE.parents[1] / "hardware"


def read(path):
    with path.open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def table(rows):
    out = io.StringIO()
    writer = csv.DictWriter(out, fieldnames=list(rows[0]), lineterminator="\n")
    writer.writeheader()
    writer.writerows(rows)
    return out.getvalue()


def cents(value, count=1):
    return int((Decimal(value or "0") * count * 100).quantize(Decimal(1)))


def usd(value):
    return f"{value / 100:.2f}"


def circuit_check():
    # Every placement in this reference stays on hold. Check against the
    # electrical netlist rather than treating the 45 grouped rows as parts.
    bom = read(HW / "distribution/bom.csv")
    nets = read(HW / "distribution/netlist.csv")
    types, sections, seen = Counter(), Counter(), set()
    for row in bom:
        refs = row["references"].split()
        assert len(refs) == int(row["quantity"])
        types[row["part"]] += len(refs)
        for ref in refs:
            assert ref not in seen, ref
            seen.add(ref)
            bank = re.fullmatch(r"[CURFQ]([AB])\d*[HL]?", ref)
            line = re.fullmatch(r"[RUCDQ]([1-9]|10)\d\d[HL]?|[JF]([1-9]|10)", ref)
            if bank:
                section = bank[1]
            elif line:
                section = line[1] or line[2]
            else:
                section = "shared"
            sections[section] += 1
    assert seen == {pin["part"] for pin in nets}
    assert len(bom) == 45 and len(seen) == 321
    assert sections == {
        "shared": 21,
        "A": 15,
        "B": 15,
        **{str(i): 27 for i in range(1, 11)},
    }
    assert (types["resistor"], types["capacitor"]) == (149, 80)
    return bom


def disposition(cart, circuit):
    # CSV line numbers include the header. Trial items are reused. An entry
    # covering several legacy assemblies doesn't charge for deferred ones.
    rules = {
        "A": "Keep · one pack for the whole hand",
        "H": "Keep · include the assortment",
        "T": "Borrow or check tool drawer",
        "K": "Borrow or check tool drawer",
        "W": "Check workshop stock before testing",
        "R": "Replace · new single-level printed mount",
        "O": "Defer · optional fixture or tuning",
        "E": "Replace · separate supply and fused harness",
    }
    overrides = {}

    def mark(message, *lines):
        for n in lines:
            assert n not in overrides
            overrides[n] = message

    mark("Try a shorter 1 mm length first", 5)
    mark("Exclude · filament", 6, 58)
    mark("Reuse · verify spare arm hardware", 9)
    mark("Replace · one white pair", 10)
    mark("Replace · local 3 mm white EVA", 11)
    mark("Reuse · thread and compatible adhesive", 12, 13)
    mark("Check · 0.9 mm straight driver often missing", 14)
    mark("Borrow · verify range before tests", 15, 92)
    mark("Keep · rated eye and line protection", 33)
    mark("Keep · 5 m for the new desk route", 36)
    mark("Check spares and head fit · reserve mount hardware", 37, 43, 48)
    mark("Reuse · rigid offcut and clamps", 38)
    mark("Delete · no elevated shelf", 39, 40, 41, 42, 50, 54, 55, 59)
    mark("Replace · test ten overload links and manual release", 44, 49, 51, 52, 53)
    mark("Replace · use supplied horns and new drums if verified", 45, 46, 77)
    mark("Delete · no bus adapter tray", 47)
    mark("Replace · validate four compliant spread inserts", 56, 57)
    mark("Replace · test a large and a micro PWM servo first", 76, 79)
    mark("Replace · USB microcontroller", 78)
    mark("Defer · verify grounding and prevent backfeed", 80)
    mark("Borrow · adjustable supply for testing", 81)
    mark("Replace · accessible hold-to-run switch", 83)
    mark("Keep function · size from the new wiring", 84, 85)
    mark("Replace · 12 V brick feeding one 5.5 V regulator", 93)
    covered = set()
    rows = []
    for n, r in enumerate(cart, 2):
        covered.update(map(int, r["Parts list rows"].split()))
        change = overrides.get(n, rules.get(r["Section"][0]))
        assert change, n
        rows.append(
            {
                "source": "shopping.csv",
                "row": n,
                "item": r["Item"],
                "mechanical_rows": r["Parts list rows"],
                "old_pack_usd": r["Pack USD"],
                "decision": change,
            }
        )
    assert len(cart) == 92
    assert covered == set(range(2, len(read(HW / "bom.csv")) + 2))
    for n, r in enumerate(circuit, 2):
        rows.append(
            {
                "source": "distribution/bom.csv",
                "row": n,
                "item": r["part"] + " × " + r["quantity"],
                "mechanical_rows": "",
                "old_pack_usd": "",
                "decision": "Hold · omit entire STS3215 reference circuit",
            }
        )
    return rows


def basket(cart):
    rows = []
    for item in read(HERE / "parts.csv"):
        qty = int(item["Qty"])
        basis = item["Basis"]
        lo, hi = item["Low unit USD"], item["High unit USD"]
        src = item["Source"]
        if basis == "Catalog":
            ref = cart[int(src) - 2]
            assert ref["Pack USD"] and ref["Section"][0] in "AHB"
            src = ref["Amazon US"]
            lo = hi = ref["Pack USD"]
        assert (basis == "Allowance") == (lo != hi)
        assert 0 <= Decimal(lo) <= Decimal(hi) and qty > 0
        assert (
            basis in ("Excluded", "Reuse")
            or src.startswith("https://")
            or basis == "Allowance"
        )
        rows.append(
            {
                "group": item["Category"],
                "item": item["Item"],
                "quantity": qty,
                "low_usd": usd(cents(lo, qty)),
                "high_usd": usd(cents(hi, qty)),
                "basis": basis,
                "link": src,
                "notes": item["Notes"],
            }
        )
    assert sum(x["quantity"] for x in rows if x["group"] == "Motors") == 10
    return rows


def totals(cart, basket_rows):
    def price(line):
        return cents(cart[line - 2]["Pack USD"])

    def original(sections):
        return sum(cents(x["Pack USD"]) for x in cart if x["Section"][0] in sections)

    def budget(groups):
        return [
            sum(cents(x[k]) for x in basket_rows if x["group"] in groups)
            for k in ("low_usd", "high_usd")
        ]

    # Reproduce the original quote in cents. See engineering.md for the
    # sources. Omit the board drill and count the two regulators only here.
    old_rack = original("BR") - price(42)
    old_power = price(78) + 3495 + 9890 + 695 + 2 * 6995
    old_fixed = original("AHG") + 5 * price(76) + old_power + 7364 + old_rack
    metal_and_hardware = (8500, 21500)
    board_and_wiring = (12000, 29000)
    old = [
        old_fixed + a + b
        for a, b in zip(metal_and_hardware, board_and_wiring, strict=True)
    ]
    assert old_rack == 17146 and old == [109662, 139662]
    assert original("TK") == 13791
    assert budget(["Hand", "Cover"]) == [6079, 6079]
    assert budget(["Motors", "Controller", "Power"]) == [7309, 7309]
    assert budget(["Protection"]) == [4097, 5397]
    assert budget(["Desk"]) == [1400, 3200]
    assert (
        sum(cents(r["low_usd"]) for r in basket_rows if r["basis"] != "Allowance")
        == 16185
    )
    all_in = budget({x["group"] for x in basket_rows})
    assert all_in == [18885, 21985], (
        "Update the summary and the comparison after price changes"
    )
    return {
        "reference": old,
        "budget": all_in,
        "tools": original("TK"),
        "m3": price(9),
        "spare_key": price(14),
        "scale": price(15),
        "cover_supplies": price(12) + price(13),
        "pico": 500,
    }


def check_motion():
    rows, gap = motion.calculate()
    assert len(rows) == 30 and gap[0] > 1
    assert sum(x["tube_mm"] for x in rows[:10]) < 5000
    assert {x["case"] for x in rows} == {"nominal", "full_wrap", "adverse"}
    for scenario, count in (("nominal", 0), ("full_wrap", 0), ("adverse", 8)):
        selection = [r for r in rows if r["case"] == scenario]
        assert len(selection) == 10
        assert sum(r["over_screen"] != "none modelled" for r in selection) == count
    middle = next(
        r for r in rows if r["case"] == "full_wrap" and r["channel"] == "middle_flex"
    )
    assert (
        motion.capacity(12.5, 160)
        < middle["need_mm"] + motion.SPARE
        <= motion.capacity(14, 150)
    )
    assert motion.capacity(14, 120) < middle["need_mm"]
    print(
        f"Minimum modelled tube gap bound {gap[0]:.2f} mm. Full-wrap middle spare {middle['spare_mm']:.2f} mm."
    )
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    cart = read(HERE.parent / "shopping.csv")
    audit = disposition(cart, circuit_check())
    rows = basket(cart)
    amounts = totals(cart, rows)
    outputs = {
        "estimate.csv": table(rows),
        "audit.csv": table(audit),
        "motion.csv": table(check_motion()),
    }
    page = HERE / "index.html"
    before, rest = page.read_text(encoding="utf-8").split(
        '<script id="prices" type="application/json">'
    )
    _, after = rest.split("</script>", 1)
    dataset = json.dumps(
        dict(rows=rows, **amounts), ensure_ascii=False, separators=(",", ":")
    ).replace("<", r"\u003c")
    outputs[page.name] = (
        before
        + '<script id="prices" type="application/json">'
        + dataset
        + "</script>"
        + after
    )
    for name, body in outputs.items():
        path = HERE / name
        if args.check:
            if not path.is_file() or path.read_text(encoding="utf-8") != body:
                raise SystemExit("Rebuild " + name)
        else:
            path.write_text(body, encoding="utf-8")
    print(
        f"{len(audit)} decisions, {len(rows)} budget rows. USD",
        *map(usd, amounts["budget"]),
    )


if __name__ == "__main__":
    main()
