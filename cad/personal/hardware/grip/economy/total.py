"""Add up bom.csv by stage and write totals.json.

python total.py                    all rows
python total.py --drop P2,P3       leave rows out, for example a spare brick
python total.py --set S7=12        fix a row's total in USD
python total.py --check            fail if totals.json is stale or a row is malformed
Any --drop or --set prints a what-if and leaves totals.json alone.
"""
import argparse
import csv
import json
from decimal import Decimal as D
from pathlib import Path

HERE = Path(__file__).parent
KINDS = {"core", "open", "test"}
# Each case leaves rows out and may add others: (dropped ids, [(low, high)])
CASES = {
    "as listed": ("", []),
    "own 12 V 5 A brick and cord": ("P2,P3", []),
    "small momentary NC stop button, price unconfirmed": ("P8", [(D("1.00"), D("2.00"))]),
    "both of the above": ("P2,P3,P8", [(D("1.00"), D("2.00"))]),
    "own brick, cord, USB cable, M2 and M3 screw kits, and small stop button": ("P2,P3,P4,P8,H4,D1", [(D("1.00"), D("2.00"))]),
    "motors from US stock (6.26 and 4.19 each)": ("M1,M2", [(D("50.18"), D("50.18"))]),
}


def rows():
    with open(HERE / "bom.csv", newline="") as f:
        out = list(csv.DictReader(f))
    ids = [r["id"] for r in out]
    assert len(ids) == len(set(ids)), "duplicate id"
    for r in out:
        assert None not in r and r["status"] in KINDS, r
        r["low"], r["high"] = (D(r[k]) * int(r["packs"]) for k in ("low_usd", "high_usd"))
        assert r["low"] <= r["high"], r["id"]
        assert r["link"].startswith("https://") or r["basis"] in ("allowance", "estimate"), r["id"]
    return out


def add(items, drop="", extra=(), fixed=None):
    drop, fixed = set(filter(None, drop.split(","))), fixed or {}
    unknown = (drop | set(fixed)) - {r["id"] for r in items}
    assert not unknown, f"unknown id {unknown}"
    stage, core, everything = {}, [D(0), D(0)], [D(0), D(0)]
    for r in items:
        if r["id"] in drop:
            continue
        pair = [fixed[r["id"]]] * 2 if r["id"] in fixed else [r["low"], r["high"]]
        s = stage.setdefault(r["stage"], [D(0), D(0)])
        for i in (0, 1):
            s[i] += pair[i]
            everything[i] += pair[i]
            core[i] += pair[i] if r["status"] == "core" else 0
    for pair in extra:
        for i in (0, 1):
            everything[i] += pair[i]
            core[i] += pair[i]
    f = lambda p: [float(x) for x in p]
    return {"stages": {k: f(v) for k, v in stage.items()}, "core": f(core), "everything": f(everything)}


def summary(items):
    cases = {k: add(items, *v) for k, v in CASES.items()}
    return {"currency": "USD, before tax and shipping. [low, high]", "stages": cases["as listed"]["stages"],
            "cases": {k: {n: v[n] for n in ("core", "everything")} for k, v in cases.items()},
            "allowance_or_estimate": [r["id"] for r in items if r["basis"] in ("allowance", "estimate")]}


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--drop", default="")
    p.add_argument("--set", action="append", default=[])
    p.add_argument("--check", action="store_true")
    a = p.parse_args()
    items = rows()
    out = HERE / "totals.json"
    text = json.dumps(summary(items), indent=1) + "\n"
    if a.check:
        assert out.read_text() == text, "totals.json is stale, run total.py"
    elif a.drop or a.set:
        text = json.dumps(add(items, a.drop, fixed={k: D(v) for k, v in (x.split("=") for x in a.set)}), indent=1) + "\n"
    else:
        out.write_text(text)
    print(text, end="")
