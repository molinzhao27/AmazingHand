"""Swap deltas.csv rows into ../economy/bom.csv and write totals.json.

python savings.py            rebuild totals.json
python savings.py --check    fail if totals.json is stale
python savings.py --bom base,glove > merged.csv    merged list in the economy columns
"""
import csv
import json
import sys
from decimal import Decimal as D
from pathlib import Path

HERE = Path(__file__).parent
ECON = HERE.parent / "economy" / "bom.csv"
COLS = "id,stage,status,item,need,pack,packs,low_usd,high_usd,basis,link,note".split(",")
# name: (delta sets in order, rows left out)
CASES = {
    "economy list": ("", ""),
    "recommended": ("base", ""),
    "recommended + M4 gap": ("base,gap", ""),
    "A momentary stop": ("base,stop", ""),
    "B thicker glove": ("base,glove", ""),
    "C Pico": ("base,pico", ""),
    "A+B+C": ("base,stop,glove,pico", ""),
    "recommended, spare M2 and M3 kits": ("base", "H4,D1"),
    "A+B+C, spare M2 and M3 kits": ("base,stop,glove,pico", "H4,D1"),
    "recommended, own brick, cord, USB cable, M2 and M3 kits": ("base", "P2,P3,P4,H4,D1"),
    "recommended + M4 gap + cheaper scale": ("base,gap,scale", ""),
    "Skycraft unavailable (listed fallbacks)": ("base:fallback", ""),
}


def read(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def merge(sets, drop=""):
    rows = {r["id"]: r for r in read(ECON)}
    deltas = read(HERE / "deltas.csv")
    if sets == "base:fallback":      # Mean Well needs its own jack, so P6 also goes back
        back = {r["id"] for r in deltas if r["set"] == "base" and "skycraft" in r["link"]} | {"P6"}
        for r in deltas:
            if r["set"] == "base" and r["id"] not in back:
                rows[r["id"]] = r
        rows["P8"] = {**rows["P8"], "low_usd": "12.00", "high_usd": "12.00"}
    else:
        for s in filter(None, sets.split(",")):
            hit = [r for r in deltas if r["set"] == s]
            assert hit, f"unknown set {s}"
            rows.update({r["id"]: r for r in hit})
    for i in filter(None, drop.split(",")):
        del rows[i]
    return rows


def total(rows):
    out = {}
    for name, keep in (("core", {"core"}), ("power", None), ("everything", {"core", "open", "test"})):
        pick = [r for r in rows.values() if (r["stage"] == "4 power" if keep is None else r["status"] in keep)]
        out[name] = [float(sum(D(r[k]) * int(r["packs"]) for r in pick)) for k in ("low_usd", "high_usd")]
    return out


def summary():
    old, new = merge(""), merge("base")
    line = lambda r, k: D(r[k]) * int(r["packs"])
    return {"currency": "USD, before tax and shipping. [low, high]",
            "cases": {k: total(merge(*v)) for k, v in CASES.items()},
            "row_change_low_high": {i: [float(line(new[i], k) - line(old[i], k)) for k in ("low_usd", "high_usd")]
                                    for i in old if old[i] is not new[i] and new[i].get("set")}}


if __name__ == "__main__":
    if "--bom" in sys.argv:
        w = csv.DictWriter(sys.stdout, COLS, extrasaction="ignore", lineterminator="\n")
        w.writeheader()
        w.writerows(merge(sys.argv[sys.argv.index("--bom") + 1]).values())
        sys.exit()
    text, out = json.dumps(summary(), indent=1) + "\n", HERE / "totals.json"
    if "--check" in sys.argv:
        assert out.read_text() == text, "totals.json is stale"
    else:
        out.write_text(text)
    print(text, end="")
