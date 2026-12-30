"""Price and acceptance check for the cheaper electrical basket. Reads the power design, never changes it.

python value.py                              # rebuild totals.json
python value.py --check                      # is totals.json current
python value.py --price K1=3.10,PS1=19.40    # put real cart prices in
python value.py --own CORD,USB --postage 5   # leave out what you have, add postage per seller
python value.py --with wire20                # try an option from options.csv
"""
import argparse
import copy
import csv
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.dont_write_bytecode = True
sys.path.insert(0, str(HERE.parent / "power"))
import power as P  # noqa: E402

# Published on the makers' sheets. Links in README.md.
RELAYS = {
    "G2RL-1A-E": {"v_dc": 24, "a_dc": 16.0, "ohm_max": 0.1, "coil_ohm": 360.0, "operate": 0.70, "release": 0.10, "size": [29.0, 12.7], "h": 15.7,
                  # Omron drawing page 5, bottom view. The coil has no polarity: 1 as + is this design's choice, and D2 must follow it.
                  "pins": {"coil_plus": 1, "coil_minus": 8, "contact_in": [3, 6], "contact_out": [4, 5]}},
    "G5LE-1A4": {"v_dc": 30, "a_dc": 8.0, "ohm_max": 0.1, "coil_ohm": 360.0, "operate": 0.75, "release": 0.10, "size": [22.5, 16.5], "h": 19.0},
}
WIRE20 = {"awg": 20, "strands": {"feed": 2, "bus": 2, "large": 2, "small": 1}}
SERVO_MAX_V = 6.0
ADAPTER_5V_USD = 19.40  # lowest listed GST60A05-P1J, 5 V 6 A, 5 % tolerance. Two needed, each with a cord


def read(path):
    with open(path, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def cents(x):
    return round(float(x) * 100)


def basket(options=()):
    rows = {r["ref"]: r for r in read(HERE / "basket.csv")}
    extra = read(HERE / "options.csv")
    for name in options:
        found = [r for r in extra if r["option"] == name]
        if not found:
            raise SystemExit(f"no option {name}")
        for r in found:
            rows[r["ref"]] = {**rows[r["ref"]], **r, "change": "part"}
    return rows


def total(rows, own=(), prices=None, postage=0):
    prices = prices or {}
    if bad := (set(own) | set(prices)) - set(rows):
        raise SystemExit(f"no such ref: {sorted(bad)}")
    keep = [r for k, r in rows.items() if k not in own]
    ends = [sum(cents(prices.get(r["ref"], r[k])) for r in keep) for k in ("low_usd", "high_usd")]
    sellers = sorted({r["seller"] for r in keep})
    return [e + round(100 * postage) * len(sellers) for e in ends], sellers


def with_design(relay=None, wire=None, *, files=False):
    """Run the power model and board fit on a temporary change, then put every value back."""
    parts = P.L.B["parts"]
    saved = copy.deepcopy((P.D["relay"], P.W["awg"], P.STRANDS, parts["K1"]))
    try:
        if relay:
            q = RELAYS[relay]
            P.D["relay"].update(contact_a=q["a_dc"], coil_ohm=q["coil_ohm"], operate_frac=q["operate"], release_frac=q["release"], contact_ohm_max=q["ohm_max"], pins=q.get("pins"))
            parts["K1"].update(box=parts["K1"]["box"][:2] + q["size"], h=q["h"])
        if wire:
            P.W["awg"] = wire["awg"]
            P.STRANDS.update(wire["strands"])
        if files:
            if relay != "G2RL-1A-E" or wire:
                raise ValueError("only the ordered configuration has drawings")
            P.D["relay"]["part"]="Omron G2RL-1A-E DC12"
            pins = P.D["relay"]["pins"]
            P.D["relay"]["pins_basis"] = "Omron G2RL sheet, page 5, bottom view. Coil has no polarity: 1 is + by choice, D2 band at 1"
            parts["K1"]["label"]="K1 G2RL"
            parts["K1"]["sub"] = ["coil {coil_plus} (+) and {coil_minus}, D2 band at {coil_plus}".format(**pins), "in {} + {}, out {} + {}".format(*pins["contact_in"], *pins["contact_out"])]
            report, docs = P.outputs()
            if not all(report["checks"].values()) or not all(P.L.checks().values()):
                raise ValueError("do not emit a failed configuration")
            # Reprice the same circuit with the selected sources. The older
            # economy worksheet in power.cost is separate from this basket.
            costs, _ = total(basket())
            report["cost_usd"]={"this_list":[v/100 for v in costs]}
            report["relay"]["part"]=P.D["relay"]["part"]
            docs["report.json"]=json.dumps(report,indent=1)+"\n"
            docs["wiring.svg"]=docs["wiring.svg"].replace("Ten-motor hand: power and signals","Power and signals · K1 G2RL-1A-E DC12")
            return docs
        return P.calculate(), P.L.checks()
    finally:
        P.D["relay"].clear()
        P.D["relay"].update(saved[0])
        P.W["awg"] = saved[1]
        P.STRANDS.update(saved[2])
        parts["K1"].clear()
        parts["K1"].update(saved[3])


def relay_gates(name):
    r, fit = with_design(relay=name)
    q = RELAYS[name]
    top = P.PS["v"] * (1 + P.PS["tol"])
    return {
        "brick stays within 5 A in a full hold with one large start": r["brick"]["holding, one large start"]["input_a"] <= P.PS["rated_a"],
        "contact is rated above the 5 A input fuse at 12.4 V": q["a_dc"] > P.D["fuse"]["input_a"] and q["v_dc"] >= top,
        "coil pulls in at the lowest brick voltage": r["relay"]["coil_v_sealed"] >= r["relay"]["must_operate_v"],
        "fits the drawn board": all(fit.values()),
        "every other power check still passes": all(r["checks"].values()),
        "contact rating is no lower than the present 16 A": q["a_dc"] >= P.D["relay"]["contact_a"],
    }


def direct_window():
    """One sealed adapter per bank, no regulators. What must its plug deliver?

    Same jack, input fuse, relay contact and feed wires as the present 12 V feed, now carrying bank current.
    """
    v0 = P.REG["v"] * (1 - P.REG["tol_assumed"])
    hold = {c: P.hold_a(c, v0) for c in P.CH}
    low, common = P.SERVO["MG996R"]["v"][0], P.feed_ohm() + 2 * P.bus_ohm()
    motor = 6.0 / P.SERVO["MG996R"]["stall_a_6v"]
    need = max(
        low * (motor + common + P.path_ohm(c)) / motor + common * (P.static_a() + sum(hold[k] for k in P.bank(P.CH[c]["bank"]) if k != c))
        for c in P.CH if P.kind(c) == "MG996R"
    )
    return {
        "lowest_v": need, "highest_v": SERVO_MAX_V,
        "tolerance_allowed_pct": 100 * (SERVO_MAX_V - need) / (SERVO_MAX_V + need),
        "fits_5_pct_tolerance": need / 0.95 <= SERVO_MAX_V / 1.05,
        "fits_3_pct_tolerance": need / 0.97 <= SERVO_MAX_V / 1.03,
    }


def report():
    old = {r["ref"]: r for r in read(HERE.parent / "power/bom.csv") if r["ref"] != "PANEL"}
    rows = basket()
    before = [sum(cents(r[k]) for r in old.values()) for k in ("low_usd", "high_usd")]
    after, sellers = total(rows)
    order = json.loads((HERE.parent / "order/totals.json").read_text(encoding="utf-8"))
    spare = [k for k in rows if f"E-{k}" in order["spare_ids"]]
    stocked = [sum(cents(r[k]) for n, r in old.items() if n not in spare) for k in ("low_usd", "high_usd")]
    stocked_new, _ = total(rows, spare)
    now, new = P.calculate(), with_design(relay="G2RL-1A-E")[0]
    one = "holding, one large start"
    wire, _ = with_design(relay="G2RL-1A-E", wire=WIRE20)
    two_adapters = 2 * (cents(ADAPTER_5V_USD) + cents(rows["CORD"]["low_usd"]))
    replaced = sum(cents(rows[k]["low_usd"]) for k in ("PS1", "CORD", "U1 U2"))
    return {
        "currency": "USD cents, before tax and postage",
        "before": before, "after": after, "saved": [a - b for a, b in zip(before, after)],
        "row_change": {k: [cents(r["low_usd"]) - cents(old[k]["low_usd"]), cents(r["high_usd"]) - cents(old[k]["high_usd"])] for k, r in rows.items() if r["change"] != "none"},
        "named_sellers_before": sorted({r["now_seller"] for r in rows.values()} - {"unnamed"}), "sellers_after": sellers,
        "stocked_workshop": {"before": stocked, "after": stocked_new},
        "horizontal_build": {"before": [order["bench_and_drives"][i] + before[i] - after[i] for i in (0, 1)], "after": order["bench_and_drives"]},
        "electrical": {
            "brick_a_one_start": {"now": round(now["brick"][one]["input_a"], 3), "with_G2RL": round(new["brick"][one]["input_a"], 3), "limit": P.PS["rated_a"]},
            "lowest_servo_start_v": round(min(c["start_v"] for c in new["channels"].values()), 3),
            "wire20_lowest_servo_start_v": round(min(c["start_v"] for c in wire["channels"].values()), 3),
        },
        "relay_gates": {k: relay_gates(k) for k in RELAYS},
        "direct_dc": {**{k: round(v, 3) if isinstance(v, float) else v for k, v in direct_window().items()}, "two_5v_adapters_and_cords": two_adapters, "brick_cord_and_regulators": replaced},
    }


def main():
    a = argparse.ArgumentParser()
    a.add_argument("--check", action="store_true")
    a.add_argument("--own", default="")
    a.add_argument("--price", default="")
    a.add_argument("--with", dest="options", default="")
    a.add_argument("--postage", type=float, default=0, help="USD per seller")
    q = a.parse_args()
    path = HERE / "totals.json"
    if q.own or q.price or q.options or q.postage:
        split = lambda s: [x.strip() for x in s.split(",") if x.strip()]  # noqa: E731
        prices = dict(x.split("=") for x in split(q.price))
        (low, high), sellers = total(basket(split(q.options)), split(q.own), prices, q.postage)
        print(f"${low / 100:.2f} to ${high / 100:.2f} from {len(sellers)} sellers: {', '.join(sellers)}")
        return
    body = json.dumps(report(), indent=1) + "\n"
    docs = with_design(relay="G2RL-1A-E", files=True)
    for key, txt in docs.items():
        target = HERE / "installed" / key
        if q.check:
            if target.read_text(encoding="utf-8")!=txt:
                raise SystemExit(f"{key} is stale")
        else:
            target.parent.mkdir(exist_ok=True)
            target.write_text(txt,encoding="utf-8")
    if q.check:
        if path.read_text(encoding="utf-8") != body:
            raise SystemExit("totals.json is out of date")
        print("current")
    else:
        path.write_text(body, encoding="utf-8")
        print(body)


if __name__ == "__main__":
    main()
