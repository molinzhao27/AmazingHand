"""Offline consistency check of the ten-drive controller. Reads the design, compiles controller.cpp for the desktop, touches no port.

python audit.py            checks and open findings
python audit.py --strict   also fail while a finding is open
"""

import argparse
import csv
import json
import math
import re
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
GRIP = HERE.parent
MAIN = GRIP / "control/firmware/main"
RELAY = "Omron G2RL-1A-E DC12"
US_PER_DEG = 2000 / 180  # nominal servo, not measured


def text(p):
    return (GRIP / p).read_text(encoding="utf-8")


def rows(p):
    return list(csv.DictReader(text(p).splitlines()))


def cents(x):
    return round(float(x) * 100)


D = json.loads(text("power/design.json"))
REP = json.loads(text("power_value/installed/report.json"))
WIRES = rows("power_value/installed/wires.csv")
ENDS = [(w["start"], w["end"]) for w in WIRES]


def consistency():
    pins = {r["signal"]: r for r in rows("power_value/installed/pins.csv")}
    code = re.findall(
        r'\{"(\w+)", (\d+), ([01]), Role::',
        (MAIN / "channels.h").read_text(encoding="utf-8"),
    )
    header = (MAIN / "controller.h").read_text(encoding="utf-8")
    num = {k: int(v) for k, v in re.findall(r"\b([A-Z_]+_M[VS]) = (\d+)", header)}
    aux = dict(
        re.findall(
            r"PIN_(\w+) = (\d+)", (MAIN / "channels.h").read_text(encoding="utf-8")
        )
    )
    ok = {"ten channels in firmware": len(code) == 10}
    ok["pin, bank, fuse and plug agree: firmware, pins.csv, design.json, wires.csv"] = (
        all(
            pins[c]["gpio"] == g == str(D["channels"][c]["gpio"])
            and pins[c]["bank"] == "AB"[int(b)] == D["channels"][c]["bank"]
            and pins[c]["fuse"] == D["channels"][c]["fuse"]
            and (f"A1 GPIO{g} via 470", f"{pins[c]['plug']} SIG {c}") in ENDS
            and (pins[c]["fuse"], f"{pins[c]['plug']} V+ {c}") in ENDS
            and (f"BANK {pins[c]['bank']} bus", pins[c]["fuse"]) in ENDS
            for c, g, b in code
        )
    )
    ok["permit, bank sense and thermistor pins agree"] = len(aux) == 5 and all(
        pins[k]["gpio"] == v for k, v in aux.items()
    )
    colour = {"A": "red", "B": "brown"}
    ok["banks never share a wire colour"] = all(
        w["colour"] == colour[pins[w["end"].split()[-1]]["bank"]]
        for w in WIRES
        if " V+ " in w["end"]
    )
    chain = [
        ("J0 centre", "F0"),
        ("F0", "K1 contact in"),
        ("F0", "S2 START"),
        ("S2 START", "K1 coil +"),
        ("K1 contact out", "D1 anode"),
        ("D1 cathode", "K1 coil +"),
        ("K1 coil -", "S1 STOP"),
        ("S1 STOP", "Q1 collector"),
        ("Q1 emitter", "GND12 bus"),
        ("A1 GPIO16", "Q1 base via 1k"),
        ("K1 contact out", "U1 in +"),
        ("K1 contact out", "U2 in +"),
    ]
    ok["START, seal-in, STOP and permit are wired in series as intended"] = all(
        e in ENDS for e in chain
    )
    ok["installed report is for the ordered relay"] = REP["relay"][
        "part"
    ] == RELAY and any(RELAY in r["item"] for r in rows("order/parts.csv"))
    ok["installed report has no failed check"] = all(REP["checks"].values())
    ok["one large start in a full hold fits the brick"] = (
        REP["brick"]["holding, one large start"]["input_a"] <= D["supply"]["rated_a"]
    )
    ok["firmware moves one motor at a time on both banks"] = (
        "constexpr uint8_t banks = 3;"
        in (MAIN / "controller.cpp").read_text(encoding="utf-8")
    )
    err, v, t = (
        D["wiring"]["adc_error_v"],
        D["regulator"]["v"],
        D["regulator"]["tol_assumed"],
    )
    ok["voltage trips miss normal running, even with the reading error"] = (
        v * (1 + t) + err < num["RAIL_HIGH_MV"] / 1000
        and REP["accept_on_real_parts"]["bank bus during a large start, least V"] - err
        > num["RAIL_LOW_MV"] / 1000
    )
    basket = {r["ref"]: r for r in rows("power_value/basket.csv")}
    order = {
        r["id"][2:]: r for r in rows("order/parts.csv") if r["id"].startswith("E-")
    }
    ok["order list and basket hold the same rows and prices"] = set(basket) == set(
        order
    ) and all(
        cents(basket[k][c]) == cents(order[k][c])
        for k in basket
        for c in ("low_usd", "high_usd")
    )
    ok["totals add up"] = [
        sum(cents(r[c]) for r in basket.values()) for c in ("low_usd", "high_usd")
    ] == json.loads(text("order/totals.json"))["by_section"]["Electronics"]
    fuses = [D["fuse"]["input_a"]] + [
        D["fuse"]["branch"][{3.0: "MG996R", 2.0: "MG90S"}[f["rating_a"]]]["a"]
        for f in REP["fuses"].values()
    ]
    ok["fuse order covers four 3 A, two 2 A, one 5 A"] = (
        sorted(fuses) == [2, 2, 3, 3, 3, 3, 5]
        and "four 3 A, two 2 A, one 5 A" in order["F0-F6 fuses"]["item"]
    )
    ok["shipped calibration is empty"] = (
        len(
            re.findall(
                r"/\* \w+ +\*/ UNSET,",
                (MAIN / "calibration.h").read_text(encoding="utf-8"),
            )
        )
        == 10
    )
    return ok


def fist():
    """Pulse offsets for the project's own open-close-open sequence. Nominal servo, invented rest pulse."""
    seq = json.loads(
        (GRIP.parent / "dynamics/trimmed.json").read_text(encoding="utf-8")
    )["trials"]["nominal"]
    at, moves = {}, []
    for stage in (
        "clear",
        "folded",
        "fist",
        "HOLD",
        "unfold_thumb",
        "open_fingers",
        "return",
    ):
        if stage == "HOLD":
            moves.append("hold")
            continue
        for c, mm in seq[stage]["input_mm_rel_rest"].items():
            r = D["servo"][
                "MG996R" if c.endswith("_flex") and c != "thumb_flex" else "MG90S"
            ]["drum_mm"]
            us = round(math.degrees(max(mm, 0) / r) * US_PER_DEG)
            if us != at.get(c, 0):
                moves.append(f"{c} {1500 + us if us else 'rest'}")
                at[c] = us
    return moves


def findings():
    out = {}
    with tempfile.TemporaryDirectory() as d:
        exe = Path(d) / "probe"
        subprocess.run(
            [
                "c++",
                "-std=c++17",
                "-Wall",
                "-Wextra",
                "-O1",
                f"-I{MAIN}",
                str(MAIN / "controller.cpp"),
                str(HERE / "probe.cpp"),
                "-o",
                str(exe),
            ],
            check=True,
            timeout=90,
        )
        moves = fist()

        def probe(*a):
            r = subprocess.run(
                [str(exe), *map(str, a)],
                input="\n".join(moves),
                capture_output=True,
                text=True,
                timeout=30,
            )
            if r.returncode:
                raise SystemExit(f"probe {a}: {r.stdout}")
            return r.stdout.strip()

        plan = Path(d) / "plan"
        subprocess.run(
            [
                "c++",
                "-std=c++17",
                "-O1",
                f"-I{MAIN}",
                str(MAIN / "controller.cpp"),
                str(GRIP / "control/host/plan.cpp"),
                "-o",
                str(plan),
            ],
            check=True,
            timeout=90,
        )

        def check(speed, delay):
            return subprocess.run(
                [str(plan), str(speed), str(delay)],
                input="\n".join(moves),
                capture_output=True,
                text=True,
                check=True,
                timeout=30,
            ).stdout.strip()

        table = {(v, g): check(v, g) for v in (200, 400, 1000, 2000) for g in (0, 3000)}
        fast = all(
            table[v, 0].startswith("ok ") and "hold " in table[v, 0]
            for v in (400, 1000, 2000)
        )
        out["1 scripted return reserve"] = (
            not fast or table[200, 0] != "refused 4 opened",
            f"{len(moves) - 1} moves. Uninterrupted script and 3 s typing (unsupported): {table}",
        )
        s = D["sense"]
        tau = 1e-3 * (s["top_ohm"] + s["bottom_ohm"])
        parts = {p["ref"]: p for p in rows("power_value/installed/components.csv")}
        empty = REP["empty_bank_discharge"]
        tmax = empty["worst_s"]
        # Reproduce the step threshold in the controller using a first-order envelope.
        # The regulator's output capacitance still has to be measured.
        tau_equiv = tmax / math.log(5.5)
        right = all(
            (f"BANK {bank} bus", f"RB{i} bleeder 1k end 1") in ENDS
            and (f"RB{i} bleeder 1k end 2", "GND bus") in ENDS
            and parts[f"RB{i}"]["value"] == "1k 1/4 W"
            for i, bank in enumerate("AB", 1)
        )
        no_bleed = probe("drain", tau)
        with_bleed = probe("drain", tau_equiv)
        out["2 empty bank discharge"] = (
            not right
            or not 0 < tmax < empty["allowed_s"] <= 2.9
            or with_bleed != "DISARMED NONE"
            or no_bleed != "FAULT RAILS_LIVE",
            f"Unloaded model {tmax:.3f} s. Without bleeders {no_bleed}. With bleeders {with_bleed}.",
        )
        arm = probe("empty")
    linked = any(
        w["start"] == "GND12 bus"
        and w["end"] == "GND bus"
        and w["strands"] == "3"
        and w["awg"] == "22"
        for w in WIRES
    )
    out["3 hard return and calibration lock"] = (
        not linked or arm != "no not-calibrated",
        f"Ground link present {linked}. Shipped firmware answers '{arm}'.",
    )
    diode = parts["D2"]
    out["4 reverse-biased D2"] = (
        not {("D2 cathode (band)", "K1 coil +"), ("D2 anode", "K1 coil -")}.issubset(
            ENDS
        )
        or (diode["end_1"], diode["end_2"]) != ("K1 coil -", "K1 coil +"),
        "Banded cathode on coil +.",
    )
    terminals = {
        ("K1 coil +", "K1 pin 1"),
        ("K1 coil -", "K1 pin 8"),
        ("K1 contact in", "K1 pins 3 and 6, both"),
        ("K1 contact out", "K1 pins 4 and 5, both"),
    }
    out["5 bottom view G2RL terminal pairs"] = (
        not terminals.issubset(ENDS),
        "Coil 1 and 8. Supply to 3+6, load on 4+5.",
    )
    return out


def main():
    a = argparse.ArgumentParser()
    a.add_argument("--strict", action="store_true")
    q = a.parse_args()
    checks, found = consistency(), findings()
    for k, v in checks.items():
        print("ok  " if v else "FAIL", k)
    for k, (is_open, why) in found.items():
        print("OPEN" if is_open else "done", k, "\n      ", why)
    return int(
        not all(checks.values()) or (q.strict and any(o for o, _ in found.values()))
    )


if __name__ == "__main__":
    sys.exit(main())
