"""Parts, netlist and static checks for the ten-drive rack. Talks to no hardware."""
import itertools
import json
import math
from collections import defaultdict
from pathlib import Path

HERE = Path(__file__).resolve().parent
D = json.loads((HERE / "design.json").read_text())
V = D["values"]
NC = None

EFUSE, WINDOW, NMOS = "TPS259474LRPWR", "TPS3700DDCR", "DMN3023L-7"
PINS = {  # package pin number -> name, from the makers' sheets
    EFUSE: {1: "EN", 2: "OVLO", 3: "PG", 4: "PGTH", 5: "IN", 6: "OUT", 7: "DVDT", 8: "GND", 9: "ILM", 10: "ITIMER"},
    WINDOW: {1: "OUTA", 2: "GND", 3: "INA+", 4: "INB-", 5: "VDD", 6: "OUTB"},
    "TPS70950DBVR": {1: "IN", 2: "GND", 3: "EN", 4: "NC", 5: "OUT"},
}


def build():
    parts = {}

    def add(ref, mpn, value, **pins):
        assert ref not in parts, ref
        parts[ref] = {"mpn": mpn, "value": value, "pins": pins}

    def res(ref, ohm, a, b, note="1/8 W, 0.1 %"):
        add(ref, "resistor", f"{ohm} {note}", **{"1": a, "2": b})

    def cap(ref, value, a, b="RET"):
        add(ref, "capacitor", value, **{"1": a, "2": b})

    def divider(ref, k, top, tap):
        res(f"{ref}H", f"{k[0]}k", top, tap)
        res(f"{ref}L", f"{k[1]}k", tap, "RET")

    # input, stop, run relay
    add("J0", "Kycon KPJX-4S (rating to confirm)", "supply jack, mates R7B", **{"1": "VIN", "2": "RET", "3": "RET", "4": "VIN"})
    add("F0", "blade fuse 32 V", "15 A", **{"1": "VIN", "2": "VIN_F"})
    add("D4", "SMBJ15A", "input TVS, also blows F0 on reversal", K="VIN_F", A="RET")
    add("S1", "NKK S1A", "STOP, 20 A 30 V DC", **{"1": "VIN_F", "2": "VIN_S"})
    add("K1", "Omron G2R-1A-E DC12", "RUN, 16 A 30 V DC", COM="VIN_S", NO="V12_RUN", COIL1="V12_CTL", COIL2="COIL_LO")
    add("D1", "SS14", "keeps the coil dead on reversal", A="VIN_S", K="V12_CTL")
    add("D3", "SS14", "coil flyback", A="COIL_LO", K="V12_CTL")
    add("Q1", NMOS, "relay driver", G="RUN", S="RET", D="COIL_LO")
    # one-shot START
    res("R1", f"{V['start_div_k'][0]}k", "V12_CTL", "START_DIV", "1/8 W, 1 %")
    res("R2", f"{V['start_div_k'][1]}k", "START_DIV", "RET", "1/8 W, 1 %")
    add("S2", "momentary SPDT button, break-before-make", "START", NC="START_DIV", COM="START_C", NO="START_P")
    cap("C1", f"{V['start_uf']} uF 25 V 20 %", "START_C")
    res("R3", f"{V['start_bleed_k']}k", "START_P", "RET", "1/8 W, 1 %")
    add("D2", "BAT54C", "START or OK", A1="START_P", A2="OK", K="RUN")
    res("R4", f"{V['run_bleed_k']}k", "RUN", "RET", "1/8 W, 1 %")
    # logic rail and the shared OK line
    add("U1", "TPS70950DBVR", "5 V logic", IN="V12_RUN", GND="RET", EN=NC, NC=NC, OUT="V5")
    cap("C2", "1 uF 50 V", "V12_RUN")
    cap("C3", "2.2 uF 16 V", "V5")
    res("R5", f"{V['ok_pull_k']}k", "V5", "OK", "1/8 W, 1 %")
    cap("C4", f"{V['ok_nf']} nF", "OK")
    add("J20", "2-pin, to A1 adapter", "data and return only", DATA="DATA", RET="RET")

    for b, ids in D["banks"].items():
        bus, en = f"BUS{b}", f"EN{b}"
        add(f"F{b}", "blade fuse 32 V", "7.5 A", **{"1": "V12_RUN", "2": f"IN{b}"})
        cap(f"C{b}1", "100 uF 35 V low-ESR", f"IN{b}")
        add(f"U{b}1", "Pololu 5673 D42V110F6", "6 V regulator module", VIN=f"IN{b}", GND="RET", VOUT=bus, PG=NC, ENA=NC, ENB=NC, PFM=NC)
        cap(f"C{b}2", "100 uF 25 V", bus)
        add(f"U{b}2", WINDOW, "bus window, 5.3 to 6.6 V", VDD="V5", GND="RET", **{"INA+": f"UV{b}", "INB-": f"OV{b}", "OUTA": "OK", "OUTB": "OK"})
        cap(f"C{b}3", "100 nF", "V5")
        divider(f"R{b}1", V["bus_uv_k"], bus, f"UV{b}")
        divider(f"R{b}2", V["bus_ov_k"], bus, f"OV{b}")
        add(f"Q{b}1", "BSS84", "enable switch, off unless RUN", S=bus, G=f"ENG{b}", D=f"ENT{b}")
        add(f"Q{b}2", NMOS, "enable driver", G="RUN", S="RET", D=f"ENG{b}")
        res(f"R{b}3", "100k", bus, f"ENG{b}", "1/8 W, 1 %")
        divider(f"R{b}4", V["en_k"], f"ENT{b}", en)
        for i in ids:
            ch, n = f"CH{i}", 100 * i
            add(f"U{n+1}", EFUSE, f"channel {i} switch", IN=bus, OUT=ch, GND="RET", EN=en, OVLO=f"OVLO{i}", ILM=f"ILM{i}",
                ITIMER=f"TMR{i}", DVDT=f"SS{i}", PG=NC, PGTH="RET")
            cap(f"C{n+1}", "1 uF 25 V", bus)
            divider(f"R{n+1}", V["ovlo_k"], bus, f"OVLO{i}")
            res(f"R{n+2}", f"{V['ilm_k']}k", f"ILM{i}", "RET")
            cap(f"C{n+2}", f"{V['itimer_nf']} nF C0G/X7R 5 %", f"TMR{i}")
            cap(f"C{n+3}", "3.3 nF 25 V", f"SS{i}")
            cap(f"C{n+4}", f"{V['ch_uf']} uF 16 V low-ESR", ch)
            cap(f"C{n+5}", "1 uF 25 V", ch)
            add(f"D{n+1}", "SS14", "negative clamp at OUT", K=ch, A="RET")
            res(f"R{n+3}", f"{V['bleed_k']:g}k", ch, "RET", "1/4 W, 1 %")
            add(f"U{n+2}", WINDOW, "servo rail window, 4.8 to 7.2 V", VDD="V5", GND="RET",
                **{"INA+": f"CUV{i}", "INB-": f"COV{i}", "OUTA": "OK", "OUTB": "OK"})
            divider(f"R{n+4}", V["ch_uv_k"], ch, f"CUV{i}")
            divider(f"R{n+5}", V["ch_ov_k"], ch, f"COV{i}")
            cap(f"C{n+6}", "100 nF", "V5")
            add(f"U{n+3}", WINDOW, "braking clamp, on above 6.6 V", VDD=ch, GND="RET", **{"INA+": f"CL{i}", "INB-": "RET", "OUTA": f"CG{i}", "OUTB": NC})
            divider(f"R{n+6}", V["clamp_k"], ch, f"CL{i}")
            cap(f"C{n+7}", "100 nF", ch)
            res(f"R{n+7}", "10k", ch, f"CG{i}", "1/8 W, 1 %")
            add(f"Q{n+1}", NMOS, "clamp switch", G=f"CG{i}", S="RET", D=f"CD{i}")
            res(f"R{n+8}", f"{V['clamp_ohm']}", ch, f"CD{i}", "5 W wirewound, flameproof, 5 %")
            add(f"F{i}", "blade fuse 32 V", "2 A", **{"1": ch, "2": f"P{i}"})
            res(f"R{n+9}", "100", "DATA", f"D{i}", "1/4 W, 1 %")
            add(f"J{i}", "3-pin, fits Molex 5264 (confirm)", "servo plug, middle is V+", RET="RET", MID=f"P{i}", DATA=f"D{i}")
    return parts


def nets(parts):
    out = defaultdict(list)
    for ref, p in parts.items():
        for pin, net in p["pins"].items():
            if net is not None:
                out[net].append((ref, pin))
    return out


# ---------------------------------------------------------------- connection checks

SERIES = {"F": ("1", "2"), "S1": ("1", "2"), "K1": ("COM", "NO")}


def power_path(parts, removed=()):
    """Nets reachable from the supply + through closed fuses, switches, regulators and eFuses."""
    edges = defaultdict(set)
    for ref, p in parts.items():
        pins = p["pins"]
        if ref in removed:
            continue
        if ref == "S1" or p["mpn"].startswith("blade"):
            a, b = pins["1"], pins["2"]
        elif ref == "K1":
            a, b = pins["COM"], pins["NO"]
        elif p["mpn"] == EFUSE:
            a, b = pins["IN"], pins["OUT"]
        elif "VOUT" in pins:
            a, b = pins["VIN"], pins["VOUT"]
        else:
            continue
        edges[a].add(b)
    seen, todo = set(), ["VIN"]
    while todo:
        n = todo.pop()
        if n not in seen:
            seen.add(n)
            todo += edges[n]
    return seen


def connection_checks(parts):
    N, c = nets(parts), {}
    allowed_nc = {("U1", "EN"), ("U1", "NC")}
    loose = [(r, k) for r, p in parts.items() for k, n in p["pins"].items() if n is None
             and (r, k) not in allowed_nc and k not in ("PG", "ENA", "ENB", "PFM", "OUTB")]
    c["every pin is wired or deliberately open"] = not loose
    c["no net has only one pin"] = all(len(v) > 1 for v in N.values())
    for mpn, names in PINS.items():
        c[f"{mpn}: pin names match the maker's table"] = all(set(p["pins"]) == set(names.values()) for p in parts.values() if p["mpn"] == mpn)
    servo = {f"P{i}" for i in range(1, 11)}
    c["all ten servos are fed"] = servo <= power_path(parts)
    c["F0, S1 and K1 each cut all ten"] = all(not servo & power_path(parts, (r,)) for r in ("F0", "S1", "K1"))
    c["bank fuse or regulator cuts exactly its bank"] = all(
        servo - power_path(parts, (r,)) == {f"P{i}" for i in ids} for b, ids in D["banks"].items() for r in (f"F{b}", f"U{b}1"))
    c["each eFuse and channel fuse cuts exactly one servo"] = all(
        servo - power_path(parts, (r,)) == {f"P{i}"} for i in range(1, 11) for r in (f"U{100*i+1}", f"F{i}"))
    c["return has no fuse or switch in it"] = not [r for r, k in N["RET"] if parts[r]["mpn"].startswith("blade") or r in ("S1", "K1", "S2")]
    c["all 24 monitor outputs pull the one OK line"] = sum(k in ("OUTA", "OUTB") for _, k in N["OK"]) == 24
    c["RUN drives the relay and both bank enables"] = {r for r, k in N["RUN"] if k == "G"} == {"Q1", "QA2", "QB2"}
    c["START node reaches RUN only through the capacitor and diode"] = {r for r, _ in N["START_P"]} == {"S2", "R3", "D2"} and {r for r, _ in N["START_C"]} == {"S2", "C1"}
    c["logic rail and OK pull-up are dead when K1 is open"] = [r for r, k in N["V5"] if k == "OUT"] == ["U1"] and parts["U1"]["pins"]["IN"] == "V12_RUN"
    c["R7B pins: 1 and 4 are plus, 2 and 3 are return"] = parts["J0"]["pins"] == {"1": "VIN", "2": "RET", "3": "RET", "4": "VIN"}
    c["reversed input meets a diode at every path but F0 and the TVS"] = {r for r, _ in N["VIN_S"]} == {"S1", "K1", "D1"}
    c["servo plus and data never share a net"] = not servo & {f"D{i}" for i in range(1, 11)} and "DATA" not in power_path(parts)
    return c


# ---------------------------------------------------------------- numbers

def threshold(k, vref):
    """min / typical / max trip voltage of a divider over all tolerance corners."""
    t = D["resistor_tol"]
    f = lambda v, s: v * (1 + k[0] * (1 + s * t) / (k[1] * (1 - s * t)))
    return [f(vref[0], -1), f(vref[1], 0), f(vref[2], 1)]


def ohm_per_m(awg, temp=50):
    d = 0.127e-3 * 92 ** ((36 - awg) / 39)
    return 1.03 * 1.724e-8 * (1 + 0.00393 * (temp - 20)) / (math.pi * d * d / 4), math.pi * d * d / 4 * 1e6


def numbers():
    s, r, m, e, q = D["supply"], D["regulator"], D["servo"], D["efuse"], D["monitor"]
    n = {}
    n["bus_v"] = [r["v"] * (1 - r["tol"]), r["v"] * (1 + r["tol"])]
    trip = e["ilm_k_ohm"] / (V["ilm_k"] * 1000)
    n["trip_a"] = [trip * (1 - e["ilm_tol"][0]), trip, trip * (1 + e["ilm_tol"][1])]
    n["fast_trip_a_typ_ratio"] = [e["fast_ratio"] * x for x in n["trip_a"]]
    n["blanking_ms"] = [dv * V["itimer_nf"] / ua for dv, ua in zip(e["timer_dv"], e["timer_ua"])]
    n["servo_stall_a_max"] = m["stall_a"] * (1 + m["tol"])
    n["servo_ohmic_max_a"] = n["bus_v"][1] / m["winding_ohm"]
    n["ovlo_off_v"], n["ovlo_on_v"] = threshold(V["ovlo_k"], e["vth_rise"]), threshold(V["ovlo_k"], e["vth_fall"])
    n["enable_on_v"], n["enable_off_v"] = threshold(V["en_k"], e["vth_rise"]), threshold(V["en_k"], e["vth_fall"])
    n["bus_uv_v"], n["bus_ov_v"] = threshold(V["bus_uv_k"], q["fall_v"]), threshold(V["bus_ov_k"], q["rise_v"])
    n["bus_uv_ok_v"] = threshold(V["bus_uv_k"], q["rise_v"])
    n["ch_uv_v"], n["ch_ov_v"] = threshold(V["ch_uv_k"], q["fall_v"]), threshold(V["ch_ov_k"], q["rise_v"])
    n["clamp_on_v"], n["clamp_off_v"] = threshold(V["clamp_k"], q["rise_v"]), threshold(V["clamp_k"], q["fall_v"])
    rc = V["clamp_ohm"]
    n["clamp_sink_min_a"] = n["clamp_on_v"][0] / (rc * 1.05 + 0.068)
    n["clamp_stuck_on_min_a"] = n["bus_v"][0] / (rc * 1.05 + 0.068 + e["ron_max"])
    # A spinning motor is a source E behind the winding R, so its terminals can never give more than E^2 / 4R.
    n["regen_max_w"] = n["bus_v"][1] ** 2 / (4 * m["winding_ohm"] * (1 - m["winding_tol_assumed"]))
    n["regen_max_a_at_clamp"] = n["regen_max_w"] / n["clamp_on_v"][0]
    lo12 = s["v"] * (1 - s["tol"])
    ib = lambda a: a * n["bus_v"][1] / r["efficiency"] / lo12
    burst = n["servo_ohmic_max_a"]
    n["bank_steady_a"], n["bank_burst_a"] = 5 * n["trip_a"][2], 5 * burst
    n["bank_input_steady_a"] = ib(n["bank_steady_a"])
    n["supply_steady_a"], n["supply_burst_a"] = ib(10 * n["trip_a"][2]), ib(10 * burst)
    n["supply_rated_load_a"] = ib(10 * m["rated_a"])
    p = n["trip_a"][2] ** 2 * e["ron_max"]
    n["efuse_w"], n["efuse_rise_c"] = p, p * e["theta_ja"]
    n["regulator_loss_w_at_max_trip"] = n["bank_steady_a"] * n["bus_v"][1] * (1 / r["efficiency"] - 1)
    n["regulator_loss_w_at_rated"] = 5 * m["rated_a"] * n["bus_v"][1] * (1 / r["efficiency"] - 1)
    a, b = V["start_div_k"]
    q0 = [v * b / (a + b) for v in (lo12, s["v"] * (1 + s["tol"]))]
    tau = V["start_uf"] * V["start_bleed_k"] / 1000
    n["start_pulse_s"] = [0.8 * tau * math.log((q0[0] - 0.4) / D["mosfet"]["vth"][1]), 1.2 * tau * math.log((q0[1] - 0.2) / D["mosfet"]["vth"][0])]
    leak = 24 * q["leak_ua"] * 1e-6
    n["run_gate_v_min"] = (5 * 0.98 - leak * V["ok_pull_k"] * 1e3) * V["run_bleed_k"] / (V["run_bleed_k"] + V["ok_pull_k"]) - 0.4
    # regulator shorted to 12 V: full voltage across the typical 28 mohm switch until overvoltage cut-off (1.2 us typical)
    n["regulator_short_peak_v"] = n["bus_v"][1] + (s["ovp_max_v"] - n["bus_v"][0]) / 0.0282 * 1.2e-6 / (V["ch_uf"] * 1e-6)
    n["energy_to_7v4_without_clamp_mj"] = 0.5 * V["ch_uf"] * 1e-3 * (m["v_max"] ** 2 - n["bus_v"][1] ** 2)
    n["data_swap_fault_ma"] = n["bus_v"][1] / 100 * 1000
    n["wires"] = {}
    amps = {"trunk": n["supply_steady_a"], "bank": n["bank_input_steady_a"]}
    for k, w in D["wire"].items():
        o, area = ohm_per_m(w["awg"])
        i = amps.get(k, n["trip_a"][2])
        n["wires"][k] = {"a": i, "drop_v": 2 * w["one_way_m"] * o * i, "w_per_m": o * i * i,
                         "i2t_to_160c": (115 * area) ** 2, "ms_at_10x_fuse": 1000 * (115 * area / (10 * w["fuse_a"])) ** 2}
    n["servo_v_min_at_max_trip"] = n["bus_v"][0] - n["trip_a"][2] * e["ron_max"] - sum(n["wires"][k]["drop_v"] for k in n["wires"] if k not in amps) - 0.08
    return n


def number_checks(n):
    s, m, r, e = D["supply"], D["servo"], D["regulator"], D["efuse"]
    lim = D["relay"]
    return {
        "lowest trip is at least twice the rated servo current": n["trip_a"][0] >= 2 * m["rated_a"],
        "lowest fast trip (typical 2.01 ratio) covers the published stall current": n["fast_trip_a_typ_ratio"][0] >= n["servo_stall_a_max"],
        "highest trip is at most 75 % of the 2 A channel fuse": n["trip_a"][2] <= 0.75 * s["channel_fuse_a"] + 0.01,
        "bank at five highest trips stays under the 7.5 A input fuse by 25 %": n["bank_input_steady_a"] <= 0.75 * s["bank_fuse_a"],
        "bank burst stays under the regulator's typical curve": n["bank_burst_a"] <= r["typical_a"],
        "supply covers ten highest trips": n["supply_steady_a"] <= s["a"],
        "supply covers ten servos at the ohmic limit together": n["supply_burst_a"] <= s["a"],
        "main fuse is loaded to 75 % or less at ten highest trips": n["supply_steady_a"] <= 0.75 * s["main_fuse_a"],
        "relay contact covers the main fuse": lim["contact_a"] >= s["main_fuse_a"] and lim["contact_v"] > s["ovp_max_v"],
        "clamp never fires from a healthy bus": n["clamp_off_v"][0] > n["bus_v"][1],
        "clamp fires before the servo overvoltage alarm": n["clamp_on_v"][2] < n["ch_ov_v"][0],
        "servo overvoltage alarm sits under the 7.4 V maximum": n["ch_ov_v"][2] < m["v_max"],
        "channel overvoltage switch-off sits between bus and 7.4 V": n["bus_v"][1] < n["ovlo_off_v"][0] and n["ovlo_off_v"][2] < m["v_max"],
        "bus alarms sit outside the healthy bus": n["bus_uv_ok_v"][2] < n["bus_v"][0] and n["bus_ov_v"][0] > n["bus_v"][1],
        "servo low alarm is above the servo's own 4 V limit": n["ch_uv_v"][0] > m["firmware_low_v"],
        "servo low alarm stays under the voltage at full trip": n["ch_uv_v"][2] < n["bus_v"][0] - n["trip_a"][2] * e["ron_max"],
        "clamp sinks at least 3 x the largest braking current": n["clamp_sink_min_a"] >= 3 * n["regen_max_a_at_clamp"],
        "clamp resistor is rated for the largest braking power": n["regen_max_w"] <= V["clamp_w"],
        "a clamp stuck on always trips its channel": n["clamp_stuck_on_min_a"] > n["trip_a"][2],
        "RUN holds the transistor gates above their 2.5 V rating point": n["run_gate_v_min"] > 2.5,
        "START pulse outlasts relay, regulator and soft start by 3 x": n["start_pulse_s"][0] > 3 * (0.015 + 0.010 + 0.013),
        "START pulse ends within 1 s even if held": n["start_pulse_s"][1] < 1.0,
        "regulator short leaves the servo rail under 7.4 V (hand calculation, typical delay)": n["regulator_short_peak_v"] < m["v_max"],
        "swapped servo plug current is 0.1 A or less through the data resistor": n["data_swap_fault_ma"] <= 100,
    }


# net -> highest voltage in the worst single fault considered (supply at its 16.2 V trip, regulator shorted)
def rating_checks(parts, n):
    hi = D["supply"]["ovp_max_v"]
    tap = lambda k, v: v * k[1] / (k[0] + k[1])
    start = tap(V["start_div_k"], hi)
    ch = n["ch_ov_v"][2]
    net = {"RET": 0, "V5": 5.1, "OK": 5.1, "RUN": start, "START_DIV": start, "START_C": start, "START_P": start,
           **{k: hi for k in ("VIN", "VIN_F", "VIN_S", "V12_RUN", "V12_CTL", "COIL_LO")}}
    for b in D["banks"]:
        net |= {f"IN{b}": hi, f"BUS{b}": hi, f"ENG{b}": hi, f"ENT{b}": hi, f"EN{b}": tap(V["en_k"], hi),
                f"UV{b}": tap(V["bus_uv_k"], hi), f"OV{b}": tap(V["bus_ov_k"], hi)}
    for i in range(1, 11):
        net |= {f"CH{i}": ch, f"P{i}": ch, f"CG{i}": ch, f"CD{i}": ch, f"OVLO{i}": tap(V["ovlo_k"], hi), f"CUV{i}": tap(V["ch_uv_k"], ch),
                f"COV{i}": tap(V["ch_ov_k"], ch), f"CL{i}": tap(V["clamp_k"], ch)}
    limits = {EFUSE: {"IN": 23, "OUT": 23, "EN": 5, "OVLO": 6.5}, WINDOW: {"VDD": 18, "OUTA": 18, "OUTB": 18, "INA+": 6.5, "INB-": 6.5},
              "TPS70950DBVR": {"IN": 30}, NMOS: {"D": 30, "G": 20}, "BSS84": {"S": 50, "G": 20, "D": 50}, "SS14": {"K": 40},
              "Pololu 5673 D42V110F6": {"VIN": 60}, "BAT54C": {"K": 30}}
    bad, count = [], 0
    for ref, p in parts.items():
        for pin, top in limits.get(p["mpn"], {}).items():
            node = p["pins"][pin]
            if node is not None:
                count += 1
                if net[node] > top:
                    bad.append(f"{ref}.{pin} {net[node]:.1f} > {top}")
    return {f"all {count} rated pins stay inside limits with 16.2 V in and a shorted regulator": not bad}, bad


def rows(parts):
    net_rows = [(net, ref, pin) for net, v in sorted(nets(parts).items()) for ref, pin in v]
    group = defaultdict(list)
    for ref, p in parts.items():
        group[(p["mpn"], p["value"] if p["mpn"] in ("resistor", "capacitor") or p["mpn"].startswith("blade") else "")].append(ref)
    bom = [(len(r), k[0], k[1] or parts[r[0]]["value"], " ".join(r)) for k, r in group.items()]
    return net_rows, bom
