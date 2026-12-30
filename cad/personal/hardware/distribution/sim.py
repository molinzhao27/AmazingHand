"""Time simulation of the run latch, eFuses and braking clamp. A model, not a measurement.

Three channels are followed: A1 takes the fault, A2 stands for the other four of bank A, B1 for all of bank B.
Steps are 20 us, so sub-microsecond events (eFuse fast trip, wiring inductance) are outside this model.
Regulator soft start and output capacitance, thermal trip time and supply recovery are assumed values.
"""
from concurrent.futures import ProcessPoolExecutor

from circuit import D, V, numbers

DT = 20e-6
N = numbers()
E, R, S = D["efuse"], D["regulator"], D["servo"]
TYP = {"vth": 1.3, "blank": 1, "trip": 1, "c1": 1.0}


class Channel:
    def __init__(self, bank, count):
        self.bank, self.count = bank, count
        self.v, self.i, self.gate, self.full, self.latched, self.off = 0.0, 0.0, 0.0, False, False, True
        self.over = self.hot = 0.0
        self.clamp, self.uv_ok, self.ov_ok = False, False, True


def run(end=1.6, v12=lambda t: 12.0, stop=lambda t: True, press=lambda t: 0.1 < t < 0.2, load=None, regen=None, bus_fault=None,
        corner=None, broken=(), latch=True, charged=True, sample=50):
    """broken: k1_welded, q1_short, v5_dead, clamp_open, clamp_stuck, ok_stuck, start_stuck. latch=False: eFuses alone, always enabled.
    charged: 12 V has been present for a few seconds, so the START capacitor is full."""
    k = {**TYP, **(corner or {})}
    trip, blank = N["trip_a"][k["trip"]], N["blanking_ms"][k["blank"]] / 1000
    ch = {"A1": Channel("A", 1), "A2": Channel("A", 4), "B1": Channel("B", 5)}
    bus, ramp, en, sup = {"A": 0.0, "B": 0.0}, {"A": 0.0, "B": 0.0}, {"A": 0.0, "B": 0.0}, {"A": False, "B": False}
    c1, node, ok, run_v, v5, rail = 12 * V["start_div_k"][1] / sum(V["start_div_k"]) * charged, 0.0, 0.0, 0.0, 0.0, 0.0
    k1, k1_t = False, 0.0
    tau_start = V["start_uf"] * 1e-6 * k["c1"] * V["start_bleed_k"] * 1e3
    tau_ok, tau_run = V["ok_pull_k"] * V["ok_nf"] * 1e-6, V["run_bleed_k"] * 1e3 * 3 * D["mosfet"]["ciss_pf"] * 1e-12
    a, b = V["start_div_k"]
    trace, on_edges, was_on, peak = [], [], False, 0.0
    c = V["ch_uf"] * 1e-6
    for step in range(int(end / DT)):
        t = step * DT
        src = v12(t) if stop(t) else 0.0
        # START one-shot
        if press(t) or "start_stuck" in broken:
            c1 -= c1 * DT / tau_start
            node = c1
        else:
            c1 += (src * b / (a + b) - c1) * DT / (V["start_uf"] * 1e-6 * k["c1"] * a * b / (a + b) * 1e3)
            node = 0.0
        run_v = max(run_v * (1 - DT / tau_run), node - 0.3, ok - 0.3, 0.0)
        go = run_v > k["vth"]
        # relay: pulls in at 70 %, lets go below 15 % (held in between), with contact delays
        coil = src - 0.3 if go or "q1_short" in broken else 0.0
        want = coil > 0.70 * 12 or (k1 and coil > 0.15 * 12)
        k1_t = k1_t + DT if want != k1 else 0.0
        if k1_t > (0.015 if want else 0.005):
            k1, k1_t = want, 0.0
        closed = k1 or "k1_welded" in broken or not latch
        # 12 V after K1, with the input capacitors carrying the load
        draw = sum(x.i * x.count for x in ch.values()) * 6 / 0.9 / max(rail, 3.0)
        rail = src if closed and src >= rail else max(rail - (draw + 0.01) * DT / 200e-6, 0.0)
        v5 = 0.0 if "v5_dead" in broken else min(5.0, v5 + 5 * DT / 1.5e-3) if rail > 5.5 else min(v5, rail)
        for g in bus:
            total = sum(x.i * x.count for x in ch.values() if x.bank == g)
            ramp[g] = min(1.0, ramp[g] + DT / (R["soft_start_ms_assumed"] / 1000)) if rail > 6.2 else 0.0
            goal = min(6.0 * ramp[g], rail)
            if bus_fault and g == "A":
                goal = bus_fault(t, goal, rail)
            if goal >= bus[g] and total < R["typical_a"]:
                bus[g] = goal
            else:
                bus[g] = max(goal, bus[g] - max(total - R["typical_a"] * (rail > 6.2), 0.02) * DT / 500e-6)
            en[g] = bus[g] * 10 / 45.7 if (go or not latch) else en[g] * 0.1
            hi = N["bus_ov_v"][1] if v5 > 1.8 else 99
            sup[g] = N["bus_uv_v"][1] < bus[g] < hi if sup[g] else N["bus_uv_ok_v"][1] < bus[g] < hi
        for name, x in ch.items():
            vin = bus[x.bank]
            if en[x.bank] < E["en_clear_v"] or vin < 0.5:
                x.latched = False
            uv = en[x.bank] < (1.09 if not x.off else 1.20)
            ov = vin > (N["ovlo_off_v"][1] if not x.off else N["ovlo_on_v"][1])
            x.off = uv or ov or x.latched
            want_i = load(t, x.v) if load and name == "A1" else S["idle_a"] if x.v > 4 else 0.0
            back = regen(t) / max(x.v, 3.0) if regen and name == "A1" else 0.0
            if name == "A1" and "clamp_stuck" in broken:
                x.clamp = x.v > 1.8
            elif x.clamp != (x.v > (N["clamp_off_v"][1] if x.clamp else N["clamp_on_v"][1])):
                x.clamp = not x.clamp
            if name == "A1" and "clamp_open" in broken:
                x.clamp = False
            g_out = 1 / (V["bleed_k"] * 1000) + (1 / (V["clamp_ohm"] + 0.05) if x.clamp else 0.0)
            if x.off:
                x.full, x.gate, x.over, x.hot = False, x.v, 0.0, 0.0
                x.i, g_fet, drive = 0.0, 0.0, 0.0
            else:
                x.gate = min(vin, max(x.gate, x.v) + E["dvdt_v_per_ms"] * 1000 * DT) if not x.full else vin
                x.full = x.full or x.gate >= vin
                g_fet, drive = 1 / (E["ron_max"] + 0.01), x.gate
            new = (c / DT * x.v + drive * g_fet - want_i + back) / (c / DT + g_fet + g_out)
            i = (drive - new) * g_fet
            if not x.off:
                if i < 0:  # ideal-diode action: no current back to the bus
                    i = 0.0
                    new = (c / DT * x.v - want_i + back) / (c / DT + g_out)
                limit = trip if (not x.full or x.hot > 0) else E["fast_ratio"] * trip
                if i > limit:  # start-up, or restart after a fast trip: regulated at the trip current until hot
                    x.hot += DT
                    i = trip
                    new = (c / DT * x.v + i - want_i + back) / (c / DT + g_out)
                    if x.hot > E["thermal_trip_ms_assumed"] / 1000 and x.v < 3.0:
                        x.latched = True
                else:
                    x.hot = 0.0
                x.over = x.over + DT if x.full and i > trip * 0.999 else 0.0
                if x.over > blank:
                    x.latched = True
            x.i, x.v = i, max(new, 0.0)
            x.uv_ok = x.v > N["ch_uv_v"][1] * (1 if x.uv_ok else 1.014)
            x.ov_ok = x.v < N["ch_ov_v"][1]
        peak = max(peak, ch["A1"].v)
        good = v5 > 1.8 and all(sup.values()) and all(x.uv_ok and x.ov_ok for x in ch.values())
        if "ok_stuck" in broken:
            good = v5 > 1.8
        ok = ok + (v5 * 0.955 - ok) * DT / tau_ok if good else 0.0
        on = any(not x.off for x in ch.values())
        if on and not was_on:
            on_edges.append(t)
        was_on = on
        if step % sample == 0:
            trace.append((t, src, rail, bus["A"], ch["A1"].v, ch["A1"].i, ch["B1"].v, run_v, k1 * 1.0, ok))
    return {"trace": trace, "on_edges": on_edges, "on": was_on, "live": sum(not x.off for x in ch.values()), "peak_servo_v": peak,
            "k1": k1, "channels_on": {n: not x.off for n, x in ch.items()}}


def pulse(t0, t1, hi, lo):
    return lambda t, *_: hi if t0 <= t < t1 else lo


def first_off(r, after):
    """Time from the fault to the servo rail of A1 falling under 4.5 V, ms."""
    for row in r["trace"]:
        if row[0] >= after and row[4] < 4.5:
            return 1000 * (row[0] - after)
    return None


def scenarios(corner=None):
    kw = {"corner": corner}
    idle = S["idle_a"]
    regen = lambda t: N["regen_max_w"] if 0.9 < t < 1.0 else 0.0
    short = lambda t0: (lambda t, v: min(v / 0.1, 50.0) if t > t0 else idle)
    dip = lambda ms, back=12.0: (lambda t: 0.0 if 0.9 < t < 0.9 + ms / 1000 else back)
    return {
        # name: (keyword arguments, expected end state, sentence)
        "start": (dict(), "on", "normal START"),
        "no_press": (dict(press=lambda t: False, charged=False), "never", "12 V arrives, nobody presses START"),
        "held_at_power_up": (dict(press=lambda t: True, charged=False), "never", "START held or jammed before 12 V arrives"),
        "held_then_fault": (dict(press=lambda t: t > 0.7, load=pulse(1.45, 9, 1.8, idle), end=2.2), "off", "START held down, then an overload"),
        "brownout_2ms": (dict(v12=dip(2)), "ride", "12 V drops out for 2 ms"),
        "brownout_50ms": (dict(v12=dip(50), end=1.8), "ride_or_off", "12 V drops out for 50 ms, servos idle"),
        "brownout_loaded_50ms": (dict(v12=dip(50), end=1.8, load=lambda t, v: 1.0 if v > 4 else 0), "off", "12 V drops out for 50 ms, servo loaded"),
        "brownout_600ms": (dict(v12=dip(600), end=2.2), "off", "12 V lost for 0.6 s and returns"),
        "stop_cycled": (dict(stop=lambda t: not 0.9 < t < 1.5, end=2.2), "off", "STOP opened, then closed again"),
        "burst": (dict(load=pulse(0.9, 0.91, 2.2, idle)), "ride", "published stall current for 10 ms"),
        "overload": (dict(load=pulse(0.9, 9, 1.8, idle)), "off", "1.8 A held on one servo"),
        "short": (dict(load=short(0.9)), "off", "0.1 ohm short on one servo"),
        "start_into_short": (dict(load=short(0.0)), "off", "START into a shorted servo"),
        "braking": (dict(regen=regen), "ride", "largest possible braking power for 0.1 s"),
        "regulator_short": (dict(bus_fault=lambda t, g, rail: rail if t > 0.9 else g), "off", "bank A regulator fails to 12 V"),
        "bus_spike": (dict(bus_fault=lambda t, g, rail: 8.0 if 0.9 < t < 0.95 else g), "off", "bank A at 8 V for 50 ms, then normal"),
        "k1_welded_brownout": (dict(v12=dip(600), end=2.2, broken=("k1_welded",)), "off", "K1 welded shut, 12 V lost and returns"),
        "q1_short_power_up": (dict(press=lambda t: False, broken=("q1_short",)), "never", "relay driver shorted at power-up"),
        "logic_rail_dead": (dict(broken=("v5_dead",)), "off", "5 V logic rail dead, START pressed"),
        "clamp_stuck_on": (dict(broken=("clamp_stuck",)), "off", "braking clamp stuck on"),
        "clamp_open_braking": (dict(broken=("clamp_open",), regen=regen), "off", "braking clamp failed open, then hard braking"),
        "ok_stuck_overload": (dict(broken=("ok_stuck",), load=pulse(0.9, 9, 1.8, idle)), "one_off", "OK line stuck high, overload"),
        "ok_stuck_brownout": (dict(broken=("ok_stuck",), v12=dip(600), end=2.2), "off", "OK line stuck high, 12 V lost and returns"),
        # what the earlier drawing does without the latch
        "eFuse_only_brownout": (dict(v12=dip(600), end=2.2, latch=False, press=lambda t: False), "restarts", "eFuses alone: 12 V lost and returns"),
        "eFuse_only_bus_spike": (dict(bus_fault=lambda t, g, rail: 8.0 if 0.9 < t < 0.95 else g, latch=False, press=lambda t: False), "restarts",
                                 "eFuses alone: bank at 8 V for 50 ms"),
    }, kw


NEVER_RAN = ("logic_rail_dead", "clamp_stuck_on", "start_into_short")  # the fault is there from the start


def verdict(want, r):
    """No case may switch a servo back on after its fault without a new START, and it must have been running before the fault."""
    t0 = 1.35 if r["name"] == "held_then_fault" else 0.80
    ran = all(row[4] > 5.5 and row[6] > 5.5 for row in r["trace"] if t0 < row[0] < t0 + 0.09)
    if want in ("ride", "ride_or_off", "off", "one_off", "restarts") and not ran and r["name"] not in NEVER_RAN:
        return False
    again = [t for t in r["on_edges"] if t > 0.75]
    if want == "never":
        return not r["on_edges"]
    if want == "on":
        return r["live"] == 3 and len(r["on_edges"]) == 1
    if want == "ride":
        return r["live"] == 3 and not again and min(row[6] for row in r["trace"] if row[0] > 0.8) > 4.8
    if want == "off":
        return r["live"] == 0 and not again
    if want == "ride_or_off":
        return r["live"] in (0, 3) and not again
    if want == "one_off":
        return r["live"] == 2 and not r["channels_on"]["A1"] and not again
    # "restarts": bank A went dead and came back with nobody pressing START
    a1 = [row[4] for row in r["trace"] if row[0] > 0.9]
    return r["live"] == 3 and min(a1) < 5.0 and a1[-1] > 5.5


CORNERS = {"typical": None, "early gates, short blanking, low trip": {"vth": 0.8, "blank": 0, "trip": 0, "c1": 1.2},
           "late gates, long blanking, high trip": {"vth": 1.8, "blank": 2, "trip": 2, "c1": 0.8}}


def one(job):
    label, name = job
    cases, kw = scenarios(CORNERS[label])
    r = run(**cases[name][0], **kw)
    r["name"] = name
    return r


def simulate():
    out, traces = {}, {}
    names = list(scenarios()[0])
    jobs = [(label, name) for label in CORNERS for name in names]
    with ProcessPoolExecutor(4) as pool:
        results = dict(zip(jobs, pool.map(one, jobs)))
    for label in CORNERS:
        for name, (args, want, text) in scenarios()[0].items():
            r = results[label, name]
            out.setdefault(name, {"case": text, "expected": want, "pass": {}, "peak_servo_v": 0, "a1_off_ms": {}})
            o = out[name]
            o["pass"][label] = bool(verdict(want, r))
            o["peak_servo_v"] = round(max(o["peak_servo_v"], r["peak_servo_v"]), 2)
            fault_at = 1.45 if name == "held_then_fault" else 0.9
            ms = first_off(r, fault_at)
            if ms is not None and want == "off" and name not in NEVER_RAN:
                o["a1_off_ms"][label] = round(ms, 1)
            if label == "typical":
                traces[name] = r["trace"]
    return out, traces


if __name__ == "__main__":
    for name, o in simulate()[0].items():
        print(f"{name:24s} {o['expected']:12s} {list(o['pass'].values())} {o['peak_servo_v']} {o['a1_off_ms']}")
