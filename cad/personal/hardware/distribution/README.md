# Ten-drive power distribution

Reference circuit for the ten STS3215-C001 desk rack: 12 V in, two 6 V banks, ten protected servo outputs, and a proposed run latch intended to prevent unattended restarts. It fills in the "not designed" parts of the [electrical pack](../electrical/README.md).

> **HOLD. Do not order boards, build or power this.** It is calculated and simulated only. It needs a review by a qualified electronics engineer who did not write it, then the bench tests below. The [two-servo bench panel](../electrical/README.md#bench-panel) is still the only stage to work towards.

**Nothing here limits finger or tendon force.** No fuse, trip, current or PWM setting protects a hand.

![Sheet 1](schematic_1_control.svg)
![Sheet 2](schematic_2_channel.svg)

## Blockers from the electrical pack

| Blocker | What the source says | Answer here | State |
| --- | --- | --- | --- |
| Restart after a fault | The TPS259474L latches a sustained overload and overheating. It does **not** latch undervoltage, overvoltage or a hard short. Above about twice its trip it retries after 30 µs. The supply also retries | One OK line watches both banks and all ten servo rails. Any fault drops K1 and both bank enables until START | Simulated |
| Clearing the latch | Enable must fall below 0.45 V, not just below the turn-on level | Enable rests at 0 V and is lifted only by RUN | Calculated |
| START held or jammed | | A charged capacitor gives one pulse of 0.25 to 0.76 s. Wait 2 s between presses | Simulated |
| Fault signal | The power-good pin also drops whenever the switch blocks reverse current, so normal braking would stop the rack | Pin not used. A separate detector watches each servo rail | Simulated |
| Braking energy | The switch blocks current back to the bus. 470 µF alone absorbs only 4 mJ before 7.4 V | A 2.2 Ω, 5 W clamp per servo, on at 6.5 to 6.6 V | Simulated |
| Channel trip | A start can draw about 2.4 A | Trip raised to 1.10 to 1.49 A (2.55 kΩ). The fast trip is about 2.2 A or more | Calculated |
| Reversed input | | D1 keeps K1 open. D4 conducts and should open F0, or the supply shuts down | By inspection |
| Supply plug | R7B: pins 1 and 4 are plus, 2 and 3 are return. Return is tied to mains earth | J0 follows this | From data sheet |
| Servo plug | Feetech's table has pin 1 = ground. Its drawing has pin 1 = data. Both have V+ in the middle | Label by function and prove by meter. If ground and data are swapped, R109 holds the current to about 60 mA, but parts may still be damaged | **Open until measured** |

## Results

`build.py` runs 68 checks, all passing: connections in the 321-part netlist, tolerance corners, part ratings and 24 simulated cases at three corners. `test_distribution.py` adds 20 tests, most of which break the design on purpose to prove the checks notice.

![Fault simulation](faults.png)

| Case (simulated) | Result |
| --- | --- |
| 1.8 A held on one servo | That servo is off in 12 to 33 ms, then the whole rack |
| 0.1 Ω short | Off in about 1 ms |
| 12 V lost for 0.6 s, or STOP opened and closed | Stays off |
| 12 V drops out for 2 ms | Keeps running |
| Regulator fails to 12 V | Switch opens at once. Servo rail peaks near 7.1 V by hand calculation. All off |
| Hardest braking, 4.8 W for 0.1 s | Rail held at 6.6 V, rack keeps running |
| K1 welded, or its driver shorted | Servos still cannot start by themselves |
| **eFuses without the latch** | **Servos restart** when 12 V returns or a bus spike ends |

| Load (calculated) | Value | Limit |
| --- | ---: | ---: |
| Bank, five servos at the highest trip | 7.5 A | 13.5 A, typical curve at 25 °C |
| Bank, five starting at once | 12.4 A | 13.5 A, same curve |
| 12 V supply, ten at the highest trip | 9.0 A | 15 A |
| 12 V supply, ten starting at once | **14.9 A** | 15 A, almost no margin |
| Regulator heat at the highest trip / rated load | 5.1 / 1.7 W | needs a temperature test |
| eFuse heating at the highest trip | 7 °C | |

If starts coincide and the supply sags, the rack shuts off and waits for START.

## Known weak points

- The [switch datasheet](https://www.ti.com/lit/ds/symlink/tps25947.pdf) describes the separate power-good and fast-trip behaviours. Power-good observes the output voltage. A brief current fault can recover before that voltage falls. The shared OK circuit cannot conclusively detect or latch every trip. Verify fault timing, retained charge and retries on a dummy load before considering motors.

- **One failure can hide.** If OK sticks high, an overload stops only its own servo. If a braking clamp fails open, the servo rail can pass 7.4 V during braking and nothing bounds it. The alarm stops the rack but cannot absorb that energy. Test both before every session.
- **S1, K1 and the latch are not a safety-rated stop.** There is one OK line, one relay and one switch.
- **Fast reversals can exceed the fast trip**, because motor voltage adds to supply voltage. The simplified model predicts a stop. Do not assume that hardware avoids damage or stays off.
- **Assumed values:** regulator soft start and output capacitance, thermal trip time, ±20 % winding resistance, 26 AWG servo leads. The 4.8 W braking figure assumes the motor is never driven faster than 6 V would spin it.
- **Not modelled:** wiring inductance, events under 20 µs, clamp switching noise, regulator loop behaviour and data-line quality.
- **Not done:** board layout, enclosure, cooling, connector ratings, prices and stock. J0's rating and the 5264 fit need confirming. There is no independent SPICE run.

## Mechanical release

Switching off does not release a tendon: a geared servo may hold it. That job belongs to the [release coupler](../release/README.md), one per line. It is also unbuilt and unrated, and the [manual bar](../relief/README.md) is only a mechanical concept. It may require two hands and cannot serve as an emergency stop.

After it separates, a servo can run on into its end wall. If it then draws more than the trip current, the rack stops. **If a low PWM setting keeps the current under the trip, it can push there indefinitely.** Software limits and a person at STOP are still needed.

## Before the HOLD can lift

1. Independent review of both sheets, `netlist.csv` and the board layout.
2. Results 1 to 7 from the [bench list](../electrical/README.md#what-ten-servos-would-need), above all the current and voltage waveforms for start, stop and reversal.
3. Plug contacts, lead gauge and firmware settings recorded for each servo.
4. One channel on a test board with resistor loads and **no servo**: trip current and time, no restart after a power dip, clamp voltage, and OK line stuck.
5. One full bank on resistor loads for 30 minutes, with regulator, eFuse and R108 temperatures logged.
6. Every tendon release measured on its own line.
7. Only then servos, one at a time, bare shafts first.

**Off-the-shelf option:** there is no ready-made ten-channel unit in this design. Until the HOLD lifts, use one adjustable lab supply and the two-servo panel. All mains parts stay factory-made: use the Mean Well desktop supply unopened.

## Files

| File | Use |
| --- | --- |
| `design.json` | Every input number |
| `circuit.py` | Parts, wiring and static checks |
| `sim.py`, `draw.py` | Time simulation and drawings |
| [netlist.csv](netlist.csv), [bom.csv](bom.csv) | Net, part and pin list. Parts list, without stock check |
| [report.json](report.json) | All numbers and check results |

```sh
PY=python
$PY build.py            # rebuild, about 10 s
$PY build.py --check    # verify the files on disk
$PY -m pytest -q test_distribution.py
```

## Sources

- Channel switch: [TI TPS25947, rev. C](https://www.ti.com/lit/ds/symlink/tps25947.pdf), Tables 7-3 and 7-5, sections 7.3.5.2, 7.3.5.4 and 7.3.9
- Voltage detector: [TI TPS3700](https://www.ti.com/lit/ds/symlink/tps3700.pdf). 5 V rail: [TI TPS709](https://www.ti.com/lit/ds/symlink/tps709.pdf)
- Regulator: [Pololu 5673](https://www.pololu.com/product/5673). Supply and plug: [Mean Well GST220A](https://www.meanwell.com/Upload/PDF/GST220A/GST220A-SPEC.PDF)
- Relay: [Omron G2R](https://omronfs.omron.com/en_US/ecb/products/pdf/en-g2r.pdf). Transistors: [Diodes DMN3023L](https://www.diodes.com/assets/Datasheets/DMN3023L.pdf), [onsemi BSS84](https://www.onsemi.com/download/data-sheet/pdf/bss84-d.pdf)
- Servo: [Feetech STS3215-C001, A/1](https://files.seeedstudio.com/products/Feetech/108090023_STS3215-C001_Datasheet.pdf), pages 3, 4, 5 and 8
- Not checked against a data sheet here: SS14, SMBJ15A, BAT54C, Kycon KPJX-4S and the passives. S1 and the fuses are carried over from the electrical pack
