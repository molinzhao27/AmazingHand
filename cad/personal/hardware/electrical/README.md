# Desk hand power and wiring

**Keep the mechanical prototype unpowered.** This is the early bench and fault-sizing work. The 3.32 kΩ channel example and smaller radii below predate the current [ten-channel reference](../distribution/README.md) and [7.9 and 3.25 mm drums](../layout/README.md). Do not mix component choices from the two circuits or treat current as tendon force. See the [C001 manufacturer sheet](https://files.seeedstudio.com/products/Feetech/108090023_STS3215-C001_Datasheet.pdf) for the proposed drive.

Low-voltage power, wiring and first power-up for the hand servos. **Design only: nothing here has been bought, built or powered.**

| Stage | What it is | Status |
| --- | --- | --- |
| A, B, C | [Bench panel](wiring_bench.svg): lab supply, one STS3215-C001, then two on the index trial | Can be built after a wiring review |
| Ten servos | [Rack architecture](wiring_rack.svg) | **Not a build drawing.** Needs its own circuit board, mechanical force limiter and the bench results below |

| File | Use |
| --- | --- |
| [BRINGUP.md](BRINGUP.md) | Power-up steps, register values, stop rules |
| [channels.csv](channels.csv) | Names, IDs, wire labels and a check record per servo |
| [design.json](design.json) | Every input number |
| `electrical.py` | Draws the diagrams and checks everything. Results go to `report.json` |

```sh
python electrical.py           # rebuild after changing design.json
python electrical.py --check   # verify only
```

## Two rules behind this design

**1. A torque setting is not a current or force limit.** Feetech draws servo "torque" as output duty, and the register map defines load as the motor's PWM duty. Feetech's FAQ does suggest scaling stall torque by the setting, but only as a rough gripper rule with no tolerance. Actual current also depends on speed, reversal, temperature and firmware. So Max Torque is used only to make early motion gentle. It appears in no current, fuse or force figure here.

**2. A supply current limit is not a force limit either.** The motor driver trades voltage for current.
<!-- force -->
With an ideal motor driver, a servo held still on a 1 A supply trip could still reach about 76 % of stall torque. At the rack's highest channel trip it is about 83 %.
<!-- /force -->
Assume any powered servo can pull with its full stall force. Finger and tendon force need a mechanical limiter, such as a slip clutch or a weak link, plus a hand release. Both functions need independent bench verification before use.

## Bench panel

![Bench wiring](wiring_bench.svg)

- **Supply.** An adjustable lab supply set to 6.0 V feeds the servos directly. There is no regulator, so there is no dropout and nothing that can fail short to a higher voltage. Its voltage cutoff is 6.8 V. The servo maximum is 7.4 V.
- **Current trip.** Use the supply mode that switches off and stays off (often called OCP). A mode that holds the limit lets the voltage sag, and the servo may reset or restart over and over.
- **Stop.** S1 cuts servo power. It is an ordinary switch, not a safety-rated emergency stop. Mount it where you can reach it without passing the hand.
- **Fuses.** 1 A per servo and 3 A for the panel. On the bench the supply trips first, so the fuses only matter if someone connects a stronger source. A fuse will not stop a stalled servo quickly: at 135 % load it may hold for 30 minutes.
- **Return.** Every return wire runs unbroken to one bar.
- **Data.** The USB adapter carries data and ground only. Its V+ contact is left out and its power inputs stay empty.

<!-- bench -->
| Two servos at 6.0 V, from the data sheets | STS3215-C001 | SCS0009 |
| --- | ---: | ---: |
| Idle | 0.04 A | 0.01 A |
| Moving, no load | 0.26 A | 0.30 A |
| At rated load | 1.0 A | 0.8 A |
| Both stalled, +10 % | 4.4 A | 2.2 A |
| Stall pull, +10 %, 6.5 mm core radius | 274 N | 38 N |
| Stall pull, +10 %, 3 mm core radius | 593 N | 83 N |

At the 1.5 A trip a servo still sees about 5.4 V. After switch-off the bleed resistor brings the bus under 0.5 V in about 0.3 s. The panel alone draws about 36 mA.
<!-- /bench -->

Stall figures are here to size risk. **Never stall a servo to test them.**

**Bench limits:** two servos at most, someone at S1 the whole time, nobody's fingers in the mechanism, and no other power source on J0.

### Parts

Prices and stock were not checked.

| Ref | Part | Quantity |
| --- | --- | ---: |
| Servo | Feetech STS3215-C001, 7.4 V version, with the splined 25T horn. Buy one first | 1, then 2 |
| Supply | Lab supply, 0 to 10 V, 2 A or more, floating output, with voltage cutoff and a current trip that stays off. Borrow if possible | 1 |
| J0 | XT30 pair, labelled `BENCH 6.0 V ONLY` | 1 |
| S1 | NKK S1A toggle (20 A at 30 V DC) or equal | 1 |
| F0, F1, F6 | 32 V blade fuse holders with 3 A, 1 A and 1 A fuses | 3 + spares |
| C1, R1, LED | 470 µF 16 V, 220 Ω 0.5 W, LED with 470 Ω | 1 each |
| J1, J6 | 3-pin header that fits Molex 5264, such as 22-03-5035 (confirm before ordering) | 2 |
| A1 | Waveshare Bus Servo Adapter (A), 25514. Not the arm's adapter | 1 |
| U2 | Adafruit 2107 USB isolator | 1 |
| Wire | Stranded copper: 18 AWG feed and return, 22 AWG for channels and data | 2 m each |
| Tools | Multimeter, USB-C breakout, USB current meter, labels. An oscilloscope is needed before any rack design | 1 set |

Mount everything on an insulating board, cover the 6 V joints, strain-relieve moving leads and label both ends of each wire as in [channels.csv](channels.csv).

## Check the servo before powering it

| Item | What the sources say | What to do |
| --- | --- | --- |
| Version | The photo in Feetech's sheet shows a label reading only "STS3215". The C001, C044 and C046 (7.4 V) and C018 (12 V) share the 25T, 5.9 mm spline and the plug | Match the order record and voltage. If the version is not certain, do not power it. The numbers here fit C001 only |
| Plug numbering | One section of Feetech's sheet has pin 1 = ground, another has pin 1 = data. Waveshare uses pin 1 = data | Ignore pin numbers. V+ is the middle contact. Prove ground and data with a meter |
| Voltage | The connection drawing in the same sheet says "DC6-9V" | Ignore it. The rated maximum is 7.4 V |
| Built-in voltage trip | Above 7.4 V in edition A/0, above 8 V in A/1 | Do not rely on it |
| Built-in current trip | Feetech: 2 A for 2 s. Register map default: about 3.3 A | Read it back. At 6 V a stall is about 2 A, so it may never act |
| Horn | Two discs ship with it. Only one has the 25T spline. The other has a plain 6.05 mm hole | Pull tendons only from the splined one |

**After a fault the servo may start again by itself.** Feetech says the voltage trip clears when voltage returns, and that the next position command clears the overload and current trips. Control software must stop sending positions on any fault, and must not retry.

## Do not mix

- **Hand and Talon arm.** Same plug, higher voltage. Tag every hand plug `HAND 6 V`.
- **STS3215 and SCS0009 on one bus.** Address 48 is the torque limit on STS and the settings lock on SCS. The overload settings sit at 34 to 36 on STS and 37 to 39 on SCS. Byte order is reversed.
- **Older demos in this repository.** They use ID 1 and 2 for the index finger. Here ID 1 to 5 flex and 6 to 10 move sideways.

**SCS0009 is a second choice only.** Two can use the same bench panel once every STS3215 is unplugged, with a 1.0 A trip. Its sheet lists a 0.6 Ω winding but a 1.0 A stall, which do not agree, so expect short current spikes.

## USB and backfeed

- USB alone powers the adapter's logic, not servo V+.
- With servo power off and USB in, the adapter can feed the servo through its data pin: about 0.3 mA at rest, and more in short pulses while sending. That can keep a servo half awake, so a power cycle may not reset it. For this reason **USB goes in last and comes out first**.
- U2 keeps servo return current out of the computer. It is not a safety barrier, and A1 must draw less than its 100 mA.

## What ten servos would need

![Rack architecture](wiring_rack.svg)

The bench panel does not scale up. Ten servos need a separate, engineered power unit:

- **Hardware trip per servo.** A TI TPS259474L switch on each channel latches off on overcurrent and disconnects if the bus goes too high or too low. The power budget is the sum of these ten trips, not a sum of register settings.
- **Two 6 V banks** of five servos, each with its own regulator and fuse, from a 12 V supply.
- **No self-restart.** The supply retries by itself after an overload, and a collapsed bus clears the latched trips. K1 therefore drops out on any power loss or channel fault and waits for a START press.
- **Earth.** This 12 V supply ties its negative output to mains earth. An earthed computer would then share servo return current, so U2 is required.

<!-- rack -->
| Check | Worst case | Part rating |
| --- | --- | --- |
| Ten servos at rated load | 5.0 A at 6 V | |
| Ten stalled with no trips, +10 % | 22 A at 6 V | why trips are needed |
| One channel trip, 3.32 kΩ | 0.85 to 1.15 A | servo rated 0.5 A |
| Short burst let through | 2 × trip for 11 to 32 ms | set by 22 nF |
| Bank, five channels at trip | 5.8 A | 13.5 A continuous, typical |
| Bank, five in a burst together | 11.6 A | 13.5 A continuous, typical |
| Supply, ten channels at trip | 6.9 A, 79 W | 15 A, 180 W |
| Supply, ten in a burst together | 13.9 A, 159 W | 15 A, 180 W |
| Channel off, voltage too high | 6.6 to 7.0 V | servo maximum 7.4 V |
| Channel off, voltage too low | 4.8 to 5.2 V | servo firmware trips at 4 V |
| Regulator failed short | up to 16.2 V in | channel switch rated 23 V |
<!-- /rack -->

**Not settled, and enough to stop a build:**

- A hard start or reversal can reach 2.4 A or more in the motor. The switch opens at once above roughly twice its trip, which may be as low as 1.7 A. Slower motion or a higher trip may be needed. A higher trip means recalculating the whole budget and probably a third bank.
- The switch blocks reverse current, so braking energy stays at the servo and can raise its voltage.
- The regulator maker plots maximum current at 5 V and 8.4 V, not 6 V. The lower 8.4 V curve is used here. It is typical, at room temperature, in still air.
- The 2 A channel fuses need servo leads of 26 AWG or thicker, which is not yet known.
- K1, its fault logic, wire sizes ahead of the channel fuses, the circuit board, cooling and enclosure are not designed. S1 and K1 are not a safety-rated stop.
- Signal quality with ten servos on one data line is unknown. The adapter's pull-up is a weak 10 kΩ.

**Bench results needed first:** (1) current waveform of one servo starting, stopping and reversing at the intended speeds, by oscilloscope; (2) highest voltage at the servo while it stops and reverses; (3) current while lifting known weights; (4) failed messages in 10,000 reads; (5) temperature after 30 minutes of normal motion; (6) register values read from the real servos; (7) a working mechanical force limiter and tendon release.

## Assumptions and limits

- **Not measured:** servo lead gauge (26 AWG assumed for voltage loss), contact resistance, and all waveforms and temperatures.
- **Register addresses** come from Waveshare's table for its ST servos, not from a Feetech C001 document. Some boards have no current sensing at all. Read everything back.
- The [rack](../desk/README.md) has 6.5 and 3 mm core radii. The centre of a 0.5 mm line sits at 6.75 and 3.25 mm. The hazard calculation uses the smaller core radii as conservative lower bounds. The SCS0009 column compares torque on the same radii. Its alternate cell has a different spool.
- The checker proves the drawn connections and the arithmetic. This is not a certified design.

## Sources

- STS3215-C001 sheet: [edition A/1](https://files.seeedstudio.com/products/Feetech/108090023_STS3215-C001_Datasheet.pdf), [edition A/0](https://www.feetechrc.com/Data/feetechrc/upload/file/20260622/6391772523943436695270694.pdf). Other versions: [C018](https://www.feetechrc.com/Data/feetechrc/upload/file/20260622/6391772519923113075854851.pdf), [C044](https://akizukidenshi.com/goodsaffix/ST-3215-C044%20SEPC.pdf), [C046](https://akizukidenshi.com/goodsaffix/ST-3215-C046%20SEPC.pdf)
- [SCS0009 sheet](https://pages.switch-science.com/comparison/files/feetech/serial-scs/SCS0009_datasheet.pdf)
- Torque as duty, and the scaling rule: [Feetech Quick Start and FAQ](https://evelta.com/content/datasheets/Feetech-Quick-Start-tutorial.pdf)
- Registers (Waveshare): [ST series](https://docs.waveshare.com/Memory_Map_Explanation/ST_Servo_Memory_Map_Explanation), [SC series](https://docs.waveshare.com/Memory_Map_Explanation/SC_Servo_Memory_Map_Explanation)
- Adapter: [manual](https://docs.waveshare.com/Bus_Servo_Adapter_A), [schematic](https://files.waveshare.com/wiki/Bus-Servo-Adapter-(A)/Bus%20Servo%20Adapter%20(A)-Sch.pdf). Isolator: [Adafruit 2107](https://www.adafruit.com/product/2107)
- Rack parts: [Mean Well GST220A](https://www.meanwell.com/Upload/PDF/GST220A/GST220A-SPEC.PDF), [Pololu D42V110F6](https://www.pololu.com/product/5673), [TI TPS25947](https://www.ti.com/lit/ds/symlink/tps25947.pdf)
- Plug and wire limits: [Molex Mini-SPOX specification](https://static.chipdip.ru/lib/005/DOC030005159.pdf) (distributor copy), [5264 housing](https://www.farnell.com/datasheets/2697150.pdf). Fuses: [Littelfuse FKS](https://assets.rs-online.com/v1699472555/Datasheets/f24505588d0e19707e4a6c8b56c60a45.pdf). Switch: [NKK S series](https://www.nkkswitches.com/pdf/stoggleslowcap.pdf)
