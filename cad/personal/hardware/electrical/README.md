# Desk hand power and wiring

Low-voltage power, wiring and first power-up for the ten hand servos. Design only: nothing here has been bought, built or powered.

| File | Use |
| --- | --- |
| [wiring_rack.svg](wiring_rack.svg) | **Main plan.** Ten Feetech STS3215-C001 at 6.0 V |
| [wiring_finger.svg](wiring_finger.svg) | Micro-servo option. Two SCS0009, index finger only |
| [BRINGUP.md](BRINGUP.md) | First power-up steps, register values, stop rules |
| [channels.csv](channels.csv) | Names, IDs, wire labels and a commissioning record per servo |
| [design.json](design.json) | Every input number |
| `electrical.py` | Builds the diagrams and checks everything. `report.json` holds the results |

```sh
PY=/Users/molin/AmazingHand/.venv/bin/python
$PY electrical.py           # rebuild after changing design.json
$PY electrical.py --check   # verify only
```

![Rack wiring](wiring_rack.svg)

## How it works

- **Supply.** A sealed 7.5 V desktop supply feeds one 6.0 V regulator. If the regulator fails short, the servos see at most 7.9 V. That is over their 7.4 V limit but far less harmful than a 12 V supply would be. The output of this model is not tied to mains earth.
- **Stop.** S1 cuts all servo power. It is an ordinary switch, not a safety-rated emergency stop. Mount it where you can reach it without passing the hand.
- **One fuse per servo.** Each servo has its own 2 A fuse, power wire and return wire. No servo current passes through another servo's plug. Pulling a fuse isolates one servo.
- **Return.** Every return wire runs unbroken to one bar. Nothing in the return is fused or switched.
- **Data.** The USB adapter carries data and ground only. Its V+ contact is left out and its power inputs stay empty.
- **Torque cap.** Write Max Torque = 250 (25 %) to every servo. That is about the servo's rated torque, and it keeps ten stalled servos within the supply's reach. Without the cap, ten stalls would need 20 A, and a full stall could pull a tendon with about 160 N.

## Numbers

<!-- numbers -->
| At 6.0 V | Rack, 10 × STS3215-C001 | Finger, 2 × SCS0009 |
| --- | --- | --- |
| Idle | 0.21 A | 0.01 A |
| All moving, no load | 1.3 A | 0.3 A |
| All at rated load | 5.0 A | 0.8 A |
| All stalled at Max Torque 250 (upper bound) | 5.5 A | 0.6 A |
| All stalled, no cap | 20 A | 2 A |
| Torque at the cap (estimate) | 4.1 kg·cm | 0.6 kg·cm |
| Tendon pull at the cap, 10 mm drum radius | 40 N | 6 N |
| Tendon pull at full stall | 162 N | 23 N |
| Voltage lost, fuse block to servo, at full stall | 0.54 V | 0.27 V |
| Lowest servo voltage at full stall | 5.23 V | 5.50 V |
| Tendon travel per position step, 10 mm drum radius | 0.015 mm | 0.051 mm |

The supply can feed about 6.2 A at 6 V in the worst case, so the bus limit is 6 A short term and 4.5 A sustained. The regulator keeps 0.50 V of spare headroom with the supply 5 % low. With S1 open and all servo plugs out, the bus falls below 1 V in about 0.9 s.
<!-- /numbers -->

Torque and current at the cap assume both scale with the setting. Measure them in step 5 of the bring-up.

If the supply is overloaded it shuts off and retries by itself. Servos then restart with torque off, according to the register table. If measured current stays above 4.5 A, use a 7.5 V supply rated 10 A and change F0 to 10 A, the limit used here for 16 AWG.

## Why STS3215-C001

It covers one turn in 4096 steps (0.088°) with a magnetic sensor, against 1024 steps over 300° (0.293°) and a wearing potentiometer rated 100,000 cycles on the SCS0009. It also reports current, which the SCS0009 does not. The cost is 55 g each instead of 13 g, which is fine in a desk rack but not on the arm.

- **Buy C001, not C018.** They look alike. C018 is the 12 V version. A 12 V supply would exceed the C001's 7.4 V limit.
- **Buy original Feetech parts** from Feetech or a named distributor, and check the label.
- Feetech's web page gives 19.5 kg·cm at 6 V. Both spec sheet editions give 16.5 kg·cm at 6 V and 19.5 at 7.4 V. This design uses the sheets.

## Do not mix

| Never | Why |
| --- | --- |
| Hand plug into the Talon arm, or the reverse | Same 5264-3P plug. The arm runs at 9 to 12.6 V, the hand servos stop at 7.4 V |
| STS3215 and SCS0009 on one bus | Address 48 is the torque limit on STS and the settings lock on SCS. Byte order is also reversed |
| Old repository demos on this hand | They use ID 1/2 for index and 3/4 for middle. Here ID 1 to 5 flex and 6 to 10 move sideways |

The SCS0009 finger can use the same panel and adapter only while every rack servo is unplugged. To run both at once, build a second panel with a second adapter.

## Parts

Prices and stock were not checked. "Finger" is enough for the SCS0009 option and all early checks.

| Ref | Part | Finger | Rack |
| --- | --- | ---: | ---: |
| Servo | Feetech SCS0009, 6 V | 2 | 0 |
| Servo | Feetech STS3215-C001, 7.4 V version, with 25T horn | 0 | 10 |
| Bench | Lab supply, 0 to 10 V, 3 A, with current limit and overvoltage cutoff. Borrow if possible | 1 | same one |
| PS1 | Mean Well GST60A07-P1J, 7.5 V 6 A, plus a mains cord for your country | 0 | 1 |
| J0 | XT30 pair, one half on the panel. A second plug half for the lab supply | 1 set | same one |
| F0 | Inline ATO blade holder rated 10 A or more, 7.5 A fuse | 1 | same one |
| S1 | NKK S1A toggle, 20 A at 30 V DC, or equal | 1 | same one |
| U1 | Pololu D42V110F6 (#5673), 6 V regulator | 1 | same one |
| F1 to F10 | 12-way ATO fuse block with return bar and cover, such as Blue Sea 5026 | 1 | same one |
| Fuses | 2 A ATO, 32 V | 2 + spares | 10 + spares |
| C1, LED | 1000 µF 16 V capacitor, LED, 470 Ω resistor | 1 each | same ones |
| J1 to J10 | Molex 22-03-5035 header on a small strip near the servos | 2 | 10 |
| A1 | Waveshare Bus Servo Adapter (A), 25514. Not the arm's adapter | 1 | same one |
| A1 lead | Molex 50-37-5033 housing, two 08-70-1040 contacts | 1 | same one |
| U2 | Adafruit 2107 USB isolator, 100 mA, or equal | 1 | same one |
| Wire | Stranded copper: 16 AWG red and black, 22 AWG red, black and blue | 1 m, 2 m | 2 m, 8 m |
| Tools | Multimeter, USB current meter, USB-C breakout, labels, ferrules or ring terminals | 1 set | same ones |

Already owned and useful: the M2 × 6 screws fit the regulator and adapter holes, and the arm kit's spare M3 screws can hold the panel. The arm's supply, adapter and leads are not part of this build.

## Building the panel

1. Mount everything on an insulating board. Cover the bars and all 6 V joints.
2. Cut the barrel plug off PS1's low-voltage lead and fit the XT30, with the socket (shrouded) half on the supply side. Find + with a meter first. This ends the supply's warranty. Leave the mains side alone.
3. Keep the 16 AWG run from J0 to U1 under 0.5 m, and U1 to the fuse block under 0.15 m.
4. Twist each P and N pair. Keep them under 0.6 m, and solder them straight to that servo's header pins.
5. Join all D wires on the strip and run one D wire to A1. Run one ground wire from the return bar to A1.
6. Fit C1 with its stripe to the return. Strain-relieve every lead that can move.
7. Label both ends of every wire as in [channels.csv](channels.csv). Tag each servo plug `HAND 6 V`.

Plug order on both servos is GND, V+, DATA. The adapter schematic counts the same pins the other way round. V+ is in the middle, so a reversed plug swaps ground and data. Check every contact with a meter.

## USB and backfeed

From the adapter schematic:

- USB alone powers the adapter's logic through a diode. Servo V+ comes only from the adapter's own power inputs, which stay empty here.
- With servo power off and USB in, a 10 kΩ pull-up can push up to 0.33 mA into the servo data pins. This is why the port stays closed until servo power is on.
- U2 stops servo return current from finding a path through the computer to the arm. A1 must draw less than its 100 mA.

## Assumptions and limits

- **Unmeasured:** servo lead gauge (26 AWG assumed), contact resistance, regulator efficiency at 7.5 V in (93 % assumed), data quality at 1 Mbps over 0.6 m stubs, and temperatures.
- **SCS0009 surge.** Its sheet lists a 0.6 Ω winding, which would allow about 10 A for an instant, yet a 1.0 A stall. One of those is probably wrong. The 2 A fuse would tolerate 10 A for about 80 ms.
- **Tendon force** uses an assumed 10 mm drum radius. Even at the cap, the rack servo can pull about 40 N, more than the 15 N in the simulation. Set the final cap from what the printed parts survive.
- **Register addresses** come from Waveshare's tables for the servo families. Read each value back before trusting it.
- Wire limits follow the US small-conductor fuse limit (10 A for 16 AWG) and Molex's contact ratings. This is not a certified design.
- The checker proves the drawn connections and the arithmetic. It cannot check the built panel.

## Sources

Read directly unless marked.

- STS3215-C001: [edition A/1, 2023](https://files.seeedstudio.com/products/Feetech/108090023_STS3215-C001_Datasheet.pdf), [edition A/0](https://www.feetechrc.com/Data/feetechrc/upload/file/20260622/6391772523943436695270694.pdf). A/1 raises idle current from 6 to 21 mA, which is used here. C018: [sheet](https://www.feetechrc.com/Data/feetechrc/upload/file/20260622/6391772519923113075854851.pdf)
- [SCS0009 sheet A/0](https://pages.switch-science.com/comparison/files/feetech/serial-scs/SCS0009_datasheet.pdf)
- Registers: [ST series](https://docs.waveshare.com/Memory_Map_Explanation/ST_Servo_Memory_Map_Explanation), [SC series](https://docs.waveshare.com/Memory_Map_Explanation/SC_Servo_Memory_Map_Explanation)
- Adapter: [manual](https://docs.waveshare.com/Bus_Servo_Adapter_A), [schematic](https://files.waveshare.com/wiki/Bus-Servo-Adapter-(A)/Bus%20Servo%20Adapter%20(A)-Sch.pdf), [independent load test](https://robonine.com/testing-waveshare-serial-bus-servo-driver-boards-under-load/)
- Arm servo: [Hiwonder HX-65HM](https://www.hiwonder.com/products/hx-65hm)
- Supply: [Mean Well GST60A](https://www.meanwellaustralia.com.au/sites/default/files/2024-12/MEAN%20WELL%20GST60A%20DATA%20SHEET.pdf). Regulator: [Pololu D42V110F6](https://www.pololu.com/product/5673)
- Fuses: [Littelfuse FKS](https://assets.rs-online.com/v1699472555/Datasheets/f24505588d0e19707e4a6c8b56c60a45.pdf). Contacts: [Molex 5264](https://www.farnell.com/datasheets/2697150.pdf). Switch: [NKK S series](https://www.nkkswitches.com/pdf/stoggleslowcap.pdf). Isolator: [Adafruit 2107](https://www.adafruit.com/product/2107)
- Seen only as search summaries, so confirm before ordering: [Blue Sea 5026](https://www.bluesea.com/products/5026) (30 A per circuit, 100 A per block), [Molex 22-03-5035](https://www.molex.com/en-us/products/part-detail/22035035) (3 A), [XT30U](https://www.rotorama.com/assets/docs/b44c1efac18d74bc06d6cbcc02bbcd47/45426-1/manual-xt30u-en.pdf) (15 to 20 A), [US wire fuse limits](https://www.ecmag.com/section/codes-standards/sizing-conductors-part-xxi)
