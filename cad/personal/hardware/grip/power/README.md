# Power and wiring for the ten-motor hand

**Workable on paper with two $7.99 regulators, a $10.20 ESP32 and no custom circuit board. The parts come to $93.57–111.20, about $15–20 over the earlier $78.56–91.56.** That puts the hand at $203.86–239.49 with its own 12 V brick, or $184.46–220.09 with a suitable spare. Nothing here has been bought, built, measured or powered.

![Wiring](wiring.svg)

[Pin map](pins.csv) · [Wire list](wires.csv) · [Parts and prices](bom.csv) · [Inputs](design.json) · [All results](report.json)

## Decisions

| Choice | Why |
|---|---|
| Two regulators, five motors each | Holding everything needs an estimated 4.7 A at 5.5 V. One 6 A unit is exceeded when a single large motor starts on top of that (6.3 A). With two, each bank holds at 2.3 A and reaches 3.9 A during a start. |
| Keep the 12 V, 5 A brick | Full hold takes 31 W of its 60 W. Two motors starting takes 52 W. |
| Blade fuses, not self-resetting ones | Self-resetting parts save about $5, but their resistance drops a starting large motor to about 4.2 V. The motors need 4.8 V. |
| Relay with START and STOP buttons | Replaces the $13.99 hold-to-run toggle. After a power cut, STOP or controller reset, the motors stay off until START is pressed. |
| Plug J0 is the physical disconnect | Pull it before touching the mechanism or wiring. Keep it and STOP within reach, away from the hand. |
| Temperature sensors optional | Leave them out at first. See below. |

STOP and the plug remove motor power. **They do not slacken the lines, and a held bottle may drop.** Use the rack's slack position to unload the lines. This is not a safety-rated stop.

## Pin map

| Signal | GPIO | Plug | Bank, fuse |
|---|---:|---|---|
| index_flex | 32 | P5 | A, F1 3 A |
| middle_flex | 33 | P6 | B, F4 3 A |
| ring_flex | 25 | P7 | A, F2 3 A |
| little_flex | 26 | P8 | B, F5 3 A |
| thumb_flex | 27 | P4 | A, F3 2 A |
| index_side | 23 | P2 | A, F3 |
| middle_side | 22 | P3 | B, F6 2 A |
| ring_side | 21 | P9 | A, F3 |
| little_side | 19 | P10 | B, F6 |
| thumb_side | 18 | P1 | B, F6 |
| RUN_PERMIT, output | 16 | | Low opens the motor relay |
| Bank voltage A and B, inputs | 34, 35 | | 33k over 10k |
| Two optional thermistors | 36, 39 | | |

Plug numbers match the rack lanes. All eleven outputs float at reset, so the 10k resistors hold them low. No boot, flash or USB pin is used. GPIO 4, 13, 14 and 17 are spare. Program 50 Hz at 14 bits (1.2 µs steps). USB powers the ESP32. Leave its 5V pin empty.

## Load estimate

| | MG996R, 9.6 N on 14 mm | MG90S, 8 N on 5 mm |
|---|---:|---:|
| Share of stall torque | 14 % | 21 % |
| Holding current, including a 2× allowance | 0.63 A | 0.37 A |
| Stall current used, at 5.3 V | 2.2 A | 0.84 A |
| Lowest voltage while starting | 4.82 V | 5.09 V |

Holding current is scaled from torque and then doubled. **It is not a measurement.** Published MG996R stall currents range from 1.4 to 2.5 A, so the higher figure is used. Regulator tolerance (3 %), efficiency (85 %), contact resistance and servo lead gauges are assumptions too. The 4.82 V result has almost no margin.

## What this does not cover

- **Starting more than two motors at once.** Two large and two small starting during a full hold need 5.1 A from the 5 A brick. All four large need 6.4 A. The brick may then shut off and retry. Close the fingers two at a time, one per bank.
- **A stalled motor.** A large one draws about 2.2 A, so no 2 or 3 A fuse will clear it. The fuses protect wires. Limit time under load in software and rely on the mechanical break links for force.
- **All five motors of one bank stalled.** That needs 7.0 A from a 6 A regulator.
- **A regulator failing short.** That puts 12 V on five motors. The controller can detect it and open the relay, but maybe not in time to save them.
- **Break-link window.** At 9.6 N, the 1.25× minimum is exactly the 12 N ceiling, so there is no tolerance left if the ceiling applies to the drum line. At 8 N the window is 10–12 N.
- **Budget.** Only the version with a spare brick can land under $200. A small NC stop button, such as the E-Switch PS1024B at roughly $1, would save about $8. The large button is easier to hit in a hurry.

## Software rules

1. At boot keep RUN_PERMIT and all ten outputs low. Both banks must read near zero. If not, the relay may be welded, so refuse to run.
2. On an explicit arm command raise RUN_PERMIT. If a bank comes up within 1 s, START is stuck. Drop the permit.
3. After START, wait until both banks stay between 4.6 and 6.0 V for 0.5 s. Enable one motor at a time, **hand empty and lines slack**. A PWM servo jumps to its first command at full speed and does not report where it is.
4. If either bank leaves 4.6–6.0 V for 20 ms, or the computer goes quiet for 0.5 s, drop RUN_PERMIT and stop all pulses. Require a new arm command.
5. Move at most two motors at once. Limit a loaded hold to 30 s, then rest 90 s until temperatures have been measured.

The 20 ms, 0.5 s, 1 s and 90 s values are starting points to test.

## Build notes

- Use a plain perfboard. Solder 18 AWG copper along the 12 V, bank and GND buses. The board's own pads are not a current path.
- Cut each regulator output lead to 120 mm and solder it. Its servo plug is not meant for 6 A. **Never join the two bank outputs.**
- Run the ten drops to three-pin plugs at the lanes, with a loop for the rack's 40 mm slack travel. Published MG90S leads can be only 175 mm. Mark polarity on both halves, since these plugs can go in backwards.
- Check the lead gauge. The 3 A fuses assume 26 AWG or thicker on the MG996R, and the 2 A fuses assume 28 AWG or thicker on the MG90S. Fit smaller fuses if the leads are thinner.
- Confirm that the brick's plug is centre positive and its output is isolated from mains earth.

**Needed from the rack:** space for a covered board about 120 × 80 × 35 mm centred near x = 0, y = −170 mm. The present 400 × 440 mm base ends at y = −125, so extend it or move the board to one side and rerun the wire lengths.

## Temperature monitoring

The estimate is about 1 W of heat in each motor during a hold and under 5 °C average rise in 30 s, but the winding can run hotter than the case. For first tests use a borrowed thermometer and stop at 55 °C case temperature, the top of the published range. Add two $0.95 thermistors, on middle_flex and thumb_flex, before allowing longer or repeated holds. If money is left for one sensor, a [current monitor](https://www.adafruit.com/product/6340) ($9.95) on the 12 V feed tells you more, because it can show a stalled motor. It is not in the design or total.

## Before all ten motors

Stop at the first failure. Leave the horns off until step 4.

1. With no regulators connected, check polarity and every branch with a meter. Prove START, STOP, plug pull, USB pull and a controller reset with only the relay powered.
2. Add the regulators. Load each one with a resistor to 2.5 A and 4 A. Record voltage, ripple and temperature.
3. Briefly interrupt mains power and check that nothing restarts.
4. Test one MG996R and one MG90S. Measure 3.3 V signal acceptance, start current, and holding current at 9.6 N and 8 N. If holding exceeds 0.63 or 0.37 A, update `design.json` before buying the rest.
5. Repeat with one full bank, then both. Watch voltage with an oscilloscope while motors start and reverse.

If 3.3 V signals are unreliable, add a 74AHCT buffer powered from the motor bank.

## Reproduce

```sh
python power.py --check
python -m pytest -q test_power.py
```

`power.py` rebuilds the tables and drawing from `design.json` and `bom.csv`. The 25 checks cover pins, wiring, relay logic and arithmetic. Unmet limits are reported separately, so a pass does not hide them.

## Sources

- **Supply:** [Mean Well GST60A](https://www.meanwell.com/Upload/PDF/GST60A/GST60A-SPEC.PDF) (12 V ±3 %, 5 A, retries after overload, output not tied to earth). [Tempest regulator](https://innov8tivedesigns.com/tempest-switching-bec-2-8s-6a.html) (5.5 V, 6 A, burst 8 A. The page gives both 2 s and 10 s for the burst, so 2 s is used).
- **MG996R:** [Waveshare](https://www.waveshare.com/product/robotics/motors-servos/servos/mg996r-servo.htm), [TowerPro](https://towerpro.com.tw/product/mg996r/) (1.4 A stall), [TowerPro sheet, Cornell copy](https://people.ece.cornell.edu/land/courses/ece4760/FinalProjects/f2017/kmv48_rp625/kmv48_rp625/kmv48_rp625/MG996RTowerPro.pdf) (2.5 A at 6 V, 0–55 °C).
- **MG90S:** [Waveshare](https://www.waveshare.com/mg90s-servo.htm), [AZ-Delivery sheet](https://cdn.shopify.com/s/files/1/1509/1638/files/MG90S_Micro_Servo_Datenblatt_AZ-Delivery_Vertriebs_GmbH.pdf) (0.7 A stall, 175 mm lead). The 0.95 A used here is the upper end of a [860 mA ±10 % sheet](https://www.tinytronics.nl/product_files/000263_Data_Sheet_of_MG90S_Analog_Servo_Motor.pdf), seen only in a search extract.
- **Controller:** [board pin list](https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32/esp32-devkitc/user_guide.html), [ESP32 datasheet](https://www.espressif.com/sites/default/files/documentation/esp32_datasheet_en.pdf) (reset states, appendix A), [GPIO limits](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/peripherals/gpio.html), [PWM channels](https://docs.espressif.com/projects/arduino-esp32/en/latest/api/ledc.html).
- **Protection:** [Omron G2R](https://omronfs.omron.com/en_US/ecb/products/pdf/en-g2r.pdf) (16 A at 30 V DC, 275 Ω coil). [Tensility jack](https://tensility.s3.amazonaws.com/uploads/pdffiles/54-00151.pdf) (7.5 A). [Littelfuse RXEF](https://static.rapidonline.com/pdf/64686_v1.pdf) for the rejected self-resetting option. [Littelfuse MINI fuses](https://docs.rs-online.com/fc43/0900766b8002e90e.pdf) (opening times and resistance).
- **Prices:** retail snapshots on 29 December 2026, before tax and shipping. [bom.csv](bom.csv) marks allowances and unconfirmed listings.
