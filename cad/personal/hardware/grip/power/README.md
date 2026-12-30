# Power and wiring for the ten-motor hand

The [current order](../order/README.md) uses the **G2RL-1A-E DC12** relay. Use its [wiring](../power_value/installed/wiring.svg), [layout](../power_value/installed/layout.svg), [leads](../power_value/installed/leads.csv) and [report](../power_value/installed/report.json). The drawings and currents in this folder refer to the G2R alternative. The two footprints differ. Commissioning checks below still apply.

**It fits the current rack and bench on paper, with one wire kit and no custom circuit board. The parts come to $106.57–138.68, including the mains cord and USB cable.** That puts the core hand at $237.73–293.22, against $250.32–304.25 in the [economy list](../economy/README.md). Before tax and shipping. Nothing here has been bought, built, measured or powered.

![Lead routes and board layout](layout.svg)

![Wiring](wiring.svg)

[Leads and tails](leads.csv) · [Extra holes](drill.csv) · [Wire list](wires.csv) · [Pin map](pins.csv) · [Parts and prices](bom.csv) · [Inputs](design.json) · [All results](report.json)

## Decisions

| Choice | Why |
|---|---|
| Two regulators, five motors each | Each bank holds at an estimated 2.7 A and reaches 4.3 A when one large motor starts. A single 6 A unit would need 7.0 A. |
| Servos plug into the board edge | The old separate drops to each lane are gone. That removes two plug contacts from every circuit. |
| Tails only where a lead is short | Three wires soldered to the board, with a cut three-pin header at the far end. The servo's own plug fits it. |
| One 22 AWG wire kit | Heavy links use three strands side by side, which is more copper than one 18 AWG wire. No 18 AWG pack is needed. |
| Mean Well 12 V, 5 A brick, ready-made cord | Sealed, so no mains wiring. The cheaper surplus brick publishes no tolerance or overload behaviour. |
| Blade fuses, not self-resetting ones | The resistance of self-resetting parts drops a starting large motor to about 4.2 V. The motors need 4.8 V. |
| Relay with START and STOP | After a power cut, STOP or controller reset, the motors stay off until START is pressed. |

STOP and the J0 plug remove motor power. **They do not slacken the lines, and a held bottle may drop.** Use the rack's slack position to unload the lines. This is not a safety-rated stop.

## Lead lengths

Measured along the real route: out past the cradle, to the rack's own tie holes in the sled, through a loop, then to the header. The loop covers the 40 mm slide plus 30 mm spare.

| Lane | Needed, mm | Tail, mm |
|---:|---:|---:|
| 1 | 363 | 190 |
| 2 | 316 | 180 |
| 3 | 269 | 170 |
| 4 | 222 | 160 |
| 5 | 229 | none |
| 6 | 267 | none |
| 7 | 310 | 190 |
| 8 | 263 | none |
| 9 | 236 | 170 |
| 10 | 261 | 160 |

- The tails assume **175 mm** leads on the MG90S and **300 mm** on the MG996R. Sellers list 175–250 mm for the MG90S, and TowerPro lists 320 mm for the MG996R. **Measure yours from the case before cutting**, then use the matching column in [leads.csv](leads.csv). With 320 mm, lane 7 needs no tail.
- These replace the rack's estimate of tails up to 70 mm. That one left out the tie holes and the run along the board.
- Each tail is long enough to put its joint on the sled, 15 mm or more past the tie. No joint sits in the moving loop.

## Pin map

Unchanged, so the [controller](../control/README.md) needs no edit.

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

Plug numbers match the rack lanes. All eleven outputs float at reset, so the 10k resistors hold them low. USB powers the ESP32. Leave its 5V pin empty.

## Load estimate

| | MG996R, 9.6 N on 14 mm | MG90S, 8 N on 6.75 mm |
|---|---:|---:|
| Share of stall torque | 14 % | 28 % |
| Holding current, including a 2× allowance | 0.63 A | 0.49 A |
| Stall current used, at 5.3 V | 2.2 A | 0.84 A |
| Lowest voltage while starting | 4.87 V | 5.07 V |

The large motors now keep 0.07 V above their 4.8 V minimum, up from 0.02 V. All of the gain comes from the shorter wiring. The regulator setting is untouched.

| Brick current, worst case, 5 A rated | |
|---|---:|
| All ten holding | 3.2 A |
| Holding, one large motor starting | 4.2 A |
| Holding, two large motors starting | **5.2 A, too much** |

The earlier 4.95 A for two starts ignored losses in the 12 V wiring. **During a full hold, start one large motor at a time.** The [controller](../control) now reserves both banks for each move and its dwell. Stall current and spontaneous position corrections can still coincide.

## Must be measured on the real parts

Holding current is scaled from torque and then doubled. It is **not a measurement**. Regulator tolerance (3 %), its efficiency (85 %), contact resistance and servo lead gauges are assumptions too. Stop if a reading misses its limit.

| Reading | Limit |
|---|---|
| MG996R current while starting | at most 2.3 A |
| Regulator output with the bank loaded and a large motor starting | at least 5.27 V |
| MG90S holding current, average of the three on one fuse | at most 0.50 A |
| One mated servo plug contact | at most 37 mΩ |
| Lead gauge | 26 AWG or thicker on the MG996R, 28 AWG on the MG90S. Otherwise fit smaller fuses |
| 3.3 V signal | 3.15 V reaches the servo. No maker publishes what these servos need, so test it at the highest bank voltage |
| Bank voltage as read by the ESP32 | Up to 0.26 V off. Compare with a meter |

There is **no position, force or current feedback**. The controller sees only the two bank voltages.

## What this does not cover

- **Two large motors starting during a full hold.** See above. All four need 7.3 A. The brick may shut off and retry.
- **A stalled motor.** A large one draws about 2.2 A, so no 2 or 3 A fuse will clear it. The fuses protect wires. Limit time under load in software and rely on the mechanical break links for force.
- **All five motors of one bank stalled.** That needs 7.0 A from a 6 A regulator.
- **A regulator failing short.** That puts 12 V on five motors. The controller can detect it and open the relay, but maybe not in time to save them.
- **Break-link window.** At 9.6 N, the 1.25× minimum is exactly the 12 N ceiling, so there is no tolerance left if the ceiling applies to the drum line. At 8 N the window is 10–12 N.

## Software rules

1. At boot keep RUN_PERMIT and all ten outputs low. Both banks must read near zero. If not, the relay may be welded, so refuse to run.
2. On an explicit arm command raise RUN_PERMIT. If a bank comes up within 1 s, START is stuck. Drop the permit.
3. After START, wait until both banks stay between 4.6 and 6.0 V for 0.5 s. Enable one motor at a time, **hand empty and lines slack**. A PWM servo jumps to its first command at full speed and does not report where it is.
4. If either bank leaves 4.6–6.0 V for 20 ms, or the computer goes quiet for 0.5 s, drop RUN_PERMIT and stop all pulses. Require a new arm command.
5. Issue one move at a time, even when the hand is at rest. Limit a loaded hold to 30 s, then rest 90 s until temperatures have been measured.

The 20 ms, 0.5 s, 1 s and 90 s values are starting points to test.

## Build notes

**Board**
- Plain 120 × 80 mm perfboard, laid out as in the drawing. The board's own pads are not a current path, so solder every heavy link in wire.
- Bank A bus red and bank B bus brown, three 22 AWG strands each. **Never join them.** The two return buses are the 20 AWG ends cut from the regulator outputs, doubled.
- Cut each regulator output lead to 120 mm and solder it. Its servo plug is not meant for 6 A. Tie both regulators down.
- Lay out the real fuse holders and capacitors before soldering. I could not confirm the holder's size, so the drawing reserves 18 × 8 × 25 mm each.
- Tallest part is 33.1 mm above the base. The rack reserves 35 mm.

**Mounting**
- Print the [control panel](stl/control_panel.stl) and four [spacers](stl/board_spacer.stl) in PETG, without supports. The panel holds STOP, START and J0, 45 mm or more from the board.
- Drill the 16 extra base holes in [drill.csv](drill.csv). They miss every rack and bench hole and every wood block.
- The board uses the four M3×16 left in the kit. The panel uses four 4×30 wood screws from below. Fit it after the bench is assembled.
- Put both bench clamps on the left. The panel is on the right.
- Keep about 50 mm free behind the panel for pulling the J0 plug.
- STOP's depth and START's panel limit are unconfirmed. Check both parts against the panel.

**Strain relief**
- Tie leads 1–6 at the left pair of sled holes and 7–10 at the right pair. Tie them again at the matching base holes, in front of the board.
- Set the loops with the sled fully forward, then slide it 40 mm both ways and check that nothing pulls or catches the red pin.
- Tie the switch harness and the USB cable at their own holes, so a tug never reaches the board.
- Slide heat shrink over each tail joint, and mark polarity on both halves. These plugs can go in backwards.

**Brick:** confirm that its plug is centre positive and its output is isolated from mains earth.

## Temperature monitoring

The estimate is 1.0 W of heat in a large motor and 1.5 W in a small one during a hold. A small motor would warm about 7 °C on average in 30 s, but the winding can run hotter than the case. For first tests use a borrowed thermometer and stop at 55 °C case temperature, the top of the published range. Add two $0.95 thermistors, on middle_flex and thumb_flex, before allowing longer or repeated holds. If money is left for one sensor, a [current monitor](https://www.adafruit.com/product/6340) ($9.95) on the 12 V feed tells you more, because it can show a stalled motor. It is not in the design or total.

## Before all ten motors

Stop at the first failure. Leave the horns off until step 4.

1. With no regulators connected, check polarity and every branch with a meter. Prove START, STOP, plug pull, USB pull and a controller reset with only the relay powered.
2. Add the regulators. Load each one with a resistor to 2.5 A and 4 A. Record voltage, ripple and temperature.
3. Briefly interrupt mains power and check that nothing restarts.
4. Test one MG996R and one MG90S. Measure 3.3 V signal acceptance, start current, and holding current at 9.6 N and 8 N. If holding exceeds 0.63 or 0.49 A, update `design.json` before buying the rest.
5. Repeat with one full bank, then both. Watch voltage with an oscilloscope while motors start and reverse.

If 3.3 V signals are unreliable, add a 74AHCT buffer powered from the motor bank.

## Reproduce

```sh
python power.py --check
python -m pytest -q test_power.py
python panel.py      # printed parts, needs cadquery
```

`power.py` rebuilds the tables and both drawings from `design.json`, `bom.csv`, the rack and the bench. [layout.py](layout.py) holds the routes and fit checks. The 37 checks cover pins, wiring, relay logic, arithmetic and fit. Unmet limits are reported separately, so a pass does not hide them.

## Sources

- **Supply:** [Mean Well GST60A](https://www.meanwell.com/Upload/PDF/GST60A/GST60A-SPEC.PDF) (12 V ±3 %, 5 A, retries after overload, output not tied to earth). [Tempest regulator](https://innov8tivedesigns.com/tempest-switching-bec-2-8s-6a.html) (5.5 V, 6 A, burst 8 A, 38 × 21 × 10 mm, 90 mm 18 AWG input leads. No output tolerance is published. The page gives both 2 s and 10 s for the burst, so 2 s is used).
- **MG996R:** [Waveshare](https://www.waveshare.com/product/robotics/motors-servos/servos/mg996r-servo.htm), [TowerPro](https://towerpro.com.tw/product/mg996r/) (1.4 A stall, 320 mm lead), [TowerPro sheet, Cornell copy](https://people.ece.cornell.edu/land/courses/ece4760/FinalProjects/f2017/kmv48_rp625/kmv48_rp625/kmv48_rp625/MG996RTowerPro.pdf) (2.5 A at 6 V, 0–55 °C).
- **MG90S:** [Waveshare](https://www.waveshare.com/mg90s-servo.htm), [AZ-Delivery sheet](https://cdn.shopify.com/s/files/1/1509/1638/files/MG90S_Micro_Servo_Datenblatt_AZ-Delivery_Vertriebs_GmbH.pdf) (0.7 A stall, 175 mm lead), [TowerPro](https://towerpro.com.tw/product/mg90s-3/) (250 mm lead), [Protosupplies](https://protosupplies.com/product/servo-motor-micro-mg90s/) (240 mm lead). The 0.95 A used here is the upper end of a [860 mA ±10 % sheet](https://www.tinytronics.nl/product_files/000263_Data_Sheet_of_MG90S_Analog_Servo_Motor.pdf), seen only in a search extract.
- **Controller:** [board pin list](https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32/esp32-devkitc/user_guide.html), [ESP32 datasheet](https://www.espressif.com/sites/default/files/documentation/esp32_datasheet_en.pdf) (reset states, appendix A), [GPIO limits](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/peripherals/gpio.html), [PWM channels](https://docs.espressif.com/projects/arduino-esp32/en/latest/api/ledc.html).
- **Protection:** [Omron G2R](https://omronfs.omron.com/en_US/ecb/products/pdf/en-g2r.pdf) (16 A at 30 V DC, 275 Ω coil, contact 30 mΩ at most, 29 × 13 × 25.5 mm). [Tensility jack](https://tensility.s3.amazonaws.com/uploads/pdffiles/54-00151.pdf) (7.5 A, panel 1.5–4.5 mm). [E-Switch START button](https://www.digikey.com/en/products/detail/e-switch/PS1024ARED/44577) (7.2 mm hole). [STOP button](https://skycraftsurplus.com/products/spdt-latching-emergency-stop-switch-with-leds.html) (22 mm hole, 47 mm long overall). [Littelfuse RXEF](https://static.rapidonline.com/pdf/64686_v1.pdf) for the rejected self-resetting option. [Littelfuse MINI fuses](https://docs.rs-online.com/fc43/0900766b8002e90e.pdf) (opening times and resistance).
- **Prices:** retail snapshots on 29 December 2026, before tax and shipping. [bom.csv](bom.csv) marks allowances and unconfirmed listings.
