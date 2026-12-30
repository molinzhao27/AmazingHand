# Power and wiring for the ten-motor hand

The [current order](../order/README.md) uses the **G2RL-1A-E DC12** relay. Use its [wiring](../power_value/installed/wiring.svg), [layout](../power_value/installed/layout.svg), [wire list](../power_value/installed/wires.csv), [small parts](../power_value/installed/components.csv), [leads](../power_value/installed/leads.csv) and [report](../power_value/installed/report.json). The drawings and currents in this folder refer to the G2R alternative. The two footprints and pin numbers differ. The build notes, start sequence and bring-up below apply to both.

**It fits the current rack and bench on paper, with one wire kit and no custom circuit board. The parts come to $106.57–138.68, including the mains cord and USB cable.** That puts the core hand at $237.73–293.22, against $250.32–304.25 in the [economy list](../economy/README.md). Before tax and shipping. Nothing here has been bought, built, measured or powered.

![Lead routes and board layout](layout.svg)

![Wiring](wiring.svg)

[Leads and tails](leads.csv) · [Extra holes](drill.csv) · [Wire list](wires.csv) · [Small parts, which end goes where](components.csv) · [Pin map](pins.csv) · [Parts and prices](bom.csv) · [Inputs](design.json) · [All results](report.json)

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

## Relay pins and small parts

**G2RL-1A-E only**, from [Omron's drawing, page 5](https://omronfs.omron.com/en_US/ecb/products/pdf/en-g2rl.pdf). Seen from below, one row is 1, 3, 4 and the other is 8, 6, 5. Seen from the parts side it is mirrored.

| Pins | Connect to |
|---|---|
| 1 | Coil +: START, D1's band and D2's band |
| 8 | Coil −: STOP, D2's plain end |
| 3 **and** 6, joined | 12 V from F0 |
| 4 **and** 5, joined | Both regulators, D1's plain end |

The coil has no polarity of its own. Pin 1 as + is our choice, and D2 has to match it. **Do not use these numbers on a G2R.** Its drawings here leave the pins unnamed, so take them from its own sheet.

[components.csv](components.csv) lists both ends of every resistor, diode and capacitor. These matter most:

- **D2 goes directly across the coil, band at coil +.** Left out, the coil can destroy Q1. Reversed, it shorts the 12 V coil supply through Q1 when START is pressed with the permit on.
- **D1:** band at coil + as well.
- **Voltage dividers:** 33k on the bank side, 10k on the GND side. Swapped, the ESP32 pin gets over 4 V.
- **Signal resistors:** the 470 is in series. The 10k goes from the servo side of it to GND.
- **Q1's 10k:** from base to emitter, on the base side of its 1k. A PN2222A reads emitter, base, collector with the flat side facing you and legs down. A **P2N2222A is reversed**.
- **C1 and C2:** striped side to GND.
- Resistors work either way round. Only their place matters.

**GND12 to GND link.** Three black strands, 70 mm, join the 12 V return to the motor and controller return. Without it Q1 has no return until a regulator is fitted. It is never switched.

## Emptying the banks

The controller reports a welded relay if a bank stays above 1 V for 3 s after power off. With no servo fitted, the divider alone needs about 73 s. One **1k, 1/4 W bleeder per bank**, ahead of the fuses, fixes that. The 3 s limit is unchanged.

| | Time |
|---|---:|
| Typical, 5.5 V to 1 V | 1.7 s |
| Worst case: 6.26 V to 0.74 V, capacitor +20 %, resistor +1 %, reading 0.26 V off | 2.5 s |
| Allowed: 3 s less the 0.1 s confirmation | 2.9 s |

- **The regulators' own capacitors are not published.** There is room for about 170 µF more per bank. Measure the time in step 4. If it is too long, solder one of the two spare 1k resistors beside the first. Do not lengthen the limit.
- Each bank now draws a constant 5.9 mA through its bleeder and divider. This is in every current and voltage figure here. It adds about 7 mA at the brick.
- A bleeder makes 0.03 W normally, and 0.15 W if a failed regulator puts 12.4 V on the bank.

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
| Empty bank, from relay opening to 0.74 V on a meter or scope | at most 2.9 s |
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
- Sleeve the bleeder leads and keep the GND12 link insulated. Both pass the bank buses.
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

## Start sequence

This needs a bench image with a real calibration row. The shipped image refuses `arm`.

1. Hand empty, lines slack, STOP twisted out, J0 plug out.
2. Connect USB and start `hand.py`. Wait for DISARMED, which needs both banks below 1 V.
3. Push in the J0 plug. Nothing should happen.
4. Type `arm`. **Do not touch START yet.** Within the first second it counts as stuck.
5. When it says WAIT_START, press START once, within 30 s.
6. Wait for READY, then enable one motor at a time.

To stop, press Enter or STOP, or pull J0. Starting again always needs `reset` after a fault, `arm`, and a new press of START.

## Before all ten motors

Stop at the first failure. Leave the horns off until step 5.

**Do not jumper GPIO16, Q1, START or STOP, and do not invent a calibration row to make the relay close.** Until step 3 is allowed, the relay stays open, and that is the correct result.

1. **Unpowered, with a meter.** J0 plug and USB out. A1, regulators, fuses F1–F6 and servos out, F0 in. Check D1, D2 and Q1 loose, before soldering. Check the dividers before fitting C1, C2 and the bleeders.

   | Between | Expect |
   |---|---|
   | J0 sleeve, GND12, GND and every plug's GND pin | under 1 Ω |
   | J0 centre and K1 contact in (G2RL 3 and 6) | under 1 Ω |
   | K1 contact in and out (G2RL 3/6 and 4/5) | open |
   | K1 coil + and − (G2RL 1 and 8) | about 360 Ω, red probe on coil +. 275 Ω for a G2R |
   | F0 and coil + | open, under 1 Ω with START held |
   | Coil − and Q1 collector | under 1 Ω, open with STOP pressed |
   | Each bank and its divider tap, then tap and GND | 33k, then 10k |
   | Each bank and GND, bleeder fitted | about 980 Ω once the capacitor settles |
   | Bank A and bank B | about 2k, through the two bleeders. Near 0 Ω means they are joined |
   | Each GPIO socket and its plug's signal pin, then signal pin and GND | 470 Ω, then 10k |
   | Each bank and its V+ pins, fuses out, then in | not joined directly, then under 1 Ω |

   The coil hides D2 from the meter once both are fitted. Check its band by eye.
2. **Relay must refuse.** Fit A1 with the shipped dry-run image. Regulators and servos stay out. Check that the brick's plug is centre positive, then connect it and USB. GPIO16 reads 0 V, `arm` answers `not-calibrated`, and START does not close the relay. This proves the permit blocks it. It does not prove the relay can close.
3. **Relay must close and open.** This needs the bench image, a separate approval, and one real row in `calibration.h`. Measure that row on one loose servo, horn off, with nothing attached, using a servo tester that shows the pulse width. The board cannot supply this first row, see tool T6 in the [order](../order/README.md). Regulators and servos stay off the board. Type `arm`. In the 30 s of WAIT_START, START closes the relay and it stays closed. Then check that STOP, a pulled J0 plug, a pulled USB cable and a controller reset each open it. Twisting STOP out or reconnecting must not close it. START_TIMEOUT after 30 s is expected here, since no bank comes up.
4. **Regulators, still no servos.** Fit both, repeat step 3, and reach READY.
   - Time each empty bank after STOP. It must reach 0.74 V within 2.9 s, with no RAILS_LIVE.
   - Press STOP and twist it out as fast as you can. The relay must stay open. The regulators' input capacitors could briefly feed the coil through D1, and their size is not published.
   - Load each regulator with a resistor to 2.5 A and 4 A. Record voltage, ripple and temperature.
   - Briefly interrupt mains power and check that nothing restarts.
5. **One MG996R, then one MG90S,** each with its own measured row. Measure 3.3 V signal acceptance, start current, and holding current at 9.6 N and 8 N, within whatever pull the [release check](../release_check/README.md) allows. If holding exceeds 0.63 or 0.49 A, update `design.json` before buying the rest.
6. **One full bank, then both.** Watch voltage with an oscilloscope while motors start and reverse, one at a time.

If 3.3 V signals are unreliable, add a 74AHCT buffer powered from the motor bank.

## Reproduce

```sh
python power.py --check
python -m pytest -q test_power.py
python panel.py      # printed parts, needs cadquery
```

`power.py` rebuilds the tables and both drawings from `design.json`, `bom.csv`, the rack and the bench. [layout.py](layout.py) holds the routes and fit checks. The 39 checks cover pins, wiring, relay logic, arithmetic and fit. Unmet limits are reported separately, so a pass does not hide them.

## Sources

- **Supply:** [Mean Well GST60A](https://www.meanwell.com/Upload/PDF/GST60A/GST60A-SPEC.PDF) (12 V ±3 %, 5 A, retries after overload, output not tied to earth). [Tempest regulator](https://innov8tivedesigns.com/tempest-switching-bec-2-8s-6a.html) (5.5 V, 6 A, burst 8 A, 38 × 21 × 10 mm, 90 mm 18 AWG input leads. No output tolerance is published. The page gives both 2 s and 10 s for the burst, so 2 s is used).
- **MG996R:** [Waveshare](https://www.waveshare.com/product/robotics/motors-servos/servos/mg996r-servo.htm), [TowerPro](https://towerpro.com.tw/product/mg996r/) (1.4 A stall, 320 mm lead), [TowerPro sheet, Cornell copy](https://people.ece.cornell.edu/land/courses/ece4760/FinalProjects/f2017/kmv48_rp625/kmv48_rp625/kmv48_rp625/MG996RTowerPro.pdf) (2.5 A at 6 V, 0–55 °C).
- **MG90S:** [Waveshare](https://www.waveshare.com/mg90s-servo.htm), [AZ-Delivery sheet](https://cdn.shopify.com/s/files/1/1509/1638/files/MG90S_Micro_Servo_Datenblatt_AZ-Delivery_Vertriebs_GmbH.pdf) (0.7 A stall, 175 mm lead), [TowerPro](https://towerpro.com.tw/product/mg90s-3/) (250 mm lead), [Protosupplies](https://protosupplies.com/product/servo-motor-micro-mg90s/) (240 mm lead). The 0.95 A used here is the upper end of a [860 mA ±10 % sheet](https://www.tinytronics.nl/product_files/000263_Data_Sheet_of_MG90S_Analog_Servo_Motor.pdf), seen only in a search extract.
- **Controller:** [board pin list](https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32/esp32-devkitc/user_guide.html), [ESP32 datasheet](https://www.espressif.com/sites/default/files/documentation/esp32_datasheet_en.pdf) (reset states, appendix A), [GPIO limits](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/peripherals/gpio.html), [PWM channels](https://docs.espressif.com/projects/arduino-esp32/en/latest/api/ledc.html).
- **Protection:** [Omron G2R](https://omronfs.omron.com/en_US/ecb/products/pdf/en-g2r.pdf) (16 A at 30 V DC, 275 Ω coil, contact 30 mΩ at most, 29 × 13 × 25.5 mm). [Tensility jack](https://tensility.s3.amazonaws.com/uploads/pdffiles/54-00151.pdf) (7.5 A, panel 1.5–4.5 mm). [E-Switch START button](https://www.digikey.com/en/products/detail/e-switch/PS1024ARED/44577) (7.2 mm hole). [STOP button](https://skycraftsurplus.com/products/spdt-latching-emergency-stop-switch-with-leds.html) (22 mm hole, 47 mm long overall). [Littelfuse RXEF](https://static.rapidonline.com/pdf/64686_v1.pdf) for the rejected self-resetting option. [Littelfuse MINI fuses](https://docs.rs-online.com/fc43/0900766b8002e90e.pdf) (opening times and resistance).
- **Prices:** retail snapshots on 29 December 2026, before tax and shipping. [bom.csv](bom.csv) marks allowances and unconfirmed listings.
