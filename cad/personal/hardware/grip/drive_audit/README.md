# Drive audit: ten-drive controller

**The pins, banks, fuses, power figures and order prices agree. Five things need correcting before a bring-up, and none of them allows a looser limit.** Checked offline on commit 8482969 with the G2RL relay. Nothing was wired, powered or flashed, and no existing file was changed.

```sh
/Users/molin/AmazingHand/.venv/bin/python hardware/grip/drive_audit/audit.py    # from cad/personal, 2 s
```

`--strict` fails until the findings are closed. [probe.cpp](probe.cpp) runs the real `controller.cpp` on a made-up clock with invented limits. Do not copy its numbers.

## To correct

| # | Finding | Smallest fix |
|---|---|---|
| 1 | **The 30 s limit can cut power while the hand is still opening.** The timer starts when the first motor leaves rest, and motors move one at a time. The project's own fist sequence takes 14 moves. At the rehearsal speed of 200 µs/s it faults on move 12 with no hold at all. Typing commands 3 s apart fails at every speed. A held object may drop. | Keep 30 s. Send the sequence from a script, not by hand, and check its total time first. Better: also refuse a new loading move unless enough time is left to bring every motor back to rest. |
| 2 | **An empty bank can look like a welded relay.** With no servo plugged in, only the 43 kΩ divider is known to drain the 1000 µF capacitor (about 73 s to 1 V). The firmware allows 3 s, then reports RAILS_LIVE. This affects one-motor tests. The regulator may drain it faster, but that is not published. | Add one 1 kΩ resistor across each bank. That takes about 2 s with a capacitor 20 % over size. Leave the 3 s limit alone. |
| 3 | **Bring-up step 1 cannot work as written.** With the regulators absent, nothing joins GND12 to GND, so Q1 has no return and the relay cannot close. The shipped firmware also refuses `arm` while the calibration table is empty. | Add a short black GND12–GND link (three strands). For this test only, with regulators and motors absent, lift the GPIO16 wire and feed the 1 kΩ from 3.3 V. Test controller reset later, with the bench firmware. Do not fill in a fake calibration row. |
| 4 | **Coil diode D2 is not in the wire list,** and the drawing gives no direction. Left out, it can kill Q1, which is the permit. Reversed, it shorts the coil supply through Q1 when START is pressed with the permit on. | Add it: band (cathode) to K1 coil +, other end to K1 coil −, directly at the relay. |
| 5 | **The G2RL contact pins are not named.** It has six pins. | Coil 1 and 8, either way round. F0 to 3 **and** 6. Regulators and D1 to 4 **and** 5. [Omron drawing, page 5](https://omronfs.omron.com/en_US/ecb/products/pdf/en-g2rl.pdf), bottom view. |

Findings 3, 4 and 5 are in the generator, so fix `power/power.py` and rebuild both wire lists.

**How long a hold fits in the 30 s** (fist sequence, nominal 180° servo at 11.1 µs per degree, 14 and 6.75 mm drums, not measured):

| Speed | Scripted | Typed, 3 s apart |
|---:|---:|---:|
| 200 µs/s | none, cut off | none, cut off |
| 400 µs/s | 7 s | none |
| 1000 µs/s | 17 s | none |
| 2000 µs/s | 20 s | none |

This table shows timing only. It does not approve a speed or a pull.

## Buttons

- **START** does nothing without the permit, and pressing it within 1 s of `arm` gives START_STUCK. Wait for WAIT_START.
- **STOP** opens the relay without software. Twisting it out does not restart, unless START is also stuck closed. Then only the firmware's low-voltage trip keeps the motors off, and finding 2 delays that trip on an empty bank.
- **Enter, `quit`, `disarm` and every fault** remove motor power. `hand.py` says Enter "only stops the hand". It should add that a held object may drop.
- **Spread motors** cannot return to rest while a grip is loaded, yet their 30 s still runs. Open the grip first. They are off by default.

## Power

| Check, G2RL | Result | Limit |
|---|---:|---:|
| Full hold | 3.29 A | 3.75 A, input fuse |
| Full hold, one large motor starting | 4.32 A | 5 A |
| Full hold, two large motors starting | **5.40 A** | 5 A, so the one-move rule must stay |
| Lowest large-motor voltage at start | 4.87 V | 4.8 V |

These are estimates with a 2× current allowance, not measurements. At 3× the hold alone reaches 5.03 A, so measure before fitting all ten. The comment in `controller.cpp` still says 5.2 A, the G2R figure.

The power model assumes 7.65–9.6 N per line. The [release check](../release_check/README.md) stops at 3.6–4.3 N, and at 0 N for the spreads. That makes the power estimate cautious. It does not permit those pulls. The softer [thumb cord](../thumb_return/README.md) needs no wiring change.

## Cost: $101.83–113.03 is correct

Before tax and postage. The rows add up and match the order list.

- **Seen on seller pages today, in stock:** both regulators at $7.99 (sale, $9.99 regular), STOP $8.95, cord $1.79, USB $0.99, headers $1.95, board $2.95, wire $12.48, and the brick at $19.40 from Bravo.
- **Not confirmed:** every DigiKey price. The site refused the request. Other sellers list the relay at [$2.44–4.82](https://findchips.com/search/G2RL-1A-E-DC12), so $4.06 is reasonable. A fifth seller's postage would likely cancel any saving.
- Findings 2–5 add two 1 kΩ resistors and about 0.2 m of wire from the same kit.

| Keep | Why |
|---|---|
| Both regulators | All ten motors holding plus one start needs 7.0 A. One unit gives 6 A. |
| Relay, STOP, START, Q1, D1, D2 | Every cutoff needs a fresh START. |
| Seven fuses and holders | They protect the thin servo leads. They do not stop a stalled motor. |
| Mean Well brick | Known tolerance and overload behaviour, no mains wiring. |
| Signal resistors, dividers, capacitors | They keep outputs low at reset, sense both banks and steady the voltage. |

| Can wait or go | Saves |
|---|---:|
| **Four spread MG90S**, which the firmware refuses and the release check limits to 0 N. Buy them when a spread lane passes. | $10.36–16.76 now |
| Cord and USB cable, if you own suitable ones | $2.78 |
| Thermistors | Already left out |

I found no safe part to remove from the electronics itself.

## Checks run

- 14 consistency checks pass.
- The existing tests pass for power, value, order, release and thumb return, plus the controller's host tests and pin table.
- The ESP32 build and emulator were not run, because the toolchain is not installed here.
