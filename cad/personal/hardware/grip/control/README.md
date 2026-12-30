# Offline controller for the ten-motor hand

Starter firmware for the ESP32-DevKitC-32E and the [G2RL power and pin design](../power_value/README.md). Four MG996R and six MG90S, ten commands, 14 tendons.

**As shipped it cannot move anything.** The default build is DRY-RUN: the code that raises a pin is not compiled in. A live build is refused until [calibration.h](firmware/main/calibration.h) holds measured limits, and that table is empty. Nothing here has been flashed, wired or tested on a board or servo.

## Try it, no hardware

```sh
./build.sh host && python3 hand.py
```

In dry run, "permit 1" only shows what the controller would do. The pin stays low. Type `arm`, wait for WAIT_START, type `sim 5500 5500` (stands in for pressing START), then `enable index_flex slack`. After 90 s of rest, `move index_flex 1550`. An empty line is an emergency stop. The pulse numbers in this mode are invented and live only in [rehearsal.h](firmware/main/rehearsal.h).

## What it does

| Step | Leaves when | Otherwise |
|---|---|---|
| CHECK_OFF, at boot and after every stop | both banks below 1 V for 0.1 s | RAILS_LIVE after 3 s. **Relay may be welded: pull J0** |
| DISARMED | operator types `arm` | stays off forever |
| ARMING, permit on | 1 s passes with both banks off | START_STUCK |
| WAIT_START | someone presses START | START_TIMEOUT after 30 s |
| SETTLING | both banks 4.6–6.0 V for 0.5 s | RAIL_HIGH, or RAIL_LOW after 2 s |
| READY | `disarm` | any fault below |

- **Faults stay latched:** either bank outside 4.6–6.0 V for 20 ms (STOP also shows up as RAIL_LOW), 0.5 s without the computer, `!` from the computer, 30 s hold, over-temperature, control loop late by 50 ms, crash or watchdog restart. All drop RUN_PERMIT and all pulses. `reset`, `arm` and the START button are then all needed, and every motor must be enabled again.
- **One commanded move across both banks.** The shared 5 A brick could see an estimated 5.4 A with two large motors starting during a full hold. A stationary servo still draws current and may self-correct. Enabling a motor occupies both banks for 1.5 s, since it jumps to its rest pulse at full speed. Each move is followed by 0.5 s dwell. A refused command is dropped, never queued.
- **Hold limit.** Any time away from the rest pulse counts as loaded. At 30 s the power is cut, **so a held object may drop**. Rest pays this back at a third of the rate, so a full hold costs 90 s. A reset assumes the full 90 s is owed.
- **No loading without time to open.** A move to anywhere but rest is refused with `no return-time`, before anything moves, unless every motor could still return to rest inside its 30 s. The sum is this move plus every return, one at a time, each with its 0.5 s dwell and 0.15 s for delays, plus 1 s guard. It holds for any opening order. `move ... rest` is never refused for time.
- **What that does not cover.** It assumes you open promptly by script. It cannot shorten a hold that is already running, and nothing opens by itself: hold or type for too long and the 30 s cutoff still drops the object. An opening step that is not a plain `rest`, such as moving the thumb aside first, can also be refused after a long hold.
- **Old commands are refused.** Each line carries a checksum, a rising number, and a session number that changes at every stop.
- **Temperature sensors** are off until their trip voltage is entered. Once entered, an unplugged one is a fault.
- There is no grip, bottle or lifting command, no radio and no stored motion.

## Time a sequence first

```sh
./build.sh host && python3 plan.py     # --file moves.txt --speed 200 --gap 3 for your own
```

This runs the real `controller.cpp` on a made-up clock. The project's 14-move fist, with a nominal servo and invented limits:

| Speed | Scripted, longest hold | Typed, 3 s apart |
|---:|---|---|
| 200 µs/s (rehearsal) | **does not fit, even with no hold.** Move 4 refused, then opens with power on | does not fit |
| 400 µs/s | 4.1 s | does not fit |
| 1000 µs/s | 14.6 s | does not fit |
| 2000 µs/s | 18.0 s | does not fit |

Typed at 400 µs/s or faster, the refusal comes too late for a 3 s pace and **power is cut while opening**. Do not type a full grip by hand. This is timing only and approves no speed or pull.

## The four spread motors

`index_side`, `middle_side`, `ring_side` and `little_side` stay off by default because their supports can hold an M3 lock screw. **Never run one with its lock in.** The controller cannot see the screw, so all of these are required:

1. In `calibration.h`, a checked row with `lock_removed` set to true, after moving that finger by hand through its range.
2. `enable index_side unlocked`, typed again after every stop.
3. Every other motor at rest. Spread commands are refused while a grip is closing, holding or opening, and nothing else may start during a spread move.

If a lock goes back in, set `lock_removed` to false and rebuild. `thumb_side` is not one of the four.

## Calibration

Every row ships as `UNSET`. Per motor: lowest, rest and highest pulse in µs, speed in µs/s, and `checked`. The controller never measures position or force, so these numbers are the only thing keeping a line within its approved pull.

For the first real row, characterize the loose servo off the hand, horn removed, on a separately supplied tester that displays pulse width. Borrow the tester if possible. A nominal centre pulse alone is insufficient. Until then leave the table empty and the controller dry. Work on one motor at a time, following steps 1–5 of the [power bring-up](../power/README.md#before-all-ten-motors), with the horn off first. Start with lowest = rest = highest, then widen in small steps, rebuilding each time. Leave the other nine `UNSET`: they get no signal. The 500–2500 µs check only catches typing errors.

`./build.sh bench` makes the live image. Building and flashing it is a separate decision that needs its own approval.

## Build and test

```sh
./build.sh setup    # once: ESP-IDF v5.5.7, compiler and emulator into .tools/, about 2 GB
./build.sh fw       # dry-run firmware
./build.sh test     # all checks, about half a minute after the first build
```

The tests run the same `controller.cpp` that goes on the chip. They cover every fault, the limits, the spread rules, opening in time from random grips, and 48,000 random steps, and compare pins with `pins.csv`. The dry-run image also boots in Espressif's emulator and goes through a full session there. Bench images are compiled from a scratch copy with made-up limits to prove that empty or unchecked tables are refused.

**The emulator does not prove** pulse timing, voltage readings, pin levels, or how fast the relay opens. Those need the real board.

## Before live use

- **Voltage reading is coarse.** Espressif gives ±60 mV for this input range, which is ±0.26 V on a bank. The 6.0 V trip could act anywhere from 5.74 to 6.26 V, and a regulator at the top of its assumed tolerance gives 5.67 V. Compare both readings with a meter. Expect false trips if one reads high.
- A broken voltage sense wire can read as zero and hide a welded relay. Check with a meter once per session.
- A crash or stall takes up to about 0.5 s to restart the chip. STOP and J0 do not depend on software.
- `hand.py` keeps contact for as long as it runs, even if nobody is watching. Stay at the bench.
- Values not taken from the power design are guesses to test: 1 V off level, 2 s settling, 30 s START wait, 50 ms loop limit, both dwell times, the 0.15 s and 1 s return allowances, 0.5 s watchdog.

## Files

[controller.cpp](firmware/main/controller.cpp) all decisions · [main.cpp](firmware/main/main.cpp) board pins and inputs · [channels.h](firmware/main/channels.h) wiring · [calibration.h](firmware/main/calibration.h) limits · [hand.py](hand.py) operator terminal (`--port NAME` needs pyserial and never scans) · [plan.py](plan.py) sequence timing · [tests](tests)

## Sources

Espressif: [input accuracy](https://docs.espressif.com/projects/esp-hardware-design-guidelines/en/latest/esp32/schematic-checklist.html), [ADC calibration](https://docs.espressif.com/projects/esp-idf/en/v5.5.7/esp32/api-reference/peripherals/adc_calibration.html), [PWM](https://docs.espressif.com/projects/esp-idf/en/v5.5.7/esp32/api-reference/peripherals/ledc.html), [watchdog](https://docs.espressif.com/projects/esp-idf/en/v5.5.7/esp32/api-reference/system/wdts.html), [crash restart](https://docs.espressif.com/projects/esp-idf/en/v5.5.7/esp32/api-guides/fatal-errors.html), [emulator](https://docs.espressif.com/projects/esp-idf/en/v5.5.7/esp32/api-guides/tools/qemu.html). Voltage limits, times marked `*` in `controller.h` and pins come from the [power design](../power/README.md).
