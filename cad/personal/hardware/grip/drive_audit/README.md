# Controller, wiring and cost check

**Offline only.** The wiring list and controller now agree on the ten commands, two power banks and G2RL relay. The shipped calibration table is empty. The dry firmware cannot drive the output pins. No device was connected.

From `cad/personal` run `python hardware/grip/drive_audit/audit.py --strict`. The check compiles [the actual controller](../control/firmware/main/controller.cpp) twice, for [shutdown checks](probe.cpp) and the [timing test](../control/host/plan.cpp). It uses fictitious travel limits and an artificial clock.

## Five corrections

1. **Time to reopen.** A move away from rest needs enough time for sequential returns before the first 30 s cutoff. At 200 µs/s the script now refuses step four and can reopen. Pausing, typing slowly or holding too long can still cut power while opening. Return is a command, never automatic.
2. **Bank discharge.** RB1 and RB2 are each 1 kΩ, ¼ W across the bank, before the branch fuses. The divider alone caused a false live-rail fault. The revised model estimates 2.53 s worst case plus 0.10 s confirmation, within 3 s. Regulator output capacitors remain unknown. Verify actual discharge before attaching servos.
3. **Ground and calibration.** W85 joins both return buses directly. The empty table must return `no not-calibrated`. Do the unpowered [component checks](../power_value/installed/components.csv) first. Never jumper the relay, permit or STOP.
4. **Coil protection.** W90 and W91 connect the banded cathode of D2 to the positive end of the coil and its anode to the negative end.
5. **Relay orientation.** For [G2RL-1A-E DC12, bottom view on page 5](https://omronfs.omron.com/en_US/ecb/products/pdf/en-g2rl.pdf#page=5), the rows are 1, 3, 4 and 8, 6, 5. We assign coil 1 positive and 8 negative. Connect both 3 and 6 to the fused supply and both 4 and 5 to the outputs. Use the [installed wiring](../power_value/installed/wiring.svg) and [wire schedule](../power_value/installed/wires.csv) together.

## What still limits the design

| Rehearsal speed | Longest modeled scripted hold to 0.1 s | Commands typed 3 s apart |
|---|---:|---|
| 200 µs/s | Refused | Refused |
| 400 µs/s | 4.1 s | Cut during reopening |
| 1000 µs/s | 14.6 s | Cut during reopening |
| 2000 µs/s | 18.0 s | Cut during reopening |

These times apply to the 14-move calibration example. No speed is approved. Grip motion and return consume some of the same 30 seconds as holding. A 30-second powered bottle hold cannot fit the current limit. The [passive load study](../study/README.md) has a different purpose.

Any stop or loss of power can drop an object. Check the rapid release of STOP for unwanted reclosure, especially with stored charge. A closed START contact is another risk. Keep the timeouts, physical disconnect and calibration lock. The [control notes](../control/README.md) describe remaining constraints.

The [supply model](../power_value/installed/report.json) estimates 3.30 A in a hold and 4.33 A during one large start. Two starts together reach 5.41 A against a 5 A supply. Raising the assumed current multiplier from two to three makes even the hold about 5.04 A. Current, ripple, heating, cutoff and startup still require independent bench measurements. The [manual pull limits](../release_check/README.md) also apply independently.

[Electronics in the order](../order/README.md) total $101.83–113.03 before shipping and tax, separate from the motors. Defer the electronics until the manual release and grip work. The optional tools include a pulse-width tester for the first loose motor. The real ESP32 dry firmware was compiled and checked under QEMU, including a simulated accepted move. No supply or motor has been tested.
