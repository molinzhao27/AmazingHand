# First power-up: one servo, then two

Bench panel only ([wiring_bench.svg](wiring_bench.svg)). Do the steps in order and stop at the first wrong reading. Record results in [channels.csv](channels.csv). Nothing in this folder moves a servo or writes a setting. Every write and move below is a deliberate action by the person at the bench.

**Never** stall a servo, block a moving shaft, short an output or cause a fault to see what happens. Protection on a servo is checked by reading settings back, not by tripping it.

**Always:** two servos at most. One hand free for S1. Fingers out of the mechanism whenever power is on. Eye protection once a tendon is fitted.

| Action | Order |
| --- | --- |
| Power on | USB out, S1 on, supply output on, check 5.8 to 6.2 V, USB in, open the port |
| Power off | Servo torque off, close the port, USB out, supply output off, S1 off, bus under 0.5 V |
| **Trouble** | **S1 off first**, then USB out. Do not switch on again until the cause is known |

## A. Panel, no servos

Nothing connected:

- [ ] Order record and label prove STS3215-C001, 7.4 V. If not certain, do not power it.
- [ ] Middle contact of each servo plug is V+. Ground and data are proved by meter against the panel, not by pin number or wire colour.
- [ ] Servo lead is 28 AWG or thicker.
- [ ] No short from 6 V to return. Each N wire reads under 1 Ω to the return bar.
- [ ] A1's V+ contact is absent, its power inputs are empty and its jumper is on B.
- [ ] No continuity from any hand wire to the arm.

Supply alone, with only a meter on it:

- [ ] Set 6.0 V and a 6.8 V cutoff. Slowly raise the voltage: the output switches off below 7.0 V. Set 6.0 V again.
- [ ] Its output stays off after its mains switch is cycled. If it comes back on, unplug it after every power loss.
- [ ] Neither output terminal is connected to mains earth.

Supply on the panel, 0.2 A trip, still no servos:

- [ ] LED lights. Each header reads 5.8 to 6.2 V with the right polarity. The panel draws about 36 mA. If the supply trips only at switch-on, C1 charging is the likely cause: allow a trip delay of up to 50 ms, not a higher trip.
- [ ] Supply off, then S1 off: the bus falls under 0.5 V within 1 s.
- [ ] S1 off, USB in: under 0.1 V on the 6 V bar and under 0.5 V on A1's middle servo pin.
- [ ] S1 on, USB out at A1: under 0.5 V on A1's USB-C power pin, using the breakout.
- [ ] No continuity from the return bar to the computer's USB shell with U2 fitted. A1 draws under 100 mA.

## B. One STS3215, bare shaft

No horn and no tendon. New servos all ship as ID 1, so set them one at a time.

**Torque off, 0.3 A trip**

- [ ] Idle current is about 6 to 21 mA above the panel alone.
- [ ] It answers at 1 Mbps, address 40 (torque switch) reads 0 and address 65 (status) reads 0.
- [ ] Read and record the first column below **before** writing anything. If values make no sense, the register map does not fit: stop.
- [ ] Write the settings with torque off, close the lock, do a full power off and on, then read everything back.

| Setting | STS3215 address | First value |
| --- | ---: | --- |
| Firmware and servo version | 0, 1, 3, 4 | record only |
| ID | 5 | 1 for index_flex, 6 for index_side |
| Angle limits, low and high | 9, 11 | narrow, around the present position. Never both 0 |
| Highest input voltage (0.1 V) | 14 | 70 |
| Max Torque (0.1 % duty) | 16 | 150. **Not a current or force limit** |
| Phase | 18 | record only, never write. Bit 5 = 1 means no current sensing. Bit 2 sets the speed unit |
| Enabled protections | 19 | record. Expect voltage 1, temperature 4, current 8 and overload 32 to be included |
| Current trip (6.5 mA steps) and time (10 ms steps) | 28, 38 | 123 and 50: about 0.8 A for 0.5 s |
| Overload torque, time, threshold | 34, 35, 36 | record, leave as found |
| Torque switch | 40 | 0 or 1 only. 128 moves the centre position |
| Acceleration | 41 | 10. **0 means maximum** |
| Speed | 46 | 2 if phase bit 2 is 0, or 100 if it is 1. **0 can mean maximum** |
| Live torque limit | 48 | loads from address 16 at power-on |
| Settings lock | 55 | 0 to save, then 1 |
| Load, voltage, temperature, current | 60, 62, 63, 69 | read only. 60 is duty. 69 is motor current, not supply current |

Two-byte values are low byte first. Addresses 41 and 46 reset at power-off, so write them every time. The current and overload trips are extra help only. With a low Max Torque the overload trip may never start.

**Moving, 1.0 A trip**

- [ ] Set the goal to the present position, then switch torque on. The shaft must not jump. Treat every goal write as motion, even with torque off.
- [ ] Move 5° slowly each way. Direction and ID match the label.
- [ ] Current reading at address 69 changes while moving. If not, treat this servo as having no current protection.
- [ ] During a slow move, switch S1 off. The shaft stops. After a full power off and on it stays limp until commanded.
- [ ] Run gentle moves for 10 minutes. Record peak supply current, lowest voltage, failed messages and case temperature.
- [ ] With an oscilloscope, if available, record current and servo voltage while starting, stopping and reversing.

**Known load, 1.0 A trip**

- [ ] Fit the splined horn and spool. Lift 0.2 kg, then 0.5 kg, then 1 kg on a line, slowly, over 50 mm at most. Keep the travel clear of every stop, with a soft pad under the weight. Record supply current each time.

## C. Two STS3215 on the index trial

Go on only if stage B had no unexplained trip, reset, jump or failed message, and both tendons have a working hand release. Commission the second servo alone through stage B first.

- [ ] Both on the panel with bare shafts, 1.5 A trip. Both IDs answer. Move one, then the other, then both.
- [ ] Power off. Fit the flexor tendon (ID 1) with slack. Move the finger by hand through its range, then set angle limits inside its stops.
- [ ] Power on. Take up slack in steps of 1° or less, then move slowly through part of the range. Stay off the stops and off any object.
- [ ] Repeat for the side tendon (ID 6) alone, then both together.
- [ ] Software switches torque off if a servo lags its goal by more than 5° for 0.3 s, on any status other than 0, and on any lost message. It never retries by itself.

If the program or USB stops, a servo keeps holding its last goal. The register table lists no lost-connection timeout, so S1 is the only stop that works without the computer.

**This is the end of the bench panel's use.** Do not add a third servo. The ten-servo rack needs the separate hardware in the [README](README.md#what-ten-servos-would-need).

## Option: SCS0009 instead

Unplug every STS3215 first. Use the same panel and stages with a 1.0 A trip. The table above does **not** apply: use the [SC series map](https://docs.waveshare.com/Memory_Map_Explanation/SC_Servo_Memory_Map_Explanation). The settings lock is address 48, overload settings are 37 to 39, two-byte values are high byte first, and there is no current reading. Both angle limits at 0 make it spin without stopping.

## Stop at once if

- the bus is above 6.5 V or below 5.5 V, or the supply trips or a fuse opens. Find the cause. Never raise a trip or fit a larger fuse to get past it
- anything smells or discolours, or a servo case passes 50 °C
- a servo moves without a command, jumps at torque-on, resets, or answers to the wrong ID
- status at address 65 is not 0. Do not send another position: that can clear the fault and restart the push
- more than one message in 1000 fails
