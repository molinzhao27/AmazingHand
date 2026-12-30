# First power-up

Do the steps in order and stop at the first wrong reading. Record results in [channels.csv](channels.csv). Nothing in this folder moves a servo or writes a setting: every write and every move below is a deliberate action by the person at the bench.

**Always:** S1 off before touching a plug or fuse. Horns and tendons off until step 6. Eye protection once tendons are fitted. Fingers out of the mechanism whenever S1 is on.

**Power on:** S1 off, USB in, port closed, S1 on, then open the port. **Power off:** torque off, close the port, S1 off, then USB out.

## 1. Nothing powered

- [ ] Servo labels read STS3215-C001 (rack) or SCS0009 (finger). Reject any C018.
- [ ] Servo lead gauge read or measured. If thinner than 26 AWG, stop and fit smaller fuses.
- [ ] Each servo plug and header matches GND, V+, DATA by meter, not by wire colour.
- [ ] No short between the 6 V bar and the return bar. The reading climbs as C1 charges.
- [ ] Every N wire reads under 1 Ω to the return bar.
- [ ] A1's V+ contact is empty, its power inputs are empty and its jumper is on B.
- [ ] No continuity from any hand wire to the arm.

## 2. Panel only, no servos, lab supply on J0

Set 7.5 V, 0.3 A limit, 8.0 V cutoff, then connect.

- [ ] S1 on: LED lights, bus reads 5.82 to 6.18 V.
- [ ] Every header reads the same voltage with the right polarity.
- [ ] Pulling F1 kills only J1. Repeat for each fuse.
- [ ] S1 off: the bus falls below 1 V in about 1 s.

## 3. USB and backfeed, still no servos

| Setup | Measure | Pass |
| --- | --- | --- |
| USB in, S1 off | A1 V+ contact to ground | under 0.5 V |
| USB in, S1 off | 6 V bar to return bar | under 0.5 V |
| USB out at A1, S1 on | A1 USB-C power pin to ground, on a breakout | under 0.8 V |
| All off, U2 in place | Return bar to the computer's USB shell | no continuity |
| USB in, S1 on | Current from U2 into A1 | under 100 mA |

Repeat the second row with the first servo plugged in and record it. Over 1 V means the data line is feeding the servo: stop.

## 4. One servo, bare shaft

New servos all ship as ID 1. Set them one at a time, alone on the bus. Label the servo before moving on.

- [ ] 0.3 A limit, one servo, its fuse only. Idle current is near 21 mA (STS) or 6 mA (SCS), plus about 10 mA for the LED.
- [ ] It answers a ping at 1 Mbps and reports 5.8 to 6.2 V.
- [ ] Torque is off after power-on.
- [ ] Settings written with torque off, lock closed again, S1 cycled, then **read back**.

| Setting | STS3215 address | SCS0009 address | First value |
| --- | ---: | ---: | --- |
| ID | 5 | 5 | from channels.csv |
| Angle limits, low and high | 9, 11 | 9, 11 | narrow, around the present position |
| Highest input voltage (0.1 V) | 14 | 14 | 75 |
| Max Torque, saved (0.1 %) | 16 | 16 | 150, later 250 |
| Torque switch | 40 | 40 | leave at 0 |
| Settings lock | 55 | **48** | 0 to save, then 1 |
| Torque limit, live (0.1 %) | **48** | none | loads from 16 at power-on |
| Current reading (6.5 mA steps) | 69 | none | read only |
| Two-byte values | low byte first | high byte first | |

On the STS, writing 128 to address 40 redefines the centre position. Write only 0 or 1 there. Both angle limits at 0 puts an SCS0009 into continuous rotation, and 0 means multi-turn on the STS.

## 5. First motion, bare shaft, one hand on S1

Raise the limit to 1 A. Treat any goal write as motion, even with torque off.

- [ ] Write the goal equal to the present position, then turn torque on. The shaft must not jump.
- [ ] Move 5° slowly each way. Direction and ID match the label.
- [ ] S1 off mid-move: it stops. S1 on: it stays limp until commanded.
- [ ] USB out while holding: it keeps holding. There is no lost-connection timeout in the register table, so S1 is the only stop that works without the computer.
- [ ] Power off, then turn the shaft gently. Record whether it lets go. **If it does not, S1 will not open a closed hand.** Provide a way to slacken the tendon by hand.
- [ ] Cap check at Max Torque 250, 2 A limit: hold the horn against a fixed stop, never a finger, for under 2 s. Bus current should rise by 0.55 A at most. If higher, lower the cap in proportion.

## 6. Whole rack

- [ ] Commission all ten alone, then plug them in one at a time with S1 off. Ping all IDs after each.
- [ ] Lab supply at 3 A: move one servo, then three together, bare shafts, slowly.
- [ ] S1 off, swap to PS1 on J0, repeat step 2's voltage check. This is the first use of PS1.
- [ ] Move all ten gently for 10 minutes. Bus current stays under 4.5 A and no servo reports under 5.0 V.
- [ ] No plug, fuse, wire or servo above 60 °C. U1 may run hotter, so do not touch it.
- [ ] Fit one tendon at a time. Set angle limits from the real travel, with the cap at 150 first.

## Stop at once if

- the bus is above 6.3 V or below 5.0 V, the supply clicks on and off, or a fuse opens (find the cause, never fit a larger fuse)
- anything smells, discolours or passes 60 °C, or a servo reports 60 °C
- a servo moves without a command, jumps at torque-on, or answers to the wrong ID
- bus current passes 4.5 A for more than a few seconds, or 6 A at any time
- two or more messages in 1000 fail. Shorten or re-seat the data wiring before continuing
