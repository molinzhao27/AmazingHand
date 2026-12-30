# Relaxed-curve bias: bench jig and tuning

The elastic straightens the finger, so the curve needs a steady pull on the flexor. This jig supplies that pull at the
desk end, measures it, and lets go in one move. **Designed, checked in CAD and sliced. Nothing is printed, loaded or measured.**

[Print the 1:1 alignment guide](../../../../output/pdf/jig_alignment.pdf) at actual size. Check its 50 mm bar with a ruler before lining up the index.

![top view](drawing.svg)

## What to expect

1. **The spring biases the finger without a servo and blocks straightening while engaged.** A grounded spring cannot tell "relaxed" from "straighten".
   With it engaged the finger moves between rest and closed only. See [Straightening](#straightening).
2. **The cord inside the finger matters more than the spring.** At rest each cord span may be stretched at most 7 to 10 mm
   (thumb base 3.5 mm) or the joint snaps shut or open. That limit does not depend on the bias. Aim for 3 to 4 mm. No desk-end part can fix a cord that is too soft.
3. **The pose moves with orientation and friction.** Index, 2 N, cords stretched 4 mm, no friction:

   | case | MCP / PIP / DIP, deg from the tab |
   |---|---|
   | on its side (as in the jig) | 28 / 29 / 12, the target |
   | bias 20 % low / high | 17 / 16 / 0 and 38 / 42 / 26 |
   | turned palm down / palm up | 56 / 26 / 0 and 0 / 21 / 21 |
   | same, line locked instead of sprung | 50 / 15 / 0 and 0 / 36 / 34 |

   So tune in the orientation you care about. One setting will not hold the curve in all of them.

## Force and travel

2 N at the finger, frictionless, from `digits/digit.py`. All columns per digit are in `requirements.csv` / `.json`.

| digit | line, straight to rest | rest to curl | straight to full | cord tension at rest, N | extra N per cord, palm down | spring N, straight / rest / full |
|---|---|---|---|---|---|---|
| index | 4.8 mm | 5.4 | 21.0 | 2.8 / 2.9 / 2.5 | 1.4 / 0.3 / 0.1 | 2.4 / 2.0 / 0.7 |
| middle | 5.3 | 7.6 | 24.3 | 2.6 / 2.8 / 2.5 | 1.5 / 0.3 / 0.0 | 2.4 / 2.0 / 0.5 |
| ring | 4.9 | 7.8 | 22.2 | 2.6 / 2.9 / 2.5 | 1.2 / 0.2 / 0.0 | 2.4 / 2.0 / 0.6 |
| little | 4.8 | 6.8 | 18.8 | 2.7 / 3.1 / 2.6 | 0.7 / 0.1 / 0.0 | 2.4 / 2.0 / 0.9 |
| thumb | 1.2 | 4.3 | 12.2 | 2.2 / 2.5 | 0.5 / 0.1 (rough) | 2.1 / 2.0 / 1.1 |

- Tensions scale with the bias. The palm-down column is core weight only; covers and glove add to it.
- **Sheath:** with 180 deg of bend, 2 N at the finger needs 2.3 N at the desk (friction 0.04) to 3.2 N (0.15). Holding 2 N at the
  desk leaves 1.25 to 3.2 N at the finger, depending on the last direction moved. That spread is worse than the 20 % case above. Tune bare first.

## The jig

- **Finger mount:** the hand's own socket, 10 deg pitch and M2 pattern, with the finger on its side so gravity cannot turn the joints.
  The bare line makes one 10 deg bend, close to the 13 deg in the hand.
- **Tensioner** (122 x 23 x 16 mm): works alone on two M3 screws. Line, floating clamp, spring, slider and knob are in one axis.
  Knob: 0.5 mm, about 0.04 N per turn, 1.2 to 4.1 N at rest. Moving the line in the clamp resets the coarse range.
- **Release:** pull the knob back 1.5 mm and lift. The bias is gone and the setting is kept.
- **Slack:** the spring takes up line all the way to full flexion on every digit. It cannot be overstretched in the lane.
- **Line ends:** both stops take a 2 mm OD / 1 mm ID sheath or the bare 0.5 mm line.
- **`link_45`** replaces the spring to lock the line at a fixed length.
- `python fixture.py` rebuilds the files. `fixture.mount(spec)` also builds the other four mounts; only the index is exported.

### Parts

| qty | part |
|---|---|
| 1 each | PETG: `rail`, `mount_index`, `tensioner`, `shuttle`, `slider`, `knob`, `link_45`. About 57 g, 2 h 51 min, no supports, 0.16 mm, 4 walls, 40 % |
| 1 | index finger from `../../digits/bench/`, with its pins and three M2x4 set screws |
| 2 (1 spare) | extension spring [Lee LE 016B 03 M](https://www.leespring.com/product/extension-spring-le016b03m-music-wire): 4.78 mm OD, 25.4 mm free, 0.081 N/mm, 0.36 N initial, 5.34 N max, 87 mm max length. [Stainless version](https://www.leespring.com/product/extension-spring-le016b03s-stainless-steel): 0.067 N/mm, 4.45 N max |
| 2 + 2 | M2x16 socket head and nut (tab, same as the hand) |
| 2 + 2 + 2 | M2x6 socket head, nut, washer (spring hooks) |
| 1 + 1 + 2 | M3x6 button head, nut, washer (line clamp) |
| 1 + 1 + 1 | M3x50 **fully threaded** hex bolt (DIN 933), nut, washer. Or M3 rod with two jam nuts |
| 2 + 2 | M3x10 button head and nut (mount) |
| 2 + 2 | M3x8 countersunk and nut (tensioner) |
| 0.5 m | 0.5 mm braided line; 0.3 m of PTFE sheath, 1 mm ID x 2 mm OD |
| | cord samples (below), a 0.1 g scale, 100 to 400 g of weights |

## Cord to buy

Must be 1 mm or less. It runs through 1.7 mm tunnels and its clamps suit up to 1.2 mm. `python calibrate.py screen` runs
[BASF's published TPU stress values](https://download.basf.com/p1/8a8082587fd4b608017fd6411cdd6d63/en/Elastollan%3Csup%3E%C2%AE%3Csup%3E_%E2%80%93_Thermoplastic_Polyurethane_Elastomers_%28TPU%29_-_Product_Range_Range_Chart_English.pdf)
through the same test your samples get. These are first-pull values, so expect less after conditioning:

| 1.0 mm round TPU | highest usable bias, fingers | thumb |
|---|---|---|
| 85A | 1 N | 0.5 N |
| 90A | 2.25 N | 1.25 N |
| 95A | 2.75 N | 1.75 N |

- **Try first:** 1 mm polyurethane cord of 90A to 95A. Most bead cord is sold without a hardness or force figure, so buy by test.
- **Fallback:** `cord_tpu_0p8.stl`, a 0.8 mm square strand to print in TPU 95A. Not sliced. By the same numbers: 2.25 N, thumb 1.25 N.
- **Expected to fail at 2 N:** soft silicone and fabric-covered elastic. I found no published force curve for either at 1 mm.

## Assembly

1. Print. Drill the line holes 1.3 mm and the sheath bores 2.2 mm if tight. Press the nuts into the rail, shuttle and slider.
2. Bolt mount and tensioner to the rail. Seat the index base, screw access up, with 2x M2x16.
3. Drop the M3x50 head into the slider, put the slider in the channel, and lay the bolt in the rear slot. Add washer, knob and nut.
4. Hook the spring under the M2 washers on slider and shuttle. Snug, not tight.
5. Thread the flexor: fingertip stopper, finger, mount, front wall. Wrap it 1.5 turns round the M3 screw between the two washers and tighten.
   With the finger straight the shuttle mark should read 17.

## Tune

Wear eye protection. Copy the tables from `templates/` and fill them in.

1. **Spring.** Take the lane off the rail and hold it upright, front wall down. Hang 100 to 400 g on the line. Run
   `calibrate.py spring spring.csv`. It refuses a fit more than 20 % off the catalogue rate.
2. **Cord.** Knot the sample behind sheath stop A and clamp the other end in the shuttle. Cycle it 10 times to 50 % stretch (just past full flexion of the short tip span), then
   record loading and unloading. Run `calibrate.py cord cord.csv --digit index`. It gives the usable bias, hysteresis and the
   distance between two marks on the relaxed cord. Repeat after 24 h under load and reject a cord that lost more than 15 %.
3. **Finger, bare line, on its side.** Fit the cords by those marks, tip first. Set the anchor to 65.6 (2 N). Approach rest from open and
   from closed, noting the joint angles each time. Run `calibrate.py finger finger.csv --k K0 K1 K2`: it says how much to shorten each cord. Repeat until
   within 3 deg. If open and closed differ by more than 10 deg, fix friction before going on.
4. **Orientation.** Clamp the rail with the PALM SIDE DOWN edge down, finger over the bench edge. Repeat with `--up palm_down`.
5. **Sheath.** Only now add it, bent as it will be on the arm. `calibrate.py sheath` gives its friction and the tension spread.

## Straightening

| option | relaxed with power off | can straighten | verdict |
|---|---|---|---|
| Grounded spring (this jig) | yes | no, unless lifted out | use it for fitting. Keep it only if this digit never has to straighten |
| Servo holds the line | only if its gearbox holds about 2.4 N unpowered. Measure it | yes, by paying out 4.8 mm (index) | **recommended for the final hand** |
| Servo carries the spring's anchor | same condition | yes, but 25 mm of payout | only if a soft grip is wanted |
| Grounded spring plus an extending line | yes | yes, with 0.3 to 1.5 N extra per digit | needs a second actuator per digit |

- If something pushes the finger closed, the spring takes up the slack. If something pulls it open, tension rises to only 2.4 N. A locked line has no such limit, so never force a finger open with `link_45` fitted.
- Do not run a servo against the shuttle clamp until its slip load is measured. The sheath ledges are fine for the spring (2.9 MPa) but not for a
  20 N servo pull (11 MPa); that needs metal ferrules.

## Checks and limits

`python check.py` (about 20 s, 37 checks) covers clearances over the full travel, the release, seating and pitch against the hand, the bare line path, the finger sweep,
force range on all five digits, and the calibration maths on synthetic readings. `python mechanics.py` rebuilds the tables.

- Friction coefficients, core density and linear cords are assumptions. Friction inside the finger, covers and glove are not modelled.
- The thumb's gravity figures treat it as if it flexed in the same plane as the fingers.
- Not covered: strength of printed parts, creep, cord fatigue, clamp slip.
- STEP files leave out the engraved text and show the springs and screws as plain envelopes.
