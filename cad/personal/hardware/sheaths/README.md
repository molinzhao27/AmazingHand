# Do the bench sheaths need a stiff outer?

**Test bare tube first, then try the optional outer coil on one line.** In the model, the bare 2 x 1 mm PTFE tube does not buckle away under the
line. It squashes: about 2.2 mm is lost on the index curl line at 8 N. A closed steel coil over the same tube should cut that to about 0.5 mm.

**Calculated, drawn and sliced only. Nothing has been bought, printed or measured.**

## Why the usual column formula is wrong here

The tube is pushed with the same force that the line pulls ([Low et al. 2009](https://my.dev.vanderbilt.edu/stormlab/wp-content/uploads/sites/823/2013/01/CAIM2009.pdf), eq. 2).
As an empty column, the 130 mm span before the first comb would buckle at about 1 N. But the line runs inside the tube with only
0.25 mm of play. When the tube bows, it takes the line along, and the taut line pushes back.

| Index curl line at the desk | 4 N | 8 N | 10 N | 12 N |
|---|---|---|---|---|
| Travel lost, full model | 1.06 mm | 2.21 | 2.80 | 3.41 |
| Travel lost, squash alone | 1.07 mm | 2.20 | 2.76 | 3.33 |
| Bend the line sees (73° unloaded) | 77° | 87° | 98° | 112° |

- **Up to 8 N** the `sheath_compression_mm` in `layout/budget.py` is right. Keep it for bare tube.
- **Above about 8 N** the tube starts to snake. That costs little travel, but 25° more bend at 10 N adds 5 to 10 % friction. Softer PTFE (400 MPa) snakes from about 6 N.
- **Only bends load the tube.** Between fixed stops, a straight tube carries nothing. The board does.
- **Middle curl is the tight one:** 3.39 mm of nominal drum travel left with bare tube, about 5.02 mm with the coil. After [drum tolerance and knot allowances](../drum_test/README.md) that becomes about 1.21 and 2.84 mm. The coil estimate assumes unchanged friction.

## Options

Lost travel at 8 N on the index line, assumed values:

| Option | Lost | Verdict |
|---|---|---|
| Bare PTFE, two combs | 2.2 mm | Baseline. PTFE also creeps |
| **PTFE inside a closed steel coil** | **about 0.5 mm** | **Test this.** Stock part, and it fits the combs already drawn |
| PTFE held by fixed clips every 40 mm, 0.2 mm play | 0.35 mm | Works too, but means about seven more supports per line, in 3D. Fallback |
| 4 x 2 mm PTFE tube pushed over it | about 0.5 mm | 4 mm does not fit the 3.4 mm combs or the 3.5 mm line spacing |
| Bicycle shift housing | not calculated | Low friction, but about 4 mm wide: same problem |
| Bare line over pulleys | 0 | Two or more pulleys per line, and no room at the 3.6 mm wrist pitch. A straight bare line is the test's reference instead |

**The coil:** Lee Spring `LEC018A 24 S`, stainless, 610 mm long, 3.18 mm outside, 0.46 mm wire, so 2.26 mm inside. Its turns are
wound tight together. At the closest pair of lines it leaves 0.33 mm. Check the real diameter with a 3.4 mm hole first; the catalogue
pages I read give no tolerance.

**Friction may improve too.** The MM-Hand team measured 0.21 for plain PTFE and 0.12 for a printer feeder tube inside a spring. That
used a different line and a better tube, so measure yours.

The 0.5 mm is a lower-limit contact calculation plus 0.1 mm assumed for the ends. Uneven winding will add to it. That is what the test is for.

## One-line test

The index curl path is exactly flat, so a flat board holds its real curve, bends and comb positions. No servo, hand or arm.

**Parts**

- Print [end_drive](stl/end_drive.stl), [end_hand](stl/end_hand.stl) and two of [gate](stl/gate.stl): PETG, usual hand settings, no supports, about 1 h, 19 g.
- [template.pdf](template.pdf), two pages at 100 %. A board of at least 210 x 480 x 15 mm and eight 3.5 mm wood screws.
- 0.8 m of the 0.5 mm line, 0.42 m of PTFE tube, the coil, two M2 washers, one 3 x 12 mm dowel, weights to 950 g.
- Print the [port coupon](../bench/README.md) first if you have not. It has the same tube bore and shows whether 2.3 mm is right on your printer.

**Build**

1. Check the 100 mm bars, join the pages at the crosses and tape them to the board. Drill the screw centres 2 mm.
2. Clear the bores: 1.2 mm for the line, 2.3 mm for the tube down to its stop, 3.4 mm for the gates.
3. Clamp the board upright with `end drive` at the bottom and room below for weights.
4. Thread the line up through both end blocks. Tie an eye round the dowel, which rests on top of `end_hand`. Ink a thin mark about 10 mm below `end_drive`.
5. Pull 950 g five times to settle the knot.

**Three setups, same line, never retied at the top**

| Setup | How |
|---|---|
| `bare_line` | `end_hand` on the dashed position. Straight line, no tube |
| `ptfe` | `end_hand` on the solid position, both gates on. Cut the tube square at about 399 mm. It must touch both stops |
| `coil` | Slide the coil over the tube, with a washer at each end block. Start at 373 mm and trim one turn at a time |

To change setup, take the weight off, pull the line out of `end_drive` only, slide gates, coil and tube on from that end, then
thread `end_drive` again. **Leave the coil up to one turn too long, never short:** every gap is
lost travel. File the cut end flat and wear eye protection.

**Measure**

1. Copy the tables from `templates/`. Fix a phone square to the printed scale and do not move it.
2. Hang 100, 300, 500, 700, 950 g, then unload in reverse. Read the mark to 0.1 mm. Do three runs per setup. Count the hook in the weight.
3. On the third run, read again after 10 minutes at 950 g.
4. Friction, for `ptfe` and `coil`: free the dowel. Pull the top end slowly with a scale, and write down the force while the weight rises and while it sinks.
5. Stay at or below 950 g. Stop if the tube kinks or the coil climbs over itself.

```sh
PY=/path/to/.venv/bin/python
$PY loss.py --readings my_readings.csv    # pass or fail, and drum travel left on all ten lines
$PY loss.py --friction my_friction.csv    # friction coefficient per setup
$PY loss.py --ptfe 400 --tension 10       # what-if table, no test needed
```

**The coil passes if** it loses at most 1.0 mm including 0.15 mm of reading error, no more than half of the bare tube, creeps at
most 0.2 mm in 10 minutes and returns within 0.2 mm. That keeps about 2 mm of drum travel on the middle finger. If it fails, look for
a gap at the washers first, then try clips every 40 mm.

**Afterwards:** use the measured friction with `transmission/budget.py --set mu=...`. The same sheath can then feed the
[index knuckle trial](../trials/README.md) by hand.

## Before using it on all ten lines

- **Wrist:** the ports are 3.6 mm apart, so M2 washers do not fit side by side, and the coil is about as wide as the port's flared mouth.
  It needs one thin drilled plate behind the wrist fitting. Not designed.
- **Release boxes:** the PTFE still goes into its seat. The coil stops at the box face on a washer.
- The clamps squeeze a 2 mm tube to 1.75 mm. Do not put a steel coil inside them.

## Limits of the model

- PTFE 600 MPa, from a 600 to 700 MPa data sheet value. The same sheet gives 11.8 % squash after 1 h at 14.2 MPa, so PTFE gets much softer at high load.
  At 8 N the wall carries 3.4 MPa.
- The snaking model has no friction, so it slightly overstates the push at the hand end. Creep, speed, wear and heat are left out.
- The coil's bending and its fit in the gates were not simulated. In a bend its turns touch on the inside, further out than the line, so snaking would
  lengthen the line's path. The pull therefore works against it.
- The first 100 g is the zero point, so the small loss below 1 N is not measured.

## Rebuild

```sh
$PY rod.py                         # buckling model, 10 s, rod.json
$PY fixture.py --slice             # STL, template, fixture.json
$PY -m pytest -q test_sheaths.py   # 16 checks, 10 s
```

The checks include the textbook column load when the line is not allowed to touch the tube, a finer mesh, and made-up readings with known answers.

## Sources

- Equal and opposite forces, and an outer tube used against buckling: [Low et al., AIM 2009](https://my.dev.vanderbilt.edu/stormlab/wp-content/uploads/sites/823/2013/01/CAIM2009.pdf).
- Friction of PTFE, spring, lined spring and Shimano SP41: [MM-Hand, Fig. 9](https://arxiv.org/pdf/2604.17245).
- Coil sizes: [Lee Spring continuous length springs](https://www.leespring.com/sites/default/files/2021-02/continuous-length-lee-spring-us.pdf). Price and stock not checked.
- PTFE stiffness and squash: [Smiths Metal](https://www.smithmetal.com/pdf/plastics/ptfe.pdf).
- Not sourced: the 4 mm width of shift housing is general knowledge. Coil contact uses the standard Hamrock-Dowson formula.
