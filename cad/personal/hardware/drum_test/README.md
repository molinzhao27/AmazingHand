# Desk drum range check

**The printed drum already has room for the middle finger's bend. No rack part needs to change.** Open its test range from ±1300 to **±1430 steps: 251°, 29.6 mm of line**.

Calculated from the rack's STL files and the [desk budget](../layout/budget.json). Nothing has been printed, turned or measured. The step numbers translate angles only. They are not settings to load.

## Middle bend, needs 26.04 mm

| Range | Turn | Line | Left, as drawn | Left after losses | Left at 9.6 N, after losses | Release coupler left |
|---|---|---|---|---|---|---|
| ±1300 now | 228.5° | 26.92 mm | 0.88 mm | **-1.10 mm** | -1.68 mm | 3.48 mm |
| **±1430** | 251.4° | 29.61 mm | 3.57 mm | **1.54 mm** | 0.95 mm | 0.73 mm |
| ±1460 | 256.6° | 30.23 mm | 4.19 mm | 2.14 mm | 1.56 mm | 0.09 mm |

- **Losses** are assumed, all at their worst together: core 0.1 mm small, 0.4 mm line, half a spline step (1.8°), 2° of dial reading, 0.5 mm of knot settling. The 26.04 mm already includes 1 mm of slack and 0.3 mm of play.
- **±1460 fits the drum** but uses up the release coupler's 31 mm if the drum prints large. Do not use it as the working range.
- **Bad friction still fails.** The budget's adverse case needs 38.6 mm. No single-layer range on this drum covers that.

## Where to set the drum

Read the angle at the **knotted pocket**, clockwise from the side where the line leaves, seen from above. It equals the line lying on the drum.

| | Bend drum | Side drum |
|---|---|---|
| Middle of the range | **195°** | **188°** |
| Test range | 69° to 321° (±1430) | 74° to 302° (±1300, unchanged) |
| With setting error | 65.5° to 324.5° | 69° to 307° |
| Never beyond | 60° to 330° | 60° to 316° |
| Line per degree | 0.118 mm | 0.057 mm |

- **Upper end:** past 330° (bend) or 316° (side) the incoming line can touch the line rising to the knot. If that riser is tight against its notch, contact comes only at about 340° and 333°.
- **Lower end:** 60° of dead wrap is the rack's existing rule. The knot still carries most of the pull there, so dead wrap is no substitute for a good knot.
- **Middle finger, calculated:** 84° fully paid out, about 140° at rest, 306° at a loaded fist.
- The other four bends fit ±1300 with at least 1.2 mm after losses. The side lines keep at least 2.2 mm. All ten are in [report.json](report.json).
- Use side drums clockwise only. The keeper has no slot for the line on the other side.

## What to watch on the real parts

1. **Knot height.** The pocket is 3.0 mm wide and 1.4 mm deep. Knot plus trimmed tail must be 1.8 to 2.8 mm wide and **at most 2.0 mm tall**. At 2.2 mm it rubs the cover on a bend drum if the horn sits 0.3 mm high. Under 1.8 mm it might pull through the 1.4 mm hole.
2. **Slack line.** The gaps above and below the keeper are both 0.5 mm, the same as the line. If the horn is 0.3 mm off, one opens to 0.7 or 0.8 mm. The keeper alone does not guarantee that a slack line stays in. Try to slide a piece of the real line through both gaps, then do the rack's 50-times slack and shake test.
3. **Slack at pay-out.** The bend groove holds only 0.5 mm of slack there, against 2.2 mm fully wound. More than that shows up in the exit slot. Keep the line lightly tight.
4. **Exit.** The line leaves straight and in line with its slot, slider and release for all ten channels. Smallest gap to a fixed part is 0.35 mm, in the slider.

## Check it by hand, unpowered

Print [dummy_servo.stl](dummy_servo.stl) (PETG, as saved, no supports) and [sheet.pdf](sheet.pdf) at 100 %. The dummy replaces the servo and horn, using the same four M2x6 screws. It fits the one-servo cell and both rack modules.

1. Measure both 100 mm bars on the sheet. Cut out a dial in thin card.
2. Draw an ink line on the drum from the knotted pocket straight out to the rim.
3. Set the drum on the dummy, thread the line, and fit both keepers and the bar. Leave the cover off.
4. Lay the dial over the rim, on top of the keepers, with its flat edge against the bar.
5. Keep the line lightly tight, 2 N at most. Turn the drum by its rim from one red mark to the other. Mark the line and read its travel on the paper scale.
6. Expect **29.0 to 30.3 mm** on a bend drum. Divide by 251.4 to get your true mm per degree.
7. Fit the finished knot and try the cover on through the whole turn. It must not rub.

Stop if the line climbs, catches or crosses itself. If travel is under 29.0 mm, do not use this range until the drum is measured. The dummy sits at the drawn horn height, so repeat the knot and slack checks on the real horn, unpowered. When fitting the drum to a real servo, pick the spline tooth and horn hole nearest the middle mark. Together they step in 3.6°, so expect up to 1.8° of error.

## Rebuild

From this folder with the project's Python. `check.py` and `jig.py` each take about 15 s and can run together.

```sh
python check.py    # rack STLs and budget, writes report.json
python jig.py      # dummy servo and its fit, writes jig.json
python sheet.py    # after check.py, writes sheet.pdf
```

Printed fit, wear, creep, knot strength and line twist are not covered.
