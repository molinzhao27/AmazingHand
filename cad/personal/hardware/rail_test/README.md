# Rail stiffness test

Three small prints that measure how much the palm's upright rails really bend. **Sliced and calculated only. Nothing has
been printed or loaded. This corrects a stiffness estimate; it does not rate a load.**

The palm model assumes 1.44 GPa across the layers and predicts 1.608 mm per N at a straight index tip from the palm alone.
That number moves almost one for one with the plastic, which nobody has measured yet.

## Print

`python slice.py` writes `plates/rail_test.3mf` (Kobra X, 0.4 mm, PETG, no supports): **40 g, 3 h 41 min**. Keep the parts
standing and keep the settings. Laying them down measures the wrong direction. Use the spool meant for the palm.

- `deep_1`, `deep_2` (one and two dots): the current 8.5 x 9.9 mm rail. They set the correction.
- `old_1` (three dots): the earlier 8.5 x 6.4 mm rail. It checks the wall and infill assumption.

Also needed: `sheet.pdf` printed at 100 %, two 3 mm bamboo skewers (cut to about 243 and 125 mm), one clamp, string, a small
bag, a kitchen scale, a fine pen.

## Measure

1. Set the table edge 230 mm from a wall. Clamp the foot flat with its front face level with the edge. Clamp nothing else.
2. Push the long skewer A into the foot and the short skewer B into the rail tip, 14 mm deep. Shim with tape until neither
   wobbles. The tips should almost touch the wall and must not rub.
3. Tape the sheet behind the tips. Hang the bag from string through the cross hole, with padding below it.
4. Mark both tips empty, then one minute after each weight: **100, 200, 300 g** for deep, **50, 100, 150 g** for old, bag
   included. Unload and mark again. Turn the coupon over and repeat, this time also marking after 10 minutes at full weight.
5. Copy the readings into a copy of `readings_template.csv` and run `python calibrate.py my_readings.csv --paper 230`, using
   your measured distance.

Expect B to drop 5.0 mm more than A at 300 g (deep), and 7.9 mm at 150 g (old). Calculated stress stays under 3.5 MPa.
Wear eye protection. Stop at any crack, whitening, noise or shifting foot.

**Why two skewers:** a clamp always gives a little. Both skewers tilt with it, so B minus A leaves the rail's own bending.

## Read the result

| Output | Use |
|---|---|
| `deflection_factor` | Multiply every palm-only deflection by this. 1.0 means the assumption was right |
| `modulus_for_screen_py_GPa` | Across-layer value for the palm model, with the same 1.7 mm wall and 0.25 core |
| `plan_with` | Index-tip mm per N to design around: twice the uncertainty and the 10 minute creep added, never below the assumed value |
| `old_over_deep_vs_model` | Outside 0.85 to 1.15, the wall and infill model is wrong. Trust the deep pair for the long rails and recheck the braces |

Any `CHECK:` line means fix the setup or repeat before using the number.

## Limits

- About +-5 to 6 % with careful 0.25 mm marks, before differences between prints. How the foot is held accounts for 4 % of that.
- The palm solver rounds the 1.7 mm wall to whole 0.35 mm cells, which makes these rails 6 to 9 % softer than the exact
  section. The coupon is compared with the same solver so this mostly cancels. `modulus_for_screen_py_GPa` is therefore a
  model input, not a material property.
- A coupon layer takes about 16 s and an average palm layer about 23 s, so layer bonding may differ slightly.
- Not covered: strength, fatigue, heat, creep past 10 minutes, sideways bending, the ties' joints, the heel, knuckle play.
  The bare-palm step in `../stiffness/README.md` is still needed.

## Regenerate

```sh
python rail.py         # stl/
python check_fe.py     # fe.json, needed by calibrate.py
python slice.py        # slicing.json and plates/rail_test.3mf, needs Anycubic Slicer Next, offline
python sheet.py        # sheet.pdf and readings_template.csv
python -m pytest test_rail.py
```
