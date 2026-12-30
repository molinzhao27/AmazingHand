# Optional SCS0009 micro drive

Keep this option for a spare SCS0009 on a light, unloaded test. The main hand uses the [STS3215-C001 desk drive](../desk/). The horns, settings and bus protocol differ. Do not mix the two or buy both kits.

Ten identical pull channels on the desk: two removable banks of five SCS0009 servos. Each spool pulls one
0.5 mm line through a 2 mm sheath, and the elastic in the digit pulls it back. Nothing is mounted on the wrist.

**CAD, clearance and slicer checked only. Nothing has been printed, assembled or loaded yet.**

![Two banks on the desk rack, seen from the hand side](preview.png)

| | |
|---|---|
| Pitch radius, to the centre of the line | 6.00 mm |
| Travel at 240° | 25.13 mm, less than one turn |
| Sheath take-up | 0 to 8 mm, M3 screw from the front |
| Rack | 268 x 89 x 60.4 mm, sheath noses 9.5 to 17.5 mm further forward |
| Line exits | 22 mm apart (46 between banks), 54.25 mm above the desk |
| Line pull at rated / stall torque, 6 V | 12 N / 38 N |

`drive.json` holds the exit coordinates, channel order, parts and quantities, screws, and what to measure.
Bank A is the curls and bank B is the splays and thumb opposition, in the order index, middle, ring, little, thumb.

## Print

Flat side down as exported, no supports, 0.16 mm layers, 4 walls, 40 % infill. PLA for the trial, PETG for use.

1. `fit_coupon`, then one `spool` and one `sheath_stop`.
2. `test_deck_1ch` and `test_cover_1ch`. `test_stand_1ch` is optional, a vice also works.
3. Only after one channel works: 2 `deck_5ch`, 1 of each cover, 2 `rack_bay`, and spools and stops up to 10 each.

## Measure first

| Measure | CAD | Accept |
|---|---|---|
| Horn hub diameter | 5.80 | 5.6 to 6.0 |
| Arm thickness at the hole | 1.50 | 1.3 to 1.6 |
| Hub above the arm / below the arm | 0.50 / 2.50 | 0.3 to 0.65 / 2.4 to 2.8 |
| Arm hole to horn centre | 5.00 | 4.85 to 5.15 |
| Arm width at the hole, after trimming | 4.30 | 4.0 to 4.4 |
| Horn to servo case, centre screw tight | 0.20 | 0.1 to 0.6 |
| Sheath diameter | 2.00 | 1.9 to 2.05 |
| Line diameter | 0.50 | 0.4 to 0.6 |
| Finished knot or crimp | 2.2 | 1.8 to 3.2 |

The horn numbers come from the repo's `custom_servo_horn.stl`, so check a real one. On the coupon the horn pockets have
one, two and three notches for 0.10, 0.15 and 0.25 mm clearance. Use the tightest one the horn enters by hand. The sheath
slots are 2.0, 2.1, 2.2 and 2.3 mm, left to right. Set `HORN_CLEAR` and `SHEATH_SLOT` in `drive.py` and rebuild.

## Build one channel

![Exploded channel and a cut through the line](build.png)

1. Rework the horn as in the original hand: one arm, inner hole tapped M2.
2. Push the servo up into the deck. Fit its two 2x7 screws from below.
3. Thread the line up through the spool's eyelet. Tie a figure-eight knot or fit a crimp, and seat it in the recess.
   It must not pull through.
4. Seat the horn arm in the spool. Fit the M2x8 from above and an M2 nut under the arm.
5. With power removed and the line unloaded, align the M2 screw head with the released notch,
   the one at the rear, next to the text. The front right notch is full pull. One spline tooth is 18°, so it may be
   up to 9° off. Correct that in software. Fit the M2x4 centre screw through the bore.
6. Put an M3 nut in the sheath stop from below and start the M3x20. Lower the stop into its channel.
7. Lay the line in the groove and the slots, slide the sheath in to the ledge, and fit the cover (M3x16, nuts below).
   Close a cable tie round the nose, snug but not crushing the sheath.

A bank sits on its rack with four M3x12. Screw the rack down or clamp its rear lip. Servo leads run under the deck
and through the side windows, with tie slots at the back.

## Adjust on a detached spool

Keep the hand disconnected. Mark the released position, measure take-up by hand on a loose test line and check the direction before attaching anything. The M3×20 adjuster moves 0.5 mm per full turn. The nominal 240° stroke should take up about 25.1 mm. The electrical reference is for a separate SCS bus. Do not copy a position count or travel from another drive.

## Limits

- **The middle finger is tight.** Its hard limits need 24.3 mm of the 25.13 mm, before line stretch and sheath squash.
  The others need 12.2 to 22.2 mm. If it falls short, that channel can go to 270° (28.3 mm) without overwrap.
- **There is no mechanical end stop.** The spool turns freely all the way round, so the limits must be in software.
- **Use an independent force limit before powered tests.** The stall calculation gives about 38 N. The digit was only calculated at 2 N, and the servo output has no bearing.
- See the [ten-channel travel table](../assembly/postures.json) for the moving bases. A short sideways stroke uses only a small part of this drum.
- Load figures in the tests are hand calculations. Knot strength, creep, wear and friction are untested.
- `scs0009.stl` leaves out the gear cover that the Feetech drawing shows, so the clearance check adds it.

## Rebuild and check

```sh
PY=python
$PY build_drive.py                 # stl/, step/, assembly.glb, drive.json
$PY -m pytest -q test_drive.py     # 33 checks
$PY check_slicing.py               # Kobra X, PETG, writes slicing.json
$PY render.py                      # the two pictures
```

Servo data: [Feetech SCS0009 specification A/0](https://files.seeedstudio.com/products/Feetech/SCS0009-Specifications.pdf).
