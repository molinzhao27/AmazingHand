# First dry finger: one index, two plates, no motors

This is the smallest print that tries the new bottle-grip index: the knuckle-only **assist line**, the new fingertip link and the screw side lock. **CAD and slicer only. Nothing here has been printed, threaded or pulled, and nothing is a load rating.**

![Trial at the desk edge, and the thin wall as sliced](preview.png)

[One-page test card, US Letter](../first_card/first_print.pdf) · Use actual size and check the 50 mm bar. The pin and braid price excludes the elastic, clamp, force scale and glue.

## Print

Open each file as a project. PETG, Kobra X 0.4 mm nozzle, 0.16 mm layers, 4 walls, 40 % infill, 3 mm brim, no supports. Keep the orientation.

| Plate | Parts | Time | PETG |
|---|---|---:|---:|
| **1.** [1_lip_coupon.3mf](plates/1_lip_coupon.3mf) | Knuckle end of the new proximal link, pin-fit coupon | 20 min | 5.0 g |
| **2.** [2_index_finger.3mf](plates/2_index_finger.3mf) | Clamp foot with the real knuckle, base, three links | 1 h 39 min | 23.8 g |

**Print plate 1 first and stop.** It has the thinnest walls in the finger and costs a fifth of the time.

- **Already printed?** Delete the pin coupon from plate 1 or `index_middle` from plate 2. Both are unchanged. The older base, proximal, fingertip and foot do not fit this test.
- **After a pass**, inspect the three links before reusing them with [the remaining eleven](../delivery/plates/links.3mf). Replace worn links. Keep the foot and four-wall base with the jig. For the hand, install the six-wall base from [carriers](../kit/plates/carriers.3mf).
- The slicer warns that the 75 °C bed is hot for this PETG. That is the stock preset. Follow your spool's label. Leave traditional timelapse off.

## Buy or set aside

Full list: [bom.csv](bom.csv). New compared with the [earlier index trial](../../START.md): **one M3 × 4 cone-point set screw and a 1.5 mm hex key**. The rest is four 2 × 12 mm pins, three M2 × 4 and one M2 × 5 set screws, 0.5 mm braid, 1.0 mm elastic, two clamps and a small scale. No spread line, spread elastic, glove, foam, tube or motor.

## Plate 1: go or no-go

1. Find the notch where a 2 mm pin grips, and the one where it turns freely. Finish the holes in plate 2 to match.
2. Stiffen a braid end with a drop of glue. Pass it into the small square slot next to the main tunnel, out into the side pocket, then through the angled hole.
3. Tie a knot of 3.2 mm at most and seat it in the pocket. Pull slowly to **2 N (200 g)**, then **5 N (500 g)**, 20 times straight out and 20 more bent 60° towards the palm. Clamp the plain end first, use eye protection and keep clear of the pull.
4. Pass braid through the main tunnel and the 1.0 mm elastic through the back tunnel. Verify both before starting plate 2.

**Stop if** the thin wall beside the slot splits, whitens or lifts, the knot moves, or the braid fuzzes. Then do not print plate 2.

## Plate 2: build

1. Clear the brim and all holes. The holes in the foot, from the little-finger side: spread elastic, **assist**, **main**, spread line. The two outer ones stay empty.
2. Fit the three links to the base with three pins. Run the elastic along the back and clamp it in each link, just tight enough to straighten the finger. Leave the fingertip joint at about three quarters of the others.
3. Cut the M3 thread in the foot with the screw itself, before fitting the base. Take the screw out again.
4. Slide the base in, press the fourth pin from the back and stop at first contact. The floor under it is 0.6 mm. Turn the M2 × 5 in until rocking stops, then back it off until the base swings.
5. Push the finger onto its rest stop. Turn the M3 screw in until sideways movement stops, then no more than a light nip.
6. **Main line:** from the fingertip pocket to the foot, with the tip joint bent about 35°. **Assist line:** up through the foot and the eyelet, into the slot, out at the pocket. Knot as in plate 1.
7. Put the foot's groove on the desk edge with the holes hanging over. Clamp both sides.

## Pull by hand

Pull straight down and slowly. Zero is the straight finger with the slack just gone. Distances are calculated, without stretch or friction.

| Finger at | Main line, mm | Assist line, mm |
|---|---:|---:|
| Relaxed curve, 28 / 29 / 12° | 4.7 | 1.8 |
| Bottle, 32 / 40 / 26° | 7.0 | 2.2 |
| Fist, 85 / 94 / 66° | 22.5 | 8.8 |

1. **Assist alone, 2 N.** Only the first knuckle should bend. The other two should stay straight.
2. **Main alone.** All three joints curl. Let go slowly; the elastic should open the finger again.
3. **Both** to the bottle row. The two lines move by different amounts, so take up each one separately.
4. **Side lock.** With the scale, pull the finger sideways 100 mm from the spread pin, 50 g and then 100 g, both ways. Note the movement and any play.
5. Ten slow cycles, then look at the slot wall, eyelet, both knots and the top plate round the M3 screw.

Write down the pull in grams for each row. That is the number the motor choice needs.

**Cutoffs: 8 N (800 g) on the main line, 5 N (500 g) on the assist line, 5 N at the fingertip.** These are cautious guesses. The hand design asks 7 N of the assist line, and this test does not prove it. Stop at once for binding, whitening, cracks, a turning M3 thread or a slipping knot. Keep eyes and fingers out of the line of pull. **Never add a spread line with the side lock in.**

## What the slicer check found

All 28 line passages are open in the sliced beads, with no support and nothing closed off. "Bad print" assumes walls 0.10 mm thicker and ceilings 0.32 mm lower. It is a guess.

| Hole | Drawn, mm | As sliced | Bad print |
|---|---:|---:|---:|
| Assist slot and tunnel | 1.2 | 1.00 | **0.68** |
| Assist tail hole | 1.2 | 1.05 | 0.73 |
| Assist eyelet in the knuckle | 1.2 | 1.08 | 0.85 |
| Main line, new fingertip | 1.2 | 1.00 | **0.67** |
| Main line, other links | 1.7 | 1.55 | 1.20 |
| Elastic, links and base | 1.7 | 1.50 | 1.15 |

- **Thin wall.** The nominal 0.5 mm divider is present in every layer. The [detailed extrusion check](../lip_trial/README.md) found two overlapping passes giving about 0.6 mm of plastic through the narrow section. Print the coupon to check the edge that contacts the braid.
- **Bridges:** the assist tunnel's ceiling has up to 5.3 mm of bead half over air. The main tunnel in the proximal link has 38 mm, as before. The fork roofs of the proximal and middle links reach 3.1 mm. Expect some droop and clear it by hand.
- **1.2 mm elastic has no reserve.** Use 1.0 mm.
- **Do not drill the 1.2 mm tunnels.** A bit would cut the slot wall or the pin wall in the fingertip.
- Keep the 1.2 mm slot. A trial with another 0.1 mm of divider left only 0.04 mm for the braid and the extrusion separated in one layer. If this coupon fails, stop and record the location. If it passes, the [disposable test samples](../lip_trial/README.md) let you investigate the load path separately. A passing coupon does not raise the 5 N limit.

## What was checked in CAD

[report.json](report.json), [slicing.json](slicing.json)

- Links, base and knuckle match the integrated assembly of 504215e. Only the foot below y = 60 mm and the coupon's cut face are new.
- No overlap in 65 positions with the lock backed out and 34 with it in, including straight to fist.
- All lines clear the foot, and the pin, play screw and lock key have a straight way in.

## Limits

- One finger proves nothing about the palm, the ties between knuckles, supports on the tall print, sheath friction, motors, the glove or holding a bottle.
- The foot holds a short stub, so it is stiffer than the palm. In the hand, the assist line also bends at the wrist.
- The strength of the slot wall, eyelet, knots and plastic M3 thread has not been calculated.
- The bar to the middle knuckle is cut off, so sideways give will differ from the hand.
- The [pose card](../../pose_gauge/README.md) shows the right angles, but its line distances are for the old fingertip. Use the table above.

## Swing test, later

With the lock backed out 2½ turns, add the spread line and spread elastic through the outer holes as in [the knuckle guide](../../knuckles/ASSEMBLY.md).

## Rebuild

From `cad/personal`. `HAND_OUT` is an existing build cache and is only read.

```sh
export HAND_OUT=/path/to/cad/personal/out
python -m hardware.grip.first_print.build      # stl/, manifest.json, 10 s
python -m hardware.grip.first_print.check      # report.json, 30 s
python -m hardware.grip.first_print.slicing    # plates/, slicing.json, 1 min, macOS with Anycubic Slicer Next
python -m hardware.grip.first_print.draw       # preview.png, 1 min, after slicing
python -m pytest -q hardware/grip/first_print
```
