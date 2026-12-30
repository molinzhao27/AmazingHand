# Hand-pull trials before the full palm

Two small pieces cut from the finished ten-line palm. They show whether the spreading index knuckle works before you
spend 3 h 27 min on the palm. **Checked in CAD and in the slicer only. Nothing has been printed or pulled.**

![Index trial at a desk edge, and the thumb heel with its carrier](preview.png)

## Print

PETG, 0.4 mm nozzle, 0.16 mm layers, 4 walls, 40 % infill, 3 mm brim. The STLs already lie the right way up.

| Plate | Parts | Time | PETG | Supports |
|---|---|---|---|---|
| **1. trial_knuckle** | [index_knuckle_foot](stl/index_knuckle_foot.stl), [index_splay_base](../assembly/stl/index_splay_base.stl) | 1 h | 13.8 g | none |
| 2. trial_finger | index [proximal](../assembly/stl/index_proximal.stl), [middle](../assembly/stl/index_middle.stl), [distal](../assembly/stl/index_distal.stl) | 40 min | 10.0 g | none |
| 3. trial_thumb_heel, optional | [thumb_heel](stl/thumb_heel.stl) | 46 min | 7.1 g | tree, from the bed |
| 4. trial_thumb_carrier, optional | [thumb_carrier](../assembly/stl/thumb_carrier.stl) | 52 min | 6.3 g | none |

- Use both [trial_knuckle.3mf](plates/trial_knuckle.3mf) and [trial_finger.3mf](plates/trial_finger.3mf). The older five-line finger has different guide edges and a fixed base. Keep these parts together.
- Print the [index pose card](../pose_gauge/pose_gauge.pdf) on US Letter paper at 100%. Both bars must read 100 mm. Measure travel on the line at the foot. From straight, aim for 5.0 mm to rest and 24.1 mm to the folded pose. Record the angles and forces on page 3.
- The base, links and carrier are the hand's real parts, so keep them if they pass. Only the foot and heel are throwaway.
- Check pin fits on the existing `digits/bench/pin_fit_coupon.stl` first. The sheath ports have their own
  [coupon](../bench/README.md) and are not repeated here.

## Build the index trial

**Hardware:** four smooth 2 x 12 mm dowels (one spread pivot, three finger pins), four M2 x 4 and one M2 x 5 cup-point set
screws, 0.5 mm braid, 1.0 to 1.2 mm elastic for spread, one [return strand](../elastic/README.md) for bend, two small clamps, a small spring scale.

1. Follow [knuckle assembly](../knuckles/ASSEMBLY.md). Fit the base alone first, without the links.
2. Lead the spread line, curl line and return-cord tail down through the three holes in the foot.
3. Put the groove on the desk edge, holes hanging over. Clamp the foot on **both** sides of the knuckle. Each side has 19 mm
   of room. Keep the middle clear for the hex key.
4. Pull the cord tail to 2.5 to 3 N, then tighten the return clamp.

## Pull by hand

Keep this trial unpowered. Stop at binding, whitening, damage, 8 N on the line or 5 N at the fingertip, whichever comes first. Those are experiment cutoffs, with no proven load rating. Use the lower value if any component requires it.

| Do | Good | If not |
|---|---|---|
| Swing the base by hand | Free, stops at rest and about 13 deg out | Ream the tongue, file the stop face |
| Pull the spread line about 1.5 mm, let go | Reaches the stop and returns by itself | Clear the line mouths, then raise the return pull |
| Feel the spread line where it enters the clevis | No scraping or fuzz | Smooth that mouth. It has only 0.25 mm of air in CAD |
| Set the play screw, rock the base | No rocking, still swings freely | Readjust, then check the plates for sag |
| Add the links, curl at rest and at full spread | Curling does not swing the finger outward | Raise the return pull |
| Repeat the spread pull 200 times | Line, dowel holes and plate roots look unchanged | Do not print the palm yet |

Write down the spread pull in newtons and the return pull that worked.

## Optional thumb heel

This is the palm corner with its five thumb-side ports, the thumb fork and the start of the index strut. Print it to check
that supports come out cleanly, the 3 x 10 mm dowel fits and the thumb swings.

1. Remove the supports. Pass 0.5 mm line through all five ports and both thumb eyelets.
2. Hold the plain end of the block in a vice, with the ports hanging clear.
3. Fit the carrier, dowel, spread line and return cord as in the [thumb notes](../thumb/README.md). It should swing 36 deg out and return.
4. Hold the index spread line on its path towards the index knuckle. The carrier should miss it by about 2 mm.

## Checked

[report.json](report.json) has the numbers.

- Above the 5 mm flared root, the knuckle is identical to the palm's. It prints in the same direction.
- **The 0.25 mm gap is at the index clevis mouth, not at the wrist.** The knuckle trial keeps it exactly. In the thumb heel,
  the closest line has 0.64 mm of air, and the index spread line is 5.1 mm from the thumb curl line.
- The base and finger stay clear from rest to full spread, with the finger straight, at rest and fully curled.
- The dowel and both screws have a straight tool path. The three lines leave the foot at least 3 mm past the desk edge.
- 5 N at a straight fingertip gives about 8 MPa of bending in the strut, by hand formula for solid PETG.

## What it does not prove

- **Palm stiffness.** The foot holds a 5 mm stub instead of the long strut.
- **The tall print.** Here the clevis prints 5 to 30 mm above the bed without supports. In the palm it is 60 to 87 mm up and
  the plate has supports.
- Middle, ring and little knuckles, motor loads, sheath friction, glove or long-term wear.

## Rebuild

From `cad/personal`, with the project's Python environment:

```sh
python -m hardware.trials.trials          # STL, trials.step, manifest.json
python -m hardware.trials.check --slice   # all checks, report.json, plates/*.3mf without G-code (not in git)
python -m hardware.trials.preview         # preview.png
```
