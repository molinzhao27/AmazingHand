# Assist lines for the four long fingers

A second bend line per long finger, from the wrist window to the proximal link. It adds torque at the first knuckle only. The ten main lines, middle and fingertip links, spreading bases and thumb are unchanged.

**CAD only. Nothing here has been printed, sliced, threaded or loaded.**

![Palm, wrist seats and index link](preview.png)

## Numbers

| | Index | Middle | Ring | Little |
|---|---:|---:|---:|---:|
| Port x, z at the wrist, mm | -6.1, -3.6 | -2.7, -3.6 | 2.7, -3.6 | 6.1, -3.6 |
| Arm at the grip target, mm | 6.26 | 6.75 | 6.65 | 5.76 |
| Torque from 7 N at the hand, before friction, N mm | 43.8 | 47.3 | 46.6 | 40.3 |
| Pull from rest to the target, mm: assist / main | 0.39 / 2.11 | 1.04 / 3.13 | 1.19 / 2.85 | 0.22 / 0.27 |
| Pull from straight to fist, mm: assist / main | 8.80 / 18.83 | 9.67 / 21.45 | 9.05 / 19.55 | 8.02 / 16.07 |

Main pulls run through the guide centres. The [rounded path](../wear/README.md) is longer. Every preset is in [paths.json](paths.json), and the full stroke range is in [report.json](report.json).

**The two lines need a force-sharing splitter.** Their travel ratio changes with the pose, so two fixed drum radii on one shaft would slacken one line or overload the other.

## Path

1. The sheath stops at y = 8.7 in the palm heel. The braid leaves the heel over a 4 mm radius.
2. An eyelet under the fixed knuckle aims the braid across the spread axis. The remaining sideways arm is at most 0.3 mm, so 7 N adds at most about 2 N mm of spread torque.
3. With the finger near straight, the braid lies on the round tongue of the proximal link. Past about 20 to 30 degrees it lifts off.
4. It turns over a 1.2 mm radius lip into the link and ends at a knot in a side pocket.

## Fit it

1. Push four 2 mm PTFE sheaths through the adapter window to their stops. They end 11.2 mm further forward than the other ten.
2. Lay the clamp bar over them. Fit one M2 x 8 button screw through the 4.4 mm hole in the back of the heel. It only stops the sheaths backing out; line tension pushes them into their stops.
3. Thread each braid from the wrist, through the eyelet and lip, and out of the side pocket. Do this before the fingers sit side by side.
4. Tie the stopper, up to 3.2 mm across. Pass the tail through the angled hole in front of the pocket and pull the knot in. The tail keeps it there when the line is slack. Finish with a second knot or a drop of glue.

## Integrate

- [changes.json](changes.json) lists every part with `bone`, `op`, `stl` and, for unions and cuts, `target`. All STLs are watertight, in mm, in the assembled rest pose. They are **not** in print orientation.
- Unions and cuts on `palm_10` give the same solid in either order. `stl/palm_10_preview.stl` and `step/palm_10_assist.step` show the result. Do not merge the preview again.
- For any pose: `from hardware.assist.geometry import Assist`, then `Assist().routes(pose)`, `.state(pose)` for arms and `.pulls(pose)` for travel from rest.
- `step/assist_parts.step` holds the new and replaced parts.

## Checked

The [check](check.py) reads the parts back from `changes.json` and tests 176 poses: all design routes with the outside-thumb fist, rest to the grip, and each finger bent to 90 degrees at full spread.

- No rigid overlap, and the ten main lines pass the original test. The assist lines touch only their own link, where they should.
- The nearest main line, pulled tight on its real guides, stays at least 1.5 mm away centre to centre.
- The arm matches the change in line length.
- Sheaths pass the existing adapter and stand without overlap.
- Eyelets and lines stay at least 2.2 mm inside the target glove surface in all eight design poses.

## Open

- **The foam palm pads no longer fit.** At rest, 39 to 56 mm of each new line runs through the [current pads](../liner/README.md). They need new cut-outs before use.
- The smallest nominal wall is 0.5 mm, between the index lip slot and the main line's mouth. Slice it and print one index link first.
- 7 N is the requested tension at the hand. The index and little lines also turn about 40 to 55 degrees in the palm, so friction there needs a measurement. Knot, eyelet and lip strength are not calculated.
- Existing dynamics, cover, mass, slicing and passage reports still describe the ten-line hand.

## Rebuild

From `cad/personal`, with a finished hand build in `out/hardware`, or its folder in `HAND_CACHE`:

```sh
python -m hardware.assist.build     # about 20 s
python -m hardware.assist.check     # about 90 s on two processes, writes report.json
python -m hardware.assist.render    # preview.png
```
