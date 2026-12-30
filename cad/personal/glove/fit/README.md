# Index glove fit: how loose, and what to try first

**Short answer.** The sewn glove is about **19 mm** too big around for the bare index core, not 23. The earlier 42 against 65 mm compared the core's shaft with the glove at the finger web. At the same station it is 41.5 against 61.9 mm.
**Try a cheap seamless white glove on the bare index first.** Add the small lining below only if the shaft looks thin or the cloth folds there.

CAD measurements only. Nothing has been printed, worn or powered, and no cloth was measured. The approved shape, cores, pose and glove pattern are unchanged.

## Girths at matching stations

Halfway from the finger web to the middle joint (PIP), square to the bone, in mm. The thumb is taken halfway along its first free bone.

| | from tip | bare core | rest shape | spread shape | sewn glove | slack on core | glove at the web |
|---|---|---|---|---|---|---|---|
| index | 64.7 | 41.5 | 63.1 | 62.8 | 61.9 | **18.9** | 64.5 |
| middle | 71.7 | 46.1 | 62.0 | 62.0 | 60.0 | **12.4** | 62.7 |
| ring | 64.8 | 42.9 | 57.3 | 58.0 | 57.0 | **12.5** | 59.4 |
| little | 47.6 | 37.1 | 49.4 | 49.6 | 50.8 | **12.1** | 52.5 |
| thumb | 43.8 | 41.7 | 61.8 | 62.1 | 69.2 | **25.9** | n/a |

- **Bare core** is a tape-measure girth: it bridges the clamp-screw hole. Following that hole on the index would read 54.2 instead of 41.6 mm.
- **Sewn glove** is the unstretched stitch line at `girth_scale` 0.95. **Slack** is its inner girth (0.5 mm cloth assumed, as in the pattern) minus the bare core.
- Quarter and three-quarter stations are in [report.json](report.json). Index slack runs from 19.9 to 17.8 mm along the shaft.

**Why the numbers differ**

- The glove was sized to the approved outer shape, not to the core. On that shape it is slightly small, as intended (index 1.8 % at mid-shaft).
- The core is slim to leave room for joints and cloth. On the index that room averages 3.4 mm all round.
- The index has more slack than the other fingers because its core is as slim as the thumb's, inside the widest finger shape.
- The thumb pattern is a plain cone that widens towards the palm, so it is also loose on the approved shape (about 6 mm).
- **Ring:** shortening took 3 mm off its length and nothing off its widths. The table uses the shortened bone (45.8 mm, was 47.2). Using the old length would change either girth by less than 0.3 mm.

## Step 1: seamless glove, no lining

Start with the separate bench index, by hand, no motor.

1. Lay the glove flat and unstretched. Measure the index finger's width 65 mm from its tip and double it.
2. Compare. These widths are arithmetic for 0.5 mm cloth, not a promise about any glove:

| Flat width | Meaning at mid-shaft |
|---|---|
| under 21.5 mm | cloth must stretch even on the bare core |
| 21.5 to 26 mm | loose on the bare core, stretched over the lined one |
| over 26 mm | loose even with the lining; try a smaller glove first |

3. Ease it on from the tip. The fingertip must reach the end with no fold under the pad.
4. Bend each joint fully by hand 20 times. It must open as freely as it did bare, with no cloth caught in a joint.
5. Look from the side and the back. If it is smooth and looks right, stop here: **no lining**.

If it drags or catches, change the glove. A lining will not fix that.

## Step 2: removable lining, only if needed

One strip of plain soft white knit, the same white as the glove, on the proximal shaft only. Print [strips.svg](strips.svg) at 100 % for the template and a girth tape.

| | Start with |
|---|---|
| Length along the finger | **15 mm**, from 10 to 25 mm behind the PIP pin (21 to 36 mm from the knuckle pin) |
| Width around it | **41 mm**, leaving a 5 mm open gap over the clamp screw on the thumb side |
| Thickness | **1.5 mm in total**, layers included, measured on your cloth |

Hold it with two loose stitches of white thread across the gap, one each side of the screw, not over it. Snip them to remove it. No glue. Wrap the girth tape around the finished lining: about 51 mm is right; above 51 it is too thick.

| CAD check, 1.5 mm lining | Result |
|---|---|
| Middle link, PIP from -1 to 101° | 3.5 mm clear (2 mm wanted: two cloth layers + 1) |
| Fingertip link, PIP and DIP to full bend | 13.5 mm |
| Palm and finger base, knuckle from -1 to 91° | 14.0 mm |
| Other digits, resting to curled pose | 8.4 mm |
| Pins | 9.1 mm |
| Tendon tunnels | closed wall under the whole strip; both tunnel ends left uncovered |
| Room left for cloth inside the approved shape | 1.2 mm at rest, 0.8 mm curled |
| Clamp screw, glove off | straight 3 mm path, 32 mm long, clear of every other part at rest |

- **Do not go to 2 mm.** Only 0.3 mm would remain for cloth in the curled hand, at the web end of the strip.
- **It will not reach the approved girth.** Cloth lying on the lining gives about 54 mm around, or 17 mm average width. The approved shape is 63 mm, or 20 mm. On the bare core it would be about 14 mm.
- **It will not make the sewn glove fit.** About 9 mm of slack would remain at mid-shaft. Judge that glove by its own test finger.
- **Nothing on the other parts.** Joints, creases, tunnel ends and the whole fingertip stay bare. The middle link has only about 8 mm between its joint limits, with its own clamp screw there.
- **Do not copy it to the other digits.** At its tightest the gap between core and shape is 0.7 mm on the middle finger, 0.5 on the ring and little fingers and 1.3 on the thumb, before any cloth.

After fitting it, repeat the 20 bends, then compare with the bare finger. Remove the lining if the rest position changes, a joint opens less freely, or the strip creeps towards a joint.

## Reproduce

```sh
/Users/molin/AmazingHand/.venv/bin/python measure_fit.py    # about 15 s; rewrites report.json and strips.svg
```

It reads the committed `models/`, `assembly/stl/` and glove files. It stops if the viewer cores differ from the print STLs (now within 0.001 mm in size and 0.01 % in volume), if `glove/out` does not come from the current input, or if the 1.5 mm lining breaks a limit.

## Limits

- Cloth stretch, friction, wrinkling, compression and seam bulk are not modelled. A clear gap in CAD does not show that a joint will open under its spring.
- The lining is a rigid, even 1.5 mm layer here. Real knit bulges at cut edges, and the thread is not modelled.
- Clearances come from points 0.35 mm apart and joint steps of 5° (DIP 15°), so they can read slightly high.
- The model's screw path only shows room for a straight tool. The hex key and the real screw were not tried.
- Printed sizes will vary. Measure the real shaft with the girth tape first: bare, it should read about 41.5 mm.
