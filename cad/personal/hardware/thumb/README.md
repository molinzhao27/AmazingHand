# Thumb opposition hinge

This section describes the isolated module. Use the assembled [motion sequence](../assembly/postures.json) for the current outside-thumb fist. The wider [thumb swing](../thumb_span/README.md) is a separate, unselected study.

One extra joint at the thumb CMC. Pulling its line swings the thumb out so it can close **outside** a fist; elastic brings
it back to the grip position. **CAD only: nothing here has been printed, loaded or cycled.**

```python
from hardware.thumb.module import build   # cad/personal on sys.path
part = build("thumb")                     # solids and points in the hand frame at rest, q = 0
```
```sh
.venv/bin/python cad/personal/hardware/thumb/check.py [--stl DIR]   # about 50 s, exits 1 on a failure
```

## Result

| | |
|---|---|
| Axis, positive q moves the thumb out | (-0.8736, -0.4698, -0.1271), square to the first metacarpal |
| Hinge centre | (-35.905, 20.111, -5.453), on the axis through the old CMC, 9.8 mm outboard |
| Travel | 0 to 36 deg. Hard stops at -0.25 and +37 |
| Rest | thumb frames unchanged; the 0.25 deg gap is about 0.4 mm at the tip |
| Fist | q 28, thumb MCP 34 from its tab (46 in the hand), IP 64 |
| Fingers in that fist | index 80/100/60, middle 85/100/55 in the hand |
| Thumb tip in that fist | x = 8.4, past the middle finger; core gaps 2.6 (index) and 2.5 mm (middle) |
| Bare cores nearly touching | q 26, MCP 36, IP 63: gaps 0.7 and 0.8 mm |
| Same thumb angles without the swing | 5 mm inside the fingers |

Below q = 26 the search found no pose with the thumb outside both fingers. From 28 up there is room for covers.
**Order matters:** swing out, fold the fingers, then wrap the thumb. Smallest gap on that path is 1.8 mm, while the fingers fold.

## Lines

| line | wrist lane | moment arm | travel, 0 to 36 |
|---|---|---|---|
| opposition (`side`) | **-7.2** | 7.5 to 7.9 mm | 4.9 mm, 3.8 at the fist |
| flexor (`flex`) | **+7.2** | -0.7 to +0.8 mm | 0.14 mm in total |
| elastic, two strands | none | 5.6 mm | 3.5 mm stretch on a 23.5 mm span |

**The lanes are the reverse of the first plan.** With `flex` on -7.2 and `side` on +7.2 or +3.6 the two lines cross 0.1 mm apart
and turn about 180 and 140 deg. As listed they stay 7.8 mm apart and turn 76 and 60 deg (92 at full swing). `flex` on +3.6
also works, 81 deg.

The flexor crosses the pin axis in open air beside the hinge, so the two motions barely affect each other.

## What the palm has to provide

- A strut to `root`, on the 6 x 5 mm land. The fork overlaps the present heel's square corner by 3 mm3, so it can grow from there.
- No old thumb socket or its two struts.
- **A free path for `flex`.** The present index strut covers the +7.2 and +3.6 lanes at x = -24. Move it or cut a channel from
  the lane to `entry["flex"]`. The fork also sits 0.05 mm from that strut.
- The present straight index and middle lines pass 2.0 and 2.3 mm from this module. Recheck if they move.

## Parts

Printed PETG: `fixed` (part of the palm), `carrier`, and the thumb `base` from `digit.py`, unchanged.
Hardware: one 3 x 10 mm smooth dowel, two M2 x 16 with nuts, one M2 x 4 set screw, 1.2 mm elastic cord (about 80 mm),
0.5 mm braid, one washer up to 3.2 mm. The thumb's own pins and elastic are extra.

Print the carrier with the socket mouth down (`--stl` does this). Anycubic Slicer Next, Kobra X, 0.16 mm PETG, 4 walls, 40 %:
52 min, 6.3 g, no supports, one 4 mm overhang inside the socket. `fixed` prints with the palm and needs its tree supports
under the rear face, about 200 mm2.

## Assembly

1. Try the dowel first: firm in the fork (3.0 in CAD), free in the tongue (3.2). Ream if needed.
2. Finish the thumb with its base, pins and elastic, outside the carrier.
3. Put the tongue in the fork and press the dowel in from the outer side.
4. Once the four long fingers are pinned, slide the thumb base into the socket. Fit the two M2×16 screws
   from the palm side with plain nuts on the back. Keep the bend line out of the hinge during assembly.
5. Run the opposition line through its eyelet into the palmar pocket. Knot it behind the washer.
6. Push both ends of the elastic from the rear through the two web holes, over the tongue and out of the dorsal window. Pull
   evenly and pinch them with the set screw. Use a wire loop at the inner hole.
7. With all pins and clamps in place, thread the five bend lines last. Feed from the thumb tip through the
   base, carrier tube, fixed fork eyelet and heel. See the [assembly order](../access/README.md).

## Limits

- **Opposition is weak.** 20 N on the line gives roughly 1 N at the thumb tip.
- The elastic needs at least 0.7 N per strand to hold up the thumb, before any friction. Aim for about 2 N and measure.
- Hand estimate for 5 N sideways at the tip: 12 MPa in the tongue, across the layers, and 8 MPa under the dowel. This estimate is no rating. Keep loads off the stops and check the hinge unloaded first.
- The rest stop has no adjustment. Shim or file its two dorsal faces.
- Line friction, wear, creep, print tolerance and the glove around the moving thumb are not checked.
- Fist gaps use convex hulls of the cores, index and middle only. The new finger modules need their own check.
