# Thumb load seat at 36 deg

A bottle in the [body grip](../target.json) pushes the thumb outward, past 36 deg. These parts stop it there with plastic
on plastic, into the side of the heel. **CAD and calculation only: nothing printed, loaded or cycled. No load rating.**

![Parts, rest, seated](preview.png)

Orange: added to the palm. Blue: replacement `thumb_carrier`. The carrier's blunt ridge settles into a shallow V.

| | |
|---|---|
| Faces meet | 36.25 deg, 0.04 mm after the 36 deg pose. Free swing before that is unchanged |
| Direction | One way. It holds the thumb from going further out. The line or elastic still brings it back |
| Rest stop, axis, dowel, lines, ten motions | unchanged |
| Contact area, outboard + inboard flank | 31 + 36 mm2 |
| Added plastic | 1.1 cm3 on the palm, 0.2 cm3 on the carrier |
| Outer shape | inside the approved 199 mm surface in all eight poses |

**Why a V.** The bottle does not only open the hinge. It also twists the thumb about its own bone, about 0.45 N m at the
upper load, and the flexor pulls to one side. The load lands 4 mm outboard. The outboard flank faces it squarely, so the 3 mm dowel does not have to hold the twist alone.

## Screen, 0.65 to 0.85 N m about the dowel

That is 11 to 14 N from the bottle near the thumb's end joint, and 29 to 38 N in the flexor to hold the thumb closed on it.

| at 0.85 N m | bottle on thumb | hardest direction |
|---|---|---|
| Force on the outboard flank | 84 N | 119 N |
| Mean / peak pressure there | 2.7 / 13 MPa | 3.8 / 31 MPa |
| Dowel in the ears | 3.9 MPa | 5.4 MPa |
| Dowel edge in the tongue, peak | 23 MPa | 41 MPa |
| Palm, tension across layers | 13.7 MPa | 19.6 MPa |
| Carrier, tension across layers | 13.9 MPa | 23.5 MPa |
| Thumb pad moves | 1.8 mm | 3.5 mm |

"Hardest" is friction 0.3 pushing the thumb toward the top of the bottle. The bottle's weight drags it the other way.
For the opening moment alone, the present palm reaches 26 MPa across layers at its 6 x 5 mm neck, the new one 6.5.

- Rigid bodies on springs with an assumed stiffness, then linear voxel stress with assumed PETG. Peaks sit at sharp corners and depend on the 0.7 mm cubes. Compare designs with them, do not rate a part.
- The stress runs assume **6 walls (2.5 mm)**. Print both parts that way.
- Creep, layer defects, repeated loading, drops and heat are not covered.

## Print and fit

- [`print/`](print/) is in print orientation: carrier socket mouth down without supports, palm wrist down with tree supports under the thumb as before. Keep supports out of the V and the elastic's channel. **Not sliced yet.**
- Try the seat before loading: swing to 36 deg by hand. Both flanks should mark evenly with pencil or marking film. File the carrier's ridge, not the palm.
- 0.1 mm of extra plastic on the faces moves the stop by about 0.6 deg. If the thumb no longer reaches 36 deg, file it. If it passes 37, reprint.
- Optional: a 3 x 6 x 0.2 mm steel shim ring on the dowel, on the inboard side of the tongue. It halves the twist to 0.7 deg and pad movement drops to 1.3 mm.
- Assembly order is unchanged. Dowel, 12 mm jaw, screws, line stopper and both elastic holes stay reachable.

## For the integrator

[`changes.json`](changes.json): solids in the assembled rest frame, mm, paths relative to that file. Apply in file order.

1. Replace `thumb_carrier` (bone 13).
2. On `palm_10` (bone 0): union `thumb_seat_support`, **then** subtract the trough and both rims. The other order fills the V.

`stl/palm_10_with_seat.stl` and its STEP are the finished result, for direct replacement or comparison (0.1 mm3 apart).
Joint limits, tendon paths and `interfaces.json` do not change. The palm hash in [stiffness](../../stiffness/README.md) does.
Another grip part that changes the fork, the heel's thumb side or the index line needs this check again.

## Gaps

- Downstream is not checked: thumb base tab and its M2 screws, links, 2 mm pins, flexor stopper, line drive and wrist fitting.
- **The seat does not hold MCP and IP bend.** The flexor has to stay pulled for that, with 29 to 38 N by this estimate.
- The faces close 1.9 mm under the approved glove surface. The [liner study](../../liner/README.md) had 2.9 mm of sag room at the present hinge, by its own measure. A loose exam glove could be caught. Check with the real glove before any load.
- The foam pad now clears the carrier by 2.27 mm, was 2.55. Its own limit is 2. Clearance of `thumb_side` to the palm is 0.42 mm, was 0.60. The tightest place on that line is still the carrier, 0.24.

## Rebuild

From `cad/personal`. A worktree without `out/` reads the main checkout's cache, or set `HAND_OUT`.

```sh
python -m hardware.grip.thumb.build        # parts, about 20 s
python -m hardware.grip.thumb.check        # 95 poses, lines, glove, assembly, loads, stress: about 75 s on two cores
python -m pytest hardware/grip/thumb/test_seat.py -q
python -m hardware.grip.thumb.draw
```

[seat.py](seat.py) geometry, [loads.py](loads.py) contact, [strength.py](strength.py) stress, [report.json](report.json) results.
