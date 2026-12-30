# Bench wrist and desk stand

A removable wrist fitting that holds all ten sheath ends, and a stand that carries the whole hand above a desk. It uses no arm parts.

**Checked in CAD and in the slicer. Nothing here has been printed, assembled or loaded.**

![Hand on the stand, and the fitting from behind](preview.png)

## Print

PETG, 0.4 mm nozzle, 0.16 mm layers, 4 walls, 40 % infill, 3 mm brim, **no supports**. The STLs already lie the right way up.

| Part | Qty | Size on the bed, mm | Sliced each | Time each |
|---|---|---|---|---|
| [port_coupon](stl/port_coupon.stl) + one cap | 1 | 15.5 x 33.2 x 20 | 8.2 g together | 40 min |
| [sheath_adapter](stl/sheath_adapter.stl) | 1 | 57 x 33.2 x 20 | 21.9 g | 1 h 25 min |
| [sheath_cap](stl/sheath_cap.stl) | 2 | 6.5 x 33.2 x 11.6 | 1.9 g | 16 min |
| [stand_upright](stl/stand_upright.stl) | 1 | 66 x 139.4 x 12 | 46.7 g | 2 h |
| [stand_base](stl/stand_base.stl) | 1 | 120 x 144 x 30 | 90.7 g | 3 h 40 min |

**Print the coupon and one cap first.** It is one side of the adapter, with five ports. The cap is one of the two you need.

1. Push the sheath into each port. It should slide in by hand and stop 17.5 mm from the rear face. If it is tight, run a 2.3 mm drill through by hand, no deeper than 17.5 mm.
2. Pass the 0.5 mm line through. If a small hole closed up, clear it with a 1.2 mm drill.
3. Fit the cap and pull each sheath. It should not slide, and the line should still run freely. Change `SQUEEZE` in `bench.py` if it slips or pinches.

## Hardware

| Use | Part | Qty |
|---|---|---|
| Adapter to palm | M3x10 button head | 4 |
| Caps to adapter | M3x10 button head | 4 |
| Adapter to stand | M3x20 (M3x16 or M3x25 also fit) | 4 |
| Upright to base | M3x25 | 2 |
| Upright to base | plain M3 nut, 5.5 mm across flats | 2 |
| Base to desk | two clamps, or four 4 mm wood screws | |
| Line guides | 2 mm OD, 1 mm ID sheath | 10 |

All other M3 screws cut their own thread in 2.62 mm pilots, so tighten them gently.

## Assemble

1. Push the sheaths and lines through the adapter from behind, then take the lines through the matching palm ports.
2. Screw the adapter to the palm with four M3x10 from behind. They reach 7.0 mm into the 8.6 mm pilots.
3. Seat each sheath against its stop. Fit the caps until they touch the adapter all along.
4. Bolt the upright into the base with the nuts at the back, then clamp the base to the desk.
5. Hold the adapter against the upright and fit the four long screws from behind.

The adapter and its caps are symmetrical, so they cannot go on the wrong way round. The hand can sit palm down, palm up, thumb up or thumb down on the same four screws.

To take the hand off:

- **With the adapter:** remove the four long screws. Palm up or down, the sheaths lift straight out of the stand. With the thumb up or down, five of them stay between the two arms, so avoid that position if the far ends are already fixed.
- **Without the adapter:** remove the four palm screws. They can be reached with everything else in place. The lines still run through the adapter, so free their ends first.

## Interface

![Dimensions](interface.svg)

Hand frame in mm: +X little side, +Y towards the fingertips, +Z back of the hand, wrist face at y = 0.

| Feature | Value |
|---|---|
| Palm face | y = 0, outline 57 x 25.8, corners R7.2 |
| Palm screws | x = ±18, z = ±8, head seat at y = -3 |
| Ports | x = ±24, z = -7.2, -3.6, 0, 3.6, 7.2 |
| Sheath seat, stop, line hole | 2.3 bore, stop at y = -2.5, 1.2 hole |
| Clamp zone | y = -19.8 to -8.2, sheath pressed from 2.0 to 1.75 |
| Window | 16.4 x 12.4 through adapter and stand |
| Rear face | y = -20, 48 x 33.2 plus the caps, 61 wide in total |
| Rear screws | 20 mm square pattern, M3 pilots 2.62 x 16.5 deep |
| Hand axis | 131 above the desk |

Ports are numbered from the palm side to the back: T1 to T5 on the thumb side, L1 to L5 on the little side. The V2 arm can pick up the rear face and its square pattern, or replace the adapter and use the palm pattern directly.

[manifest.json](manifest.json) lists each STL with its matrix into the hand frame, its volume and its solid mass. [hand_bench.step](step/hand_bench.step) is the assembly in the same frame.

## Checked

[check_report.json](check_report.json) has the numbers.

- No overlap with the real `palm.py` solid, and 1075 mm² of contact with it.
- All ten lines pass adapter and heel, and all ten sheaths meet a full stop 2.5 mm thick.
- Every screw has a straight 5.7 mm tool path with sheaths, caps and stand in place, in all four hand positions.
- Sheaths can leave the rear face in any direction at 40 mm radius with at least 5 mm to the stand.
- Rest, curl and spread stay at least 32 mm above the base plate in all four positions. Straight fingers pointing down leave about 13 mm.
- The thinnest wall is 0.89 mm, beside the cap screw pilots. Between sheaths it is 1.3 mm.
- Every part slices without supports and nothing starts in mid air.

## Limits

- The ten-line [open palm](../assembly/stl/palm_10.stl) clears all ten approaches. The older five-line palm blocks four at its struts. Follow the [port map](../assembly/hand_10.json) and check that the moving lines slide freely before tensioning them.
- **Sheath ends:** the stop carries about 2.0 mm² of sheath. That is 7.5 MPa at 15 N and 20 MPa at 40 N, enough for plain PTFE to creep. Cut the ends square, and add metal end ferrules for high loads. A ferrule must stay under 2.3 mm outside.
- **Grip** of the clamp on slippery PTFE is untested. It only resists pulling out. Line tension pushes the sheath into its stop.
- **Bends:** keep sheaths at 40 mm radius or more, a working value to confirm with the real sheath. Support the bundle near hand height so it does not hang from the caps.
- **The stand has no load rating.** By simple beam bending, 10 N at the fingertips gives about 7 MPa in its arms. Clamp it before pulling lines. Unclamped, it only balances the resting hand (assumed 200 g).
- The hand surfaces are smooth outer shapes in three poses. Glove, bus plug and drives are not included.

## Rebuild

Build the ten-line hand first. Use the project's Python environment from this folder.

```sh
python bench.py                 # STL, STEP, manifest
python check_bench.py           # geometry checks, writes nothing
python check_bench.py --slice   # adds slicing, writes check_report.json
python make_images.py           # interface.svg, preview.png
```
