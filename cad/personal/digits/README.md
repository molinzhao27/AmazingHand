# Tendon-driven digit core

Parametric finger or thumb: one flexor line, one elastic line, 2 mm steel pins, printed PLA/PETG.
**CAD-checked only. Nothing has been printed, loaded or cycled yet.**

![preview](bench/preview.png)

```python
from digit import build_digit, pose_digit, base_interface, base_pocket, skin_zone, tendon_report
parts = build_digit([44, 25, 22], [18, 16, 15], [14, 27, 9])  # dict[str, cadquery.Shape]
thumb = build_digit([32, 26], [21, 19], [10, 15])             # base, proximal, distal, pin0, pin1
posed = pose_digit(parts, [44, 25, 22], [14, 27, 9])
```

```sh
uv run --script check_digit.py            # index, pinky, middle, thumb: about 35 s
uv run --script build_bench.py --slice    # writes bench/; --slice needs Anycubic Slicer Next
```

## Interface (mm, digit frame: +Y distal, +X pinky, +Z dorsal, MCP pivot at origin)

All solids come out straight. `rest` does not alter them; use `pose_digit` (pinJ rides with the
proximal-side part of joint J). `screw_side=-1` moves the clamp-screw access to -X.
`base_interface(lengths, widths)` returns these for any size:

| | index | pinky 33/18/17 | thumb 32/26 |
|---|---|---|---|
| tab X (core width) | ±7.8 | ±6.3 | ±9.3 |
| tab Y | -16..-8 | -16..-8 | -16..-8 |
| tab Z | -6.41..6.71 | -5.12..5.42 | -7.70..8.00 |
| M2 holes, d2.2 through Z, at Y = -12 | X ±5.1 | X ±3.6 | X ±6.6 |
| flexor / elastic exit at Y = -16, X = 0 | Z ∓4.71 | Z ∓3.42 | Z ∓6.00 |
| pins (2 mm dowel) | 14, 12, 12 | 12, 10, 10 | 18, 16 |

- `base_pocket()` is the tool to cut from the palm. The pocket walls must carry the bending load;
  the two M2 bolts only stop the tab sliding out.
- The fork ears stand free from Y = -8 to the pivot. Keep the palm inside `skin_zone(L, W, "base")`.
- Trim every rigid cover with `skin_zone(L, W, part)`. 1.2 mm covers trimmed this way were clear at
  straight, rest, 50 % and full flexion.
- Covers need holes at the clamp screws (`clamp_screws_yz`) and over the pins, or must come off.
- The core tip ends 1.2 mm short of the physical tip. The palmar face is shaved 0.3 mm for printing.

Limits: core width >= 9.9 (outer >= 12.3), widths must not grow distally, and segments too short for
their bevels raise `ValueError`. Ranges: 90/100/75 deg, thumb 75/85 (`flex_max=` changes them). Hard
stops sit 1 deg outside the range at both ends. There is no abduction joint; splay belongs in the palm.

## Build

1. Print the STLs as exported (palmar side down): 0.16 mm layers, 4 walls, 40 % infill, 3 mm brim, no
   supports. If the round underside of a tongue sags, add bed-only supports there. PETG suits the ears best.
2. Print `pin_fit_coupon.stl` first (1 to 5 notches = 1.9 to 2.3 mm). Ears need a firm push fit, the
   tongue must spin freely. CAD is 2.0 / 2.2; adjust `PIN_PRESS_D` / `PIN_RUN_D`, or ream.
3. Deburr the line mouths, then press the pins centred. Fit pin0 before the base goes into the palm.
4. Flexor: 0.5 mm braided line, forearm to fingertip, ending in a crimp or knot with a washer (at most
   3.2 mm across) in the distal palmar pocket.
5. Elastic: cord up to 1.2 mm through the dorsal tunnel, blind end in the distal part. An M2x4 set screw in each
   segment pinches it, so each joint is tensioned separately, tip first. The MCP span ends in a knot in
   the base's rear seat, or runs on to an adjustable anchor in the forearm.

## Rest curve

The elastic pulls straight and the flexor pulls closed, so **the curve only exists while the flexor is
under tension**; slack, the finger goes straight. `tendon_report()` gives the frictionless numbers.
Index with 2 N on the flexor:

| joint | rest | elastic tension needed | least stiffness | flexor travel, rest / full |
|---|---|---|---|---|
| MCP | 14 deg | 2.4 N | 0.23 N/mm | 1.2 / 9.6 mm |
| PIP | 27 deg | 2.8 N | 0.31 N/mm | 2.1 / 9.3 mm |
| DIP | 9 deg | 2.4 N | 0.79 N/mm | 0.6 / 5.3 mm |

Full index closure takes 24.2 mm of line. Below the least stiffness a joint snaps shut instead of
holding its angle (constant flexor tension assumed). Soft 1 mm silicone cord is probably too weak: weigh
the pull of the real cord. Friction, skin stiffness and gravity are ignored, and gravity is not small at
the MCP, so tune the screws on the bench with the covers on.

## Bench test

Hold the tab in a vice, hang weights on the flexor. Check in order: free swing with no lines; return to
straight from full flexion; rest angles at 2 N; then 200 cycles, looking at line fraying at the tunnel
mouths, pin walk-out and ear cracks. Do not load the fingertip hard until the ears have passed that.

`check_digit.py` covers part overlap (whole digit at 6 poses, each joint every 5 deg), hard stops, flexor
clearance across each joint, pin grip, widths and closed meshes. It does not cover strength, wear,
friction, print tolerance or the elastic's path.
