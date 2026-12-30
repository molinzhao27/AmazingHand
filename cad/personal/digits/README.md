# Tendon-driven digit core

Parametric finger or thumb: one flexor line, one elastic line, 2 mm steel pins, printed PLA/PETG.
**CAD-checked only. Nothing has been printed, loaded or cycled yet.**

![preview](bench/preview.png)

```python
from digit import build_digit, pose_digit, base_interface, base_pocket, skin_zone, tendon_report
L, W, rest = [46.0645, 25.2408, 24.6098], [15.6, 15.15, 14.7], [28, 29, 12]  # the hand's index
parts = build_digit(L, W, rest, screw_side=-1)     # dict[str, cadquery.Shape]
thumb = build_digit([32, 26], [21, 19], [10, 15])  # base, proximal, distal, pin0, pin1
posed = pose_digit(parts, L, rest)
```

```sh
python build_bench.py                     # writes bench/ (repo .venv, or uv run --script)
python ../mechanism.py index              # motion check of the hand's real index, about 25 s
uv run --script check_digit.py            # same check on four generic sizes, about 35 s
```

## Bench files

`bench/` is the index finger of the assembled hand, not a sample size. `build_bench.py` reads lengths,
widths and angles from `../mechanism.py` and puts the clamp screws on -X, as `../build_hand.py` does.

| file | content |
|---|---|
| `index_{base,proximal,middle,distal}.stl` | print these; same triangles as `../assembly/stl/index_*.stl` |
| `pin_fit_coupon.stl` | pin hole test piece |
| `index_straight.step`, `index_rest.step` | 4 printed parts + 3 pins, joints at 0/0/0 and 28/29/12 deg |
| `report.json` | sizes, angles, mesh and STEP checks, tendon numbers |

The build stops if an STL is open or differs from the hand's, or if a reopened STEP has a missing,
invalid or changed solid. After a design change run `build_hand.py` first. This is the bare core: no
covers and no TPU fingertip caps. `--slice` is a PLA-only check in Anycubic Slicer Next.

### Why the first joint reads 10 deg more than the hand

| deg | MCP | PIP | DIP |
|---|---|---|---|
| rest, on the bench (tab = 0) | **28** | 29 | 12 |
| rest, in the hand (palm = 0) | **18** | 29 | 12 |
| curl, on the bench | **50** | 56 | 30 |
| curl, in the hand | **40** | 56 | 30 |

The palm holds the index tab pitched 10 deg about the MCP pin: its joint end points up, its rear end
dips into the palm so the M2 nuts stay under the skin. The pin does not move, and the finger must still
point the same way, so the MCP bends 10 deg more relative to its tab. PIP and DIP are measured between
phalanges and do not change.

- To see the hand's pose on the bench, clamp the tab with its joint end tilted up 10 deg.
- MCP straight on the bench (0) is 10 deg of extension past straight in the hand; the 90 deg limit is 80.
- Use the bench angles for tendon travel, the rest tuning below and any joint command on this part.

## Interface (mm, digit frame: +Y distal, +X pinky, +Z dorsal, MCP pivot at origin)

All solids come out straight. `rest` does not alter them; use `pose_digit` (pinJ rides with the
proximal-side part of joint J). `screw_side=-1` moves the clamp-screw access to -X.
`base_interface(lengths, widths)` returns these for any size:

| | index (bench) | example 33/18/17 | example thumb 32/26 |
|---|---|---|---|
| tab X (core width) | ±6.6 | ±6.3 | ±9.3 |
| tab Y | -16..-8 | -16..-8 | -16..-8 |
| tab Z | -5.38..5.68 | -5.12..5.42 | -7.70..8.00 |
| M2 holes, d2.2 through Z, at Y = -12 | X ±3.9 | X ±3.6 | X ±6.6 |
| flexor / elastic exit at Y = -16, X = 0 | Z ∓3.68 | Z ∓3.42 | Z ∓6.00 |
| pins (2 mm dowel) | 12, 12, 12 | 12, 10, 10 | 18, 16 |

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
| MCP | 28 deg | 2.8 N | 0.29 N/mm | 2.0 / 7.5 mm |
| PIP | 29 deg | 2.9 N | 0.35 N/mm | 2.0 / 8.5 mm |
| DIP | 12 deg | 2.5 N | 0.33 N/mm | 0.7 / 5.1 mm |

Closing the index from straight to its limits takes 21.0 mm of line; the hand's rest to curl takes 5.4 mm. Below the least stiffness a joint snaps shut instead of
holding its angle (constant flexor tension assumed). Soft 1 mm silicone cord is probably too weak: weigh
the pull of the real cord. Friction, skin stiffness and gravity are ignored, and gravity is not small at
the MCP, so tune the screws on the bench with the covers on.

## Bench test

Hold the tab in a vice, hang weights on the flexor. Check in order: free swing with no lines; return to
straight from full flexion; rest angles at 2 N (28/29/12 from the tab); then 200 cycles, looking at line fraying at the tunnel
mouths, pin walk-out and ear cracks. Do not load the fingertip hard until the ears have passed that.

`check_digit.py` covers part overlap (whole digit at 6 poses, each joint every 5 deg), hard stops, flexor
clearance across each joint, pin grip, widths and closed meshes. It does not cover strength, wear,
friction, print tolerance or the elastic's path.
