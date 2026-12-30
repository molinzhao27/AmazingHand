# Spreading knuckles, four long fingers

One printed finger base per finger turns on a 2 mm steel dowel, 12 to 13 mm behind the MCP pin, about the
base frame's dorsal axis. One braided line pulls it outward, an elastic cord brings it back to a stop.
**Checked in CAD only. Nothing has been printed, loaded or cycled.**

```sh
cd cad/personal && python -m hardware.knuckles.check   # about 1 min; rewrites report.json and hardware.json
```

## How it works

From the back of the hand to the palm: top plate (fixed), tongue (base), round lower plate (fixed), curl line.

- **Pivot:** the dowel is pressed into both plates and turns in the tongue. The plates carry palm-to-back
  bending; an M2 screw in the top plate (`play_screw`) presses out the 0.2 mm gaps.
- **Curl line:** runs in open air under the lower plate and crosses the spread axis, so spreading barely
  changes its length. The elastic that straightens the finger is knotted in the base and turns with it.
- **Spread line and return cord:** same level as the curl line, on lugs 7 to 8 mm either side of the axis.
  Each is knotted in an open pocket on the palm side of its lug. The cord is pinched in the clevis by an M2
  screw (`return_clamp`) reached from the back of the hand.
- **Stops:** the tongue's rear edge meets the clevis wall, inner half at rest, outer half at full spread.

| | index | middle | ring | little |
|---|---|---|---|---|
| outward range, deg | 0..12.5 | 0..4 | 0..3 | 0..12 |
| stops touch at, deg | -0.5 / 13.0 | -0.5 / 4.5 | -0.5 / 3.5 | -0.5 / 12.5 |
| spread line pull, mm | 1.53 | 0.54 | 0.38 | 1.41 |
| spread arm, mm | 7.2 to 6.6 | 7.8 | 7.2 | 6.9 to 6.4 |
| curl line change over the range, mm | 0.029 | 0.003 | 0.002 | 0.026 |
| the same as this much MCP bend, deg | 0.36 | 0.03 | 0.02 | 0.37 |
| least return pull, N (weight + 10 N curl) | 1.4 | 1.4 | 1.1 | 0.9 |
| closest to the rest skin, mm | 1.7 | 3.3 | 3.5 | 2.3 |

The ranges copy the approved `spread` pose (12.5 / 3.9 / 2.3 / 11.8 deg from rest), rounded.

## `build(name)`

World personal-hand mm at rest, `q = 0`. Keys as agreed, with these details:

| key | detail |
|---|---|
| `axis`, `pivot` | rotate by `+q` right-handed about `axis` for outward on **every** finger. The sign for ring and little is already in `axis`; do not negate again |
| `fixed` | the clevis, one solid. Fuse it to the palm at its wristward end |
| `root` | 2 mm inside a 9 x 7 mm land. Braces up to 9 mm wide are fine; the lines enter 3.4 mm palmar of it |
| `moving` | `base` only; the carrier and the base are one part |
| `static_parts`, `metal` | empty: nothing else is printed, and no steel here moves with `q` |
| `static_metal` | `pivot_pin`, `return_clamp`, `play_screw` |
| `entry`, `paths(q)` | `flex` ends where it leaves the base for the MCP joint, `side` at its knot |
| `return_path(q)`, `frame` | extras: the return cord from clamp to knot, and the unchanged digit frame |

Phalanges and pin 0 attach as before, then turn with the base: `T = rotation(axis, pivot, q) @ frame`.

For the palm:

- Keep braces dorsal of the entries. The side entries are 7 to 8 mm either side of the root.
- Keep the back of the hand open over the dowel and both screws, and the front open: bases slide in from there.
- Leave the return cord's exit open too: it mirrors the side entry on the inner side.
- Clevises are 1.6 mm apart between middle and ring, and the ring clevis is 1.3 mm from the little base.

## Limits

- **Small pulls.** Middle and ring move on about half a millimetre of line. Stretch and knot seating are of
  the same order, so drive them stop to stop through a spring rather than by position.
- **Stops:** 0.1 mm of print error on a stop face shifts it by about 0.8 deg. File to suit.
- **Play:** without `play_screw` set, the gaps allow about 2.4 deg of tilt, near 4 to 5 mm at the fingertip.
- **Strength, hand calculation only:** 5 N across a straight fingertip gives up to 18 MPa in the base and
  15 MPa in the clevis, where it pulls the layers apart. This example excludes the palm. It gives no allowable load. Start with an unloaded trial and [test the rails](../stiffness/README.md) separately.
- **Return cord:** the pull above ignores friction. Set 2.5 to 3 N at rest. The cord has only 9 mm of free
  length and stretches a further 1.6 mm at full index spread, so its pull rises as the finger opens.
- **Not modelled:** friction, wear, creep of the cord, glove stiffness. Spread is outward only; fingers do not
  cross inward past rest.
- Wear shows at the dowel bore and the thrust faces. The dowel comes out from the palm side; the base is a
  1.6 to 2.6 cm3 reprint.
