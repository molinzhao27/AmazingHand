# Wide-span thumb hinge (study)

A variant of `hardware/thumb` that also swings back to open the hand. **CAD only: not printed, loaded or cycled.**
Approved rest and curl are unchanged. The fist stays outside but wraps with a straighter thumb.
The full photographed spread is not reachable together with that fist.

```python
from hardware.thumb_span.module import build   # same keys as hardware.thumb.module.build
```
```sh
.venv/bin/python cad/personal/hardware/thumb_span/check.py   # 12 checks, about 50 s, writes report.json
.venv/bin/python cad/personal/hardware/thumb_span/study.py   # the axis table below, about 10 s
```

## Result

| | approved | this variant |
|---|---|---|
| Axis | (-0.874, -0.470, -0.127) | (-0.772, -0.566, -0.291), 12 deg away |
| Hinge centre | (-35.9, 20.1, -5.5) | (-34.9, 19.2, -7.1), 2.1 mm away |
| Travel | 0 to 36 deg | **-21.5 to 40 deg**, 0 = same rest |
| Open tip, target (-86, 111, -22) | (-57, 116, -51) | **(-74, 121, -15)** |
| Open error at MCP / IP / tip | 23 / 33 / 41 mm | **10 / 14 / 17 mm** |
| Fist: swing, MCP, IP | 32, 27, 39 | 37, 13, 25 |
| Fist outline gap, index / middle | 0.37 / 1.66 mm | 0.32 / 2.79 mm |
| Pad facing the fingers (1 = square on) | 0.47 | 0.46 |
| Opposition line, whole travel | 4.9 mm | 8.0 mm, 9.36 with 1.33 stretch and slack (limit 9.4) |
| Elastic stretch over the travel | 3.5 mm | 6.3 mm, 34 % of an 18.5 mm span |

Printed links, thumb base, pin, screws, line lanes and actuator count are the same. `fixed` and `carrier` are new prints,
and the palm must be reprinted because the fork is part of it.

## Why not further open

One hinge has to serve both ends. Tilting it more improves the spread and turns the thumb onto its side in the fist.

| phi, psi | tip error, open | fist gap index / middle | pad facing | |
|---|---|---|---|---|
| 8, 0 | 24 mm | 0.37 / 1.66 | 0.47 | approved axis, only the stop moved to -19 |
| **20, -3** | **17 mm** | 0.32 / 2.79 | 0.46 | chosen |
| 24, -3 | 15 mm | 0.34 / 1.94 | 0.38 | |
| 28, 0 | 12 mm | 0.34 / 0.84 | 0.26 | |
| 32, 0 | 9 mm | -0.59 / -1.77 | 0.17 | no outside fist up to 40 deg |
| 45, 5 | 3 mm | -3.4 / -7.3 | -0.15 | matches the photo, no fist |

Phi and psi roll and tip the axis about the metacarpal. An exploratory search that also moved the axis up to 6 mm sideways
gained only 1 to 2 mm at the tip (not in `study.py`), so the axis still passes through the CMC.

## What gets worse

- **Rest is no longer passive.** The elastic now pulls to the open stop, so the opposition line must hold rest: about 2 to 3 N,
  and 4 to 7 N at full swing. Assumes 1 N per strand when open and 0.2 to 0.5 N/mm; friction and gravity are left out.
- **Slack line = open thumb.** Unwrap the thumb before releasing the line in a fist, or it is dragged into the fingers.
- The middle finger is held less closely, by 1.1 mm.
- The side line has only 0.04 mm left in the 9.4 mm limit. Measure real slack before relying on the last degrees.
- `thumb_flex` now passes `middle_side` at 1.95 mm (2.09 before) and `index_flex` at 2.87 mm.

## Checked

Full travel against the real fused palm, both stops, both thumb lines, elastic, skin depth at rest, ten line routes, and
rest > open > clear > folded > fist plus rest > curl. Cores stay at least 3 mm apart (search cut-off). A fist without the swing does collide,
as it should. The palm is one valid solid and survives STEP export.

Not checked: glove cloth in the open pose, strength at the new angle, slicing, friction, and the desk, trial and dynamics folders.

## To adopt it

1. In `hardware/parts.py` `prepare()` and `hardware/build.py` `step_palm()`, import from `.thumb_span.module`. `trials/check.py` also imports the old hinge.
2. In `poses.py` `presets()`, set the thumb in `spread` to `[limits[0], 0, 0]`. It uses 0 today, so the hand would not open.
3. Rebuild with `python -m hardware.build`, which updates `interfaces.json`.
4. Reset the thumb side spool: it pays out 2.7 mm from rest to open and pulls in 5.4 mm to full swing.
