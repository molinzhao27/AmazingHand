# One weight per digit, at the drum limits

An extra comparison for the [free-weight audit](../study/HANGER_AUDIT.md), defect 1. **Calculation only. It approves no load and no powered use.**

## Answer

**At the audit's skin friction of 1.2, the bottle is not held inside the current drum limits.** The screen is 2 mm of travel in 30 s.

| Limit | Pull: index, middle, ring, little, thumb bend | Friction 1.0 | 1.2 | 1.4 |
|---|---|---:|---:|---:|
| `stop` | 4.3, 4.2, 3.9, 3.6, 3.6 N | 7.33 mm, fail | **2.95 mm, fail** | 1.94 mm, marginal pass |
| `linked` | 2.6, 2.6, 2.4, 2.2, 3.6 N | not run | dropped | dropped |
| Study pull, **over the limits** | 8.75 N x 4, 5.75 N | not run | 0.72 mm, pass | not run |

The last row only shows that the model can pass when the pull is high enough.

**Do not rely on the 1.4 pass.** That friction is unmeasured, and small changes undo it:

| `stop` limit, one change | Friction 1.2 | Friction 1.4 |
|---|---:|---:|
| None | 2.95 mm | 1.94 mm, pass |
| More line drag (`bad`) | 6.28 mm | 2.12 mm |
| Stiffer glove web, 22 N mm | 4.52 mm | 2.99 mm |
| Weights 10 % lighter | 6.65 mm | 2.40 mm |
| Half time step | 2.80 mm | 1.93 mm, pass |
| `impratio` 8000 | 2.48 mm | 1.58 mm, pass |

## What is modelled

- **One weight per digit**, equal to its drum limit (367 to 438 g at `stop`). It hangs at the drum. Each long finger's pull goes through the 1.4375 gain and 40:60 main:assist split, then the desk tube and hand turns, from `study/installed.json`.
- **A hard ceiling on the pull.** The line is a 1.75 N/mm spring clipped between 0 and the limit, so a jolt cannot exceed it.
- **One shared line for both ends.** The force that closes the finger is the force that lifts the weight. Friction only takes away from the closing side.
- **Thumb opposition** is a constant 4 N at the desk, less its tube, guide, pin, cord and web losses. The weights do not include it.
- **Nothing else holds the bottle after release.** No motor input, prop or stop under the weights. As in the study, the palm is fixed, stiff springs hold the four spread joints at -0.5 degrees, and the thumb rests on its printed stop.
- Pose, pads, seating, shelf removal and pass screen come unchanged from `study/contact.py`.

## Limits

- Finger joints move up to 26 degrees in the 1.2 case, but lever arms stay fixed at the fitted pose. Treat travel as pass or fail, not as a prediction.
- The weights act at full pull from the start of seating. The motor study ramps them, so its 3.70 mm for the same case is not an exact match.
- Friction at the wheel that turns each weight line is left out, which favours holding.
- Line friction is a fixed loss. It never helps to hold a finger closed.
- Creep, bottle flex, placement error and the real friction of the film are not covered.

## Run

From `cad/personal`, about 30 s. Rewrites `result.json`.

```sh
PY=/Users/molin/AmazingHand/.venv/bin/python
timeout 300 $PY -m hardware.grip.paired_check.paired
timeout 200 $PY -m pytest -q hardware/grip/paired_check
```
