# Are the line tunnels of the fourteen-line hand open as sliced?

**Yes, on screen. All 127 checked routes on the three kit plates are open, and no thin wall is missing.** The first palm
project had support inside its bores. That is fixed. Slicer evidence only: nothing has been printed, threaded or pulled.

`audit.py` slices the saved [kit projects](../kit/plates) again, turns every bead back into plastic and finds the thickest
round line that can be pushed through each route. "Bad print" assumes walls 0.10 mm thicker on each side and ceilings
0.32 mm lower. That allowance is a guess, the same one as in [passage](../../passage/README.md).

## Found and fixed: support inside four palm bores

The palm project of a7a8866 grew tree support through bores that the heel-only check did not look at.
[plates.py](../kit/plates.py) now blocks support along all 20 knuckle, eyelet and thumb-fork bores, and fails the build if
a support bead enters one.

| Palm bore | Has to hold | Before | Now | Now, bad print |
|---|---|---|---|---|
| little return cord | 1.2 | 0.20 | 1.60 | 1.41 |
| thumb fork cord b | 1.2 | 0.04 | 1.56 | 1.26 |
| thumb fork cord a | 1.2 | 0.93 | 1.57 | 1.27 |
| thumb eyelet, bend line | 0.5 | 0.39 | 1.54 | 1.21 |

## Thickest line that fits, mm

| Routes | Count | Has to hold | Drawn bore | As sliced | Bad print |
|---|---|---|---|---|---|
| links, bend lines | 28 | 0.5 | 1.2 / 1.7 | 1.00 to 1.55 | 0.64 to 1.20 |
| links, assist lines | 8 | 0.5 | 1.2 | 1.00 to 1.05 | 0.64 to 0.73 |
| bases and thumb carrier, lines | 16 | 0.5 | 1.3 / 1.7 | 1.12 to 1.58 | 0.76 to 1.37 |
| palm knuckles and thumb eyelets | 10 | 0.5 | 1.3 / 1.7 | 1.18 to 1.61 | 0.99 to 1.45 |
| palm assist eyelets | 4 | 0.5 | 1.2 | 1.08 to 1.09 | 0.81 to 0.89 |
| ten heel ports | 10 | 0.5 | 2.6 | 2.18 to 2.54 | 1.81 to 2.39 |
| assist heel ports | 4 | 0.5 | 1.2 | 1.07 to 1.08 | 0.92 |
| assist sheath seats | 4 | 2.0 tube | 2.3 | 2.21 to 2.22 | 2.06 |
| links, bases: elastic | 23 | 1.2 | 1.7 | 1.49 to 1.56 | **1.15 to 1.21** |
| palm: elastic | 6 | 1.2 | 1.7 | 1.56 to 1.61 | 1.26 to 1.45 |
| free runs, heel to knuckle | 14 | 0.5 | open | 1.03 or more | 0.77 or more |

## What to watch

1. **A 1.2 mm elastic has no reserve in 21 of 29 tunnels.** It fits as sliced, not in the assumed bad print. 1.0 mm fits in both.
2. **Pull the support off the palm before threading.** It crosses five free runs: middle, ring and little bend lines, ring side
   line and ring assist line.
3. **Thinnest walls round an enclosed bore:** 0.40 mm beside the index assist tail hole, 0.48 at the little one, 0.52 at the
   index assist eyelet. Beads fill all three. Their strength is unknown.
4. **The heel may droop a little.** The new support leaves one more outer edge unsupported, 5.7 mm long at print height 2.6 mm.

## Thin walls: what is real and what is not

Every drawn layer of all 22 parts is searched for plastic narrower than 0.62 mm.

| Kind | Count | Meaning |
|---|---|---|
| missing | **0** | a real wall that the beads leave out |
| gaps | 30 | beads stand in it but leave strips up to 0.28 mm. Mostly palm lips that taper to an edge. 0.6 mm³ at most each |
| sliver | 3 | drawn 0.07 to 0.12 mm thick beside the assist slot of the index, middle and ring proximal links. Trim any whisker |
| whole | 10 | covered by beads, including the index and little walls between assist slot and bend tunnel |
| step | 133 | one or two layers, the edge of a sloping skin |
| corner | 609 patches | the pointed rest of an ordinary corner |

## How sure

- **Same parts:** each part on a plate is matched to its kit STL within 0.002 mm, and placed with `print_to_hand` from `parts.json`.
- **Blocked controls:** a bar across a run and a wall without beads are both seen. The delivered palm project with its
  blockers taken out reads blocked again.
- **Method error:** a known hole reads between 0.10 mm too small and 0.02 too large.
- **Not covered:** the palm core (own plate, no line tunnels), soft parts, screw holes, bent joints, friction, knots, real
  droop, stringing, seams and scars from support. A tube held under the clamp bar is not checked either.

## Run

```sh
cd cad/personal                                                # macOS, Anycubic Slicer Next, repo Python
python -m hardware.grip.channel_check.audit                    # 1 min, report.json, exit 1 on a problem
python -m pytest -q hardware/grip/channel_check                # 20 s
python -m hardware.grip.kit.plates --reuse palm_14             # rebuilds the palm project, 1 min
```

The slicer has no network. G-code exists only in a temporary folder here that is removed. The tests fail if a kit STL or
project changes after the report.
