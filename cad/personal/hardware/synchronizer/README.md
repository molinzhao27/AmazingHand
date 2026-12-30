# Check cord for the index finger

A passive 0.5 mm braid that stops the index changing shape when the hand is turned over. No extra motor.
**Calculated and checked in CAD only. Nothing has been printed, threaded, loaded or sliced.** The approved parts are untouched.

![Outside, and cut at the cord](preview.png)

Red: cord. Green: spring. Fingertip clamp screw: grey.

## Result

![Fingertip error](drift.png)

| index, all six ways up, same line commands | no cord | with cord |
|---|---|---|
| worst fingertip error at rest | 19.2 mm | 2.9 mm |
| at fist | 4.2 mm | 2.7 mm |
| at straight | 0.9 mm | 0.9 mm |
| fist and back to rest, 1 N mm friction per hinge, palm down / up | 2.9 / 19.0 mm | 0.3 / 2.7 mm |
| most cord tension, posing freely | - | 1.1 N |
| most extra flexor tension while closing | - | 0.8 N |
| weight of the finger | - | 0.26 g less |

## Why it works

The flexor fixes one sum of the three joint angles, so the joints can still trade angle with each other. In every
orientation except palm down the MCP opens, and the PIP and DIP bend by the freed line.

The cord passes palmar of the MCP pin and dorsal of the PIP and DIP pins. Opening the MCP **or** bending the others
lengthens its path, so it goes tight in just that trade: 7.5 mm per radian. Along the intended motion it hardly changes:

| pose | straight | rest | half curl | fist |
|---|---|---|---|---|
| path length against rest | -0.66 mm (slack) | 0 | +0.12 mm | +0.03 mm |

This comes from the pin radii, not from tuned springs: 2.88 mm at the PIP (the existing groove floor), 2.0 mm at the DIP.

## What did not work

| idea | worst rest error | why |
|---|---|---|
| MCP to PIP only, rigid braid | 9.9 mm | the DIP takes up the freed line instead |
| MCP to PIP only, elastic 0.6 N/mm | 20.2 mm | the same, and too soft |
| all three joints, elastic 0.6 / 1.2 N/mm | 12.6 / 8.0 mm | too soft |
| all three joints, rigid braid, no spring | 2.9 mm | **cannot wrap an object**: with the MCP held at 28 deg the PIP stays straight at 15 N |
| separate PIP to DIP cord | not built | straight to rest needs an arm ratio below 0.41, rest to fist above 0.83 |

## The spring

[Lee LEM050AB 03 M](https://www.leespring.com/product/extension-spring-lem050ab03m-music-wire): 3.51 mm outside, 17 mm long, coils part at 1.77 N (+/-0.36), then 0.94 N/mm.

- Shut at 1.1 N, so the cord acts as plain braid while posing.
- Opens when an object stops the proximal bone. It then needs 7.1 mm at worst; the rating is 10.8 mm.

| flexor tension to close PIP 80, DIP 50 with the MCP held at | 10 deg | 28 deg | 45 deg |
|---|---|---|---|
| no cord | 4.0 N | 4.0 N | 4.0 N |
| cord and spring | 7.6 N | 6.9 N | 6.2 N |

**That is the main cost:** 2 to 4 N more at the finger for the same wrap, before sheath friction. The object also feels a finger that follows it less freely.

## Parts and fit

Four trial prints in `stl/`, one spring, one M2x4 cheese-head screw, 0.5 mm braid. `step/` holds the assembly at rest.

- The cord runs 2.3 mm off centre, on the side facing the middle finger. The dorsal clamp screws stay reachable from the other side.
- Only material is removed, all inside the old outline. No contact found in seven poses, or with the clevis over the whole side swing.
- The spring lies in a trough open to the side. The proximal bone keeps 92 % of its finger-bending stiffness and 76 % sideways there.
- Thinnest new walls: 0.65 mm between the DIP groove and pin bore, 0.7 mm between the two tongue grooves.

Untested order: knot the braid in the base's counterbore (knot 1.5 mm or less), thread to the trough, tie to the spring; tie the
second braid to the other loop, thread middle and fingertip, bring it out at the side hole.
Then set it **last**: dorsal cords tuned, palm down, 2 N on the flexor, 28/29/12 deg. Pull just taut, one turn round the screw, tighten.

**Setting matters.** Each 0.1 mm of slack adds about 0.7 mm of error; 0.5 mm slack gives 6.5 mm. Slightly tight is better: -0.2 mm gives 1.6 mm.
Knots settle, so reset after a day under load.

## Limits

- One-sided. It does nothing if the MCP bends and the PIP opens, as at fist with the fingers up (2.7 mm, unchanged).
- The dorsal cord trim still sets the palm-down rest pose. 10 % softer or stiffer dorsal cords leave 2.7 to 3.1 mm.
- A soft flexor line still matters: at 2.5 N/mm instead of 10 the rest error is 6.0 mm (20.4 without cord).
- Braid and knots are taken as 40 N/mm, a guess. Cord friction, wear at the grooves, creep, glove, covers and strength are not modelled.
- The spring needs the glove or a strip of tape to keep it in its trough while the cord is slack.

## Other fingers

Same radii, statics only, no CAD. Worst rest error: middle 25.1 to 3.4 mm, ring 24.1 to 2.5, little 16.8 to 0.9.
Middle at fist stays at 6.9 mm (8.6 without).

## Next step

Print the four index parts and test one finger by hand, no servo: hang 2 N on the flexor, turn the jig over, photograph it with and without the cord.
Go on only if the fingertip moves less than 5 mm and an object can still be wrapped.

## Files

```sh
PY=/Users/molin/AmazingHand/.venv/bin/python
$PY study.py    # statics, MuJoCo cross-check, results.json, about 15 s
$PY cad.py      # parts, collision checks, cad.json, about 20 s
$PY render.py   # both pictures, after the other two
```

`strap.py` is the model. Without the cord it reproduces `../dynamics/acceptance.json` within 0.1 deg; with it, statics and MuJoCo agree within 0.1 mm.
