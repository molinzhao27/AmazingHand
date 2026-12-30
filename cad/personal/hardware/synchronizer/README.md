# Optional check cords for four fingers

A passive 0.5 mm braid limits drift when the hand turns over. It needs no extra motor. The original hand stays intact. Each [replacement plate](../layout/plates/) has a base and three links for one digit. Keep each set together. See [sliced results](../layout/printing.json) and the [six-orientation screen](../dynamics/README.md) for the current estimates with guide friction. The first table below uses the simpler, frictionless index study.

**CAD and slicer checks only. Nothing has been printed, threaded or loaded.** Start with the standard index. Add an internal cord only if the links curl unevenly or the relaxed shape changes as the hand turns. Measure both release and object contact again.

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

## Middle, ring and little fingers

Optional alternate parts, fitted to the current rounded right hand. **Checked in CAD and sliced only. Nothing has been printed, threaded or loaded.** The active hand is unchanged.

![Middle, ring and little from the top. Whole, and cut at the cord](fingers.png)

| | middle | ring | little |
|---|---|---|---|
| spring | LEM050AB 03 M, as the index | LEM050AB 03 M, as the index | **LE 016A 002 M** |
| worst fingertip error at rest, without and with cord | 25.1 / 3.4 mm | 24.1 / 2.5 mm | 16.8 / 0.9 mm |
| at fist | 8.6 / 6.9 mm | 5.7 / 4.8 mm | 3.1 / 2.2 mm |
| dorsal clamp screws are on the | thumb side | little-finger side | little-finger side |
| so the cord and its screw face the | ring finger | middle finger | ring finger |
| sideways stiffness left in the proximal bone | 78 % | 76 % | 75 % |

The errors use the same simple statics as the index above. `../dynamics/loaded.json` has the harsher case with a soft line and friction.
The spring stays shut in all free poses, so changing it does not move them.

### The little finger's spring

Its proximal bone is 10 mm shorter than the index's. The index spring leaves only 0.1 mm of spare travel there.
Values from the [Lee catalogue](https://www.leespring.fr/download/Extension_Springs_LeeSpring_US_Eng.pdf), PDF pages 10 and 39.
"Worst" is the MCP held fully open while the curl line pulls the PIP and DIP onto their stops. Lee advises staying under 80 % of the stretch for a long life.

| stock spring | outside, free length | shut up to | worst stretch, share of the allowed | worst pull | |
|---|---|---|---|---|---|
| LEM050AB 02 | 3.5, 12.5 mm | 1.77 N | 89 % | 10.8 N | rejected: over 80 % |
| LE 018A 002 | 3.2, 12.7 mm | 1.33 N | 97 % | 9.5 N | rejected: at its limit |
| LE 016A 001 | 3.2, 15.9 mm | 0.89 N | 51 % | 4.1 N | not chosen: 3.2 mm longer, thinner end walls |
| LE 014A 01 | 3.2, 12.7 mm | 0.53 N | 51 % | 2.8 N | rejected: could open while posing (0.54 N) |
| **LE 016A 002** | 3.2, 12.7 mm | 0.89 N | 73 % | 5.4 N | **used** |

### An object stops the proximal bone

The table above uses the simple cord law. This one uses the fitted path, one degree past the joint stops.

| worst case | middle | ring | little |
|---|---|---|---|
| spring opens | 8.3 mm, 77 % | 7.8 mm, 72 % | 6.6 mm, 76 % |
| the same with the cord set 0.2 mm tight | 79 % | 74 % | 79 % |
| pull, share of the rated load | 9.6 N, 80 % | 9.1 N, 76 % | 5.6 N, 79 % |
| pull with a stiff, tight spring | 11.0 N, 91 % | 10.4 N, 87 % | 6.4 N, 90 % |
| hand-calculated stress then, coils / loops, share of wire strength | 39 / 73 % | 37 / 69 % | 32 / 61 % |

- **No curl force limit is needed for the spring.** The joint stops end the stretch, however hard the line pulls. This relies on the stops holding.
- Do not set the cord more than 0.2 mm tight: that uses up the 80 %.
- Cost on the little finger: 4.4 to 5.5 N on the curl line to close PIP 80, DIP 50 around an object, against 3.4 N without the cord. Reaching both stops takes 7.6 to 8.7 N against 5.4 to 5.7 N.

### Fit

- 36 sampled poses: the eight hand poses at three spreads, plus the ends of the joint range. No overlap with the palm, dowels, screws, neighbours, ten lines, four return cords or the other cords.
- Each spring keeps 0.6 mm of spare travel at both ends over the whole joint range.
- Tightest places: knot to fixed knuckle 0.35 mm, knot to curl line 1.3 mm. Other digits stay more than 3 mm from the cord parts.
- Thinnest walls: 0.65 mm between the DIP groove and the dowel bore, 0.7 mm between the two tongue grooves, as in the index. Next is 0.9 mm, but 0.65 mm in the little finger beside its middle-bone tunnel.
- Beside the tongues the tunnel mouths leave under 0.1 mm of skin, or none, for a few millimetres. They may print open. The fork ear covers them.

### Parts to buy, per finger

| part | quantity |
|---|---|
| Lee LEM050AB 03 M spring (middle, ring) or LE 016A 002 M (little) | 1 |
| M2x4 cheese-head screw, ISO 1207, head 3.8 x 1.3 mm | 1 |
| 0.5 mm braid | 58 to 79 mm in the finger; cut two 150 mm pieces to leave tails |

Do not mix the springs up: the index spring is too long for the little finger. Dowels, dorsal elastics and their clamps are the same as in the approved finger.

### Print and build

- PETG, 0.16 mm layers, no supports, laid as exported. Kobra X estimate: middle 64 min and 15.2 g, ring 55 min and 12.6 g, little 40 min and 8.2 g, brim included. The slicer warns that the bed is warmer than the filament preset likes.
- The cuts add no overhang that the approved parts do not already have.
- Print all four parts of a finger. The base holds the knot, so a normal base does not work.
- Untested order: as for the index. Knot the cord **before** the base goes onto its knuckle. The base slides on with the knot in place.
- Set the clamp screw on the bench. On the hand at rest a 4 mm driver reaches all three, but on the ring a 10 mm handle meets the middle fingertip after 12 mm. Fold the middle finger first.

### In code

`from strap import LITTLE_SPRING, fitted_for`. `fitted_for("little")` is the cord with that spring; for the other fingers it equals `fitted()`, which is unchanged.

## Next step

Print the four index parts and test one finger by hand, no servo: hang 2 N on the flexor, turn the jig over, photograph it with and without the cord.
Go on only if the fingertip moves less than 5 mm and an object can still be wrapped.

## Files

```sh
PY=python
$PY study.py    # statics, MuJoCo cross-check, results.json, about 15 s
$PY cad.py      # parts, collision checks, cad.json, about 20 s
$PY render.py   # both pictures, after the other two

cd ../.. && export PYTHONPATH=.                            # the other fingers, from cad/personal
$PY hardware/synchronizer/fingers.py                       # stl/ and step/, about 15 s, or name one finger
$PY hardware/synchronizer/check_fingers.py                 # fit, fingers.json, about 1 min
$PY hardware/synchronizer/check_fingers.py --slice         # fingers_slicing.json, about 20 s, can run alongside
$PY hardware/synchronizer/render_fingers.py                # fingers.png
```

`strap.py` is the model. Without the cord it reproduces `../dynamics/acceptance.json` within 0.1 deg; with it, statics and MuJoCo agree within 0.1 mm.
