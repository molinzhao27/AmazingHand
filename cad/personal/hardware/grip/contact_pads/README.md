# Foam contact pads for the fingers and thumb

**Fourteen small white foam pads, one per finger link, close the 1.4 to 4.4 mm gap between the thin glove and the plastic where a 65 mm bottle touches.** With them the glove travels 0.2 to 0.6 mm before it meets foam. Nothing printed, no fabric, no fingertip caps, and the 199 mm outside shape is unchanged.

**Status:** CAD only. No foam cut, no glove worn, no bottle held. This is not a load rating.

![pads and sections](preview.png)

## Make them

Print [templates_letter.pdf](templates_letter.pdf) at 100 % ([SVG](templates.svg) for a cutter). Both bars on page 1 must read 100 mm.

1. **Foam:** white closed-cell EVA. The sheet lists the stack for each pad: 1 mm, 3 mm, or 3 + 2 mm glued. Use your **firmest** foam for the thumb tip (see Load).
2. **Cut** on the line or just inside. Round the top edges to about 1 mm.
3. **Sand** to the printed heights. The card gauges on page 2 should just pass over the loose pad. Too low is fine; too high shows through the glove.
4. **Place:** the cross is the hinge-pin centre at the hand end of that link. Finger pads go on the flat palm face. Thumb pads go on the **side facing the index finger**, because that is where the bottle touches.
5. **Stick** with thin double-sided tissue tape (0.1 mm) on clean, lightly scuffed plastic. Press the overhanging edge down over the bevel. Peel off to move or replace. If the thumb tip pad creeps, add one loop of white thread round pad and link, at least 11 mm from the pin so it misses the clamp screw.

The fingertip pads are U-shaped so the knot pocket stays open. No pad crosses a joint or sits on an exposed line. All fourteen weigh about 0.3 g at 0.1 g/cm³.

## What was measured

49 poses: every step of the spread, curl, fist and point routes, and rest to bottle.

| | Result | Needed |
|---|---|---|
| Nearest other printed or steel part | **0.89 mm** (little middle pad); 0.93 thumb, 1.44 or more elsewhere | 0.24, two glove layers |
| Nearest other pad | **0.27 mm**, index pads in the closed poses | 0.24 |
| Nearest tendon line centre | 1.5 mm | 0.75 |
| Room under the glove film, open poses and bottle | 0.15 mm | above 0 |
| Own link | no overlap | |

- **The index pads are tight in a fist.** 0.27 mm leaves nothing for wrinkles or thick cutting. If the fist stops early, sand these two first.
- In folded, fist and point the approved outer shape overlaps itself, so "room under the film" means nothing there. Those poses are judged on the distances between solid parts.
- **Little proximal:** the given contact lies over the open fork by the joint. The pad sits about 9 mm nearer the hand, on solid plastic. Only a 1 mm sheet fits.

## Load

Estimate only: the bottle presses straight in on independent foam springs. Foam stiffness is assumed, from soft (0.2 MPa) to firm (0.8 MPa).

| | Force | Foam squash, soft / middle / firm | Plastic still clear of the bottle (soft) |
|---|---|---|---|
| Thumb tip | 6.5 N | 2.2 / 1.8 / 1.3 mm | 1.0 mm |
| Other thirteen | 2 N | 0.2 to 1.5 mm | 0.6 mm or more |

**The thumb tip is the weak spot.** Middle foam is squashed by 55 %, which will take a set. Even firm foam moves 1.3 mm, and the thumb drive has to take that up.

Test your foam: put a weight on a small square of the glued stack and measure the drop after 30 s.

```sh
python check.py --coupon 400 5 2000 0.31   # area mm2, height mm, grams, drop mm: gives 0.8 MPa
```

Then, by hand and unpowered: 20 full fists bare, with pads, and with glove, and each joint must reach the same ends. Chalk the bottle to see whether every pad prints. Hold an empty bottle before a full one.

## Fit with the other packages

`changes.json` lists each pad as `{op: add, bone, stl, soft: true}`. STLs are closed solids in the assembled hand at rest, in mm. They are for checking, not printing.

Tested on 2026-12-29 against the uncommitted assist, knuckle, distal, glove and palm-pad folders of the parallel worktrees. The new assist slots and fingertip pockets are clear of the pads. **One clash:** the glove package's `wrap_index` covers 16 to 35 mm from the knuckle pin and runs about 1 mm into the index proximal pad (24 to 36 mm). End that wrap at 23 mm, or cut a window in it. `wrap_thumb` clears by 4 mm.

Rerun once those parts are final:

```sh
python check.py --with PATH/changes.json --with OTHER/changes.json
```

## Rebuild

```sh
PY=/Users/molin/AmazingHand/.venv/bin/python
$PY -B pads.py && $PY -B templates.py && $PY -B check.py && $PY -B preview.py   # about a minute
$PY -B -m pytest -q -p no:cacheprovider test_pads.py
```

Needs the built meshes: `HAND_CACHE`, else `cad/personal/out`, else the main checkout, read only.

**Not modelled:** friction, sideways pull on the tape, glove tension and wrinkles, foam creep, bottle dents, and how evenly the fingers share load.
