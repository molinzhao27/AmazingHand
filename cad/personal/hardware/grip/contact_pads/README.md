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

**Index wrap: use mine, not the glove package's.** Its `wrap_index` runs 1 mm into the index proximal pad. [`stl/wrap_index.stl`](stl/wrap_index.stl) is the same 2 mm piece with a window for the pad, 0.7 mm clear all round. Page 3 of the PDF is its cutting outline. Keep `wrap_thumb` (4.1 mm clear) and both patches.

| Index girth 30 mm from the pin | mm |
|---|---|
| bare | 41.5 |
| old wrap | 54.1 |
| new wrap and pad | 56.0 |

So it takes up slightly more loose glove than the old one, still inside the approved outline in the open poses. To apply it, load `wrap_changes.json` **after** `../glove/changes.json`: same name, the later one wins.

Checked on 2026-12-29 with the glove, distal and knuckle packages on `main` and the unfinished assist, palm-pad and thumb-brace folders. All clear. The check now fails if any foam touches other foam. Rerun once those parts are final:

```sh
python check.py --with ../glove/changes.json --with wrap_changes.json --with OTHER/changes.json
```

## Contacts for the MuJoCo study

[contacts.json](contacts.json) has one record per pad: the loaded foam spot in the body frame and in the bottle pose, inward normal, crown radii, gap, squash limits and force curves for three foams. Body frames match the simulation. `directions` follows `study/fit.py`, which is left-handed.

- The study's contacts are nearly rigid (2 ms). Real foam gives about 3 to 11 N/mm, and 13 to 24 at the little proximal pad. To include it, hang each patch on a slide joint along `inward_normal` with that stiffness, or use the curve.
- Cap the thumb tip at **2.6 / 5.2 / 10.3 N** for soft / middle / firm foam (50 % peak strain). Only firm foam carries 6.5 N within that.
- At 2 N, soft foam is also past 50 % on the middle and little fingertips.
- Squash starts after `gap_before_foam_mm`. Add both when working out how far the drive must close.

## Rebuild

```sh
PY=/Users/molin/AmazingHand/.venv/bin/python
$PY -B pads.py && $PY -B wrap.py && $PY -B templates.py && $PY -B check.py && $PY -B contacts.py && $PY -B preview.py   # about a minute
$PY -B -m pytest -q -p no:cacheprovider test_pads.py
```

`wrap.py` reads the glove package. Needs the built meshes: `HAND_CACHE`, else `cad/personal/out`, else the main checkout, read only.

**Not modelled:** friction, sideways pull on the tape, glove tension and wrinkles, foam creep, bottle dents, and how evenly the fingers share load.
