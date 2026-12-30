# Palm pad for the open right hand

**The palm needs one soft pad. The fingers need none.** With nothing in the palm, glove cloth has a hollow up to 23 mm deep, crossed by the ten tendon lines. A removable foam stack fills most of it and rests on the rails. No shell, no fingertip parts, and the approved outer shape is unchanged.

**Status:** CAD only. No foam cut, no glove worn, no line pulled.

![sections and palm view](preview.png)

Blue: 3 mm foam. Yellow: optional 2 mm back sheet. Red: tendon lines. Black: approved skin.

## What the geometry says

Still part of the palm, 6 to 74 mm above the wrist, distance from the approved skin to whatever is under it:

| | bare | with pad |
|---|---|---|
| typical (median), rest | 12.0 mm | 3.1 mm |
| deepest, rest | 23.2 mm | 8.3 mm |
| area deeper than 6 mm, rest / fist | 43 / 40 cm² | 2.4 / 1.9 cm² |

On the back, the rails already sit about 3.5 mm under the skin, so the back sheet only hides rib marks.

**Joints:** how far cloth must sag below the approved skin before a closing joint can catch it (gap under 1 mm, two assumed 0.5 mm layers), worst of the eight poses:

| | knuckle | middle joint (PIP) | end joint |
|---|---|---|---|
| index | 4.6 | **1.0** | 2.1 |
| middle | 3.7 | 2.2 | 2.1 |
| ring | 4.3 | **0.9** | 2.0 |
| little | 3.7 | 2.4 | 1.4 |
| thumb | 4.1 (swing base 2.9) | n/a | 3.9 |

The index and ring middle joints, fully bent, are the pinch risk. A pad there would jam the joint, so the only cure is a glove that fits closely.

**Do not add the 1.5 mm index strip from [`../../glove/fit`](../../glove/fit/README.md) if the hand makes a fist.** That study stopped at the looser curl. In the new folded and fist poses only 0.17 mm is left for cloth.

## Make it

Print [pads_letter.pdf](pads_letter.pdf) on Letter at 100 % (or [pads.svg](pads.svg) on a cutter). Both bars must read 100 mm. Palm pieces are drawn as seen from the palm: thumb on the right.

1. Cut all pieces from soft white closed-cell foam, such as 3 mm craft EVA. Cut on or inside the line. Round the outer edges of L1 and M so they do not show.
2. Stack L1, L2, F1, F2, F3, F4 on two toothpicks through A and B. Glue M1 and M2 on the dashed outlines of L1. The stack without M should be **18 mm**. If yours is thicker, sand or leave out part of F4: it must not push on the rails.
3. Let any glue dry fully and keep it off the lines.
4. Push the pad straight in from the palm, small end first, between the lines. It touches the underside of the rails.
5. Tie one loose loop of white thread through A and B, over the short tie next to the middle rail. Knot it on the palm side. Snip to remove.

**Weight:** 39 cm³ for the pad and 5 cm³ for the back sheet. That is 3.9 g and 0.5 g at 0.1 g/cm³. Foam varies, so weigh yours. It sits on the palm, so no finger carries it.

## Glove and seams

- Try a seamless white knit first. A smooth inside matters more than thickness.
- If sewn: no seam across the palm side of any middle joint, over the thumb base, or over a line. Put the long seam on the little-finger edge, as in the [existing pattern](../../glove/README.md). Wear the first one inside out, so seam allowances stay out of the joints.
- The thumb web stays bare. The pad stops short of the thumb's sweep, and a loose flap there could itself be caught.
- Before fitting, run a cotton swab over all printed edges and screw heads. Smooth whatever pulls fibres.

## Cheap first test

Power off, by hand. Do it in this order and stop at the first failure.

1. **Paper:** cut L1 from card. Check it sits inside the thumb and knuckles.
2. **Pad, no glove:** rub coloured chalk on the ten lines. Bend and spread everything 20 times. Any chalk on the foam means trim there.
3. **Press:** rest a 200 g weight on the pad and pull each line by hand. It should feel the same as without the weight. If not, use firmer foam. Foam squash is not modelled.
4. **Glove on:** make 20 slow full fists, watching the index and ring middle joints. The fingers must open to the same place as bare. If cloth is caught, try a closer glove, not more padding.
5. **Back sheet:** add it only if the rails show through.

## Checks

`check.py` tests the drawn outlines in 57 poses along the four motion routes.

| | exact | cut 1 mm too big | pass above |
|---|---|---|---|
| nearest moving part | 2.5 mm | 1.6 mm | 2 / 1 |
| nearest line centre | 3.0 mm | 2.2 mm | 2.5 / 1.5 |
| below the skin, all 8 shapes | 1.0 mm | not checked | 0.5 |

It also passes: straight fitting path with the hand held still, 2.6 cm² resting on the rails, thread path, PDF bars and outline areas, SVG page scale.

```sh
PY=/Users/molin/AmazingHand/.venv/bin/python
$PY -B liner.py && $PY -B check.py     # under a minute; reads the parent checkout, --cad to change
```

Rerun after any palm or skin change. `report.json` records the checksums of the palm and skins used.

**Not modelled:** cloth stretch and wrinkles, foam squash, glue, friction, and skin shapes between the eight saved poses.
