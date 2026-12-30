# Fabric skin for the robot right hand

A removable white stretch glove for the 199 mm personal hand. The target is a continuous matte surface without TPU fingertip caps or coatings. The illustrated shape includes space around the rigid cores. Check the [measured slack and optional index lining](fit/README.md) before sewing a full glove.

**Try a seamless white knit on the bench index first.** An [uncoated nylon liner](https://www.showagroup.com/eu-en/shop/b0610/) is a visual starting point. A white powder-free nitrile or latex exam glove can show how a smooth finish fits. Sharp hardware can tear the film. [Avoid latex if sensitive](https://www.fda.gov/medical-devices/personal-protective-equipment-infection-control/medical-gloves). Neither finish guarantees grip or cushioning. The [glove study](https://pubmed.ncbi.nlm.nih.gov/24013919/) illustrates how covers can add mechanical resistance. Its test materials differ from these trial gloves.

![pattern](out/full_pattern.png)

**Status:** a first toile to sew and correct. The sizes in `hand_input.json` come from the modelled hand ([../pattern.py](../pattern.py) writes most of them), not from a printed one. Everything has been checked on screen only: no cloth has been chosen or cut, no glove has been worn, and grip is untested.

## Option 1: buy a seamless glove

Compare the seller's size chart with the model:

| Measure | Model |
|---|---|
| Around the knuckles, without the thumb | 207 mm |
| Wrist crease to middle fingertip | 199 mm |
| Finger length from the web: index, middle, ring, little | 80, 90, 80, 56 mm |

Choose plain, uncoated and thin. Between two sizes, take the one whose finger lengths fit: spare cloth past a fingertip folds under the pad. Put it on with the power off, then run the checks under [Test finger first](#test-finger-first). If it passes, you do not need the pattern.

## Option 2: sew the pattern

## Make the templates

```sh
uv run make_glove.py                      # hand_input.json -> out/
uv run make_glove.py other.json --out dir
uv run test_glove.py                      # print scale, tile joins, test fingers, other hand sizes, bad input
uv run check_tips.py                      # finger caps against ../models/spread.stl
```

After a change to the hand, run `../pattern.py`, then these three. `../pattern.py` does not update `tip_diameter_ratio` or `tip_pad_extra`; `check_tips.py` says when they need it.

| File | Use |
|---|---|
| [out/glove_letter.pdf](out/glove_letter.pdf) | 7 pages. Page 1 has rulers and instructions, 2–3 the test index sleeves and swatch, 4–5 the trank, 6–7 the fourchettes and thumb. |
| [out/pages/](out/pages/) | The same pages as SVG, one Letter page each |
| [out/full_pattern.svg](out/full_pattern.svg) | All pieces untiled, for a plotter, cutter or projector |
| [out/report.txt](out/report.txt) | Finished sizes, seam lengths, stretch needed |

Print at **100 % / actual size**, never "fit to page". Both rulers on page 1 must read 100 mm within 0.5 mm. Every other page has a 50 mm bar.

## How it is built

- **Trank:** one piece wraps the palm and back, folded on the index side. This saves a seam along the index finger. The only long seam is on the little-finger side, and its lower part is the wrist opening.
- **Fourchettes:** three arched strips fill the gaps between the fingers. Each runs down one finger and up the next with no seam at the web, where bulk and tearing are worst.
- **Resting curl:** the back of each finger is cut longer than the palm side, and the fourchettes are arched to match. Pre-curved gloves are made this way ([US7062791](https://patents.google.com/patent/US7062791B2/en)). The curl comes from the cut, not from tension in the cloth.
- **Fingertips:** on the shaped tips the highest point sits 2 to 2.5 mm above the bone axis, so the way over the pad is about 3.3 mm longer than over the nail side. The palm panel is cut longer by that amount and the fourchettes turn up to match. The seam then lies over the highest point, within 0.3 mm on the model. With equal panels it sat 1.3 to 1.9 mm down on the pad.
- **Thumb:** a separate cone set into an oval hole. It is cut at one fixed lean, so only the difference from the real resting angle has to come from the cloth.
- **Fit:** the pattern assumes no stretch figure for any cloth. `girth_scale` 0.95 (5 % smaller than the hand) is a starting guess that the test finger replaces.

## Choose the cloth

Buy a small amount of two or three of these. Names vary between shops, so the swatch test decides.

| Cloth | Why try it | Watch for |
|---|---|---|
| Light nylon/spandex tricot (swim or dance weight) | First choice: smooth, thin, usually stretches both ways | Shows bumps |
| Power mesh | Least bulk | See-through, snags on pins and joints |
| Cotton/spandex jersey | Matte, easy to sew, cheap for the first toile | May bag at the joints |
| Ponte or thin scuba | Hides mechanics; useful as the stiff comparison | Bulky in 4 mm seams, resists bending |

Avoid woven cloth, leather, and coated or fleece-backed fabric for this pattern.

**Swatch test** (template on page 3). It is a simple comparison, not a lab test; [ASTM D2594](https://store.astm.org/d2594-20.html) is the formal method for stretch and growth of knits.

1. Cut one strip lengthwise and one crosswise from each cloth. Mark the two gauge lines 100 mm apart.
2. Clip the top and hang 200 g from the full width of the bottom. After 1 minute measure between the lines. 128 mm means 28 % stretch.
3. Remove the weight, wait 1 minute, measure again. Recovery = share of the stretch that went away. 128 mm falling back to 102 mm is 26/28 = 93 %.
4. Enter thickness, both stretches and recovery under `fabric` and run again. The report compares them with what the hand needs, plus a 25 % margin.

Use the same weight for every cloth. The 200 g, the margin and the 90 % recovery limit are my working values, not published limits.

This hand needs about **21 % along the finger** for a full bend, but only 5 % around it. So the greater stretch runs **along the fingers**, unlike a leather glove. If the winning cloth only works the other way round, set `greatest_stretch` to `"width"`.

## Test finger first

Pages 2 and 3 have three girths for the same index used on the [bench](../digits/README.md). Try T-1 (1.00), T-2 (0.95), T-3 (0.90). Sew all three in the favourite cloth, and T-2 in each of the others. The fourchette ends bend towards the back at the tip; that is intended, so match them to the marks and do not trim them straight.

Cycle the bare finger by hand first. With power disconnected, add the sleeve and repeat. Stop if cloth touches a running cord, catches in a gap or pulls over hardware. Record both results.

| Check | Pass |
|---|---|
| Rest pose | Finger rests where it did bare; no pull straight |
| Full bend and straighten, 20 slow cycles | Same end positions; cloth does not creep off the tip |
| Opens again when the tendon is released | The return matches the bare finger at the same preload. A slack flexor lets it straighten. |
| Tendon pull | Record the force to reach the same marked pose bare and covered |
| Fingertip | Seam over the highest point, no loose fold under the pad |
| Inside of the joints | No fold trapped in a joint or link |
| After 10 minutes of manual cycling | No bagging, fraying or trapped fabric |

If all three sleeves bunch, stop. Use the [girth strip](fit/strips.svg) to measure the real finger and correct each shaft separately. A global shrink can make the thumb web and wrist too tight. Never let cloth span an open pinch gap without checking straightening as well as bending.

## Sew it

Stretch needle (75/11 is a common size), polyester thread, a short narrow zigzag. By hand, a small backstitch works well in the finger seams. Try the stitch on a scrap and stretch it: it must not pop.

Marks: one tick = palm side, two ticks = back side. Chalk them on; do not snip into the 4 mm allowance.

1. Tape the trank tiles. Cut the paper, lay it **printed side up on the right side** of the cloth, and cut. Leave the finger slits and thumb hole until just before sewing them.
2. Sew the wrist dart.
3. Fold the thumb lengthwise. Sew the long edge and round tip. Set it into the hole, right sides together: seam at **A**, then **B**, **C**, **D**, then between them.
4. Pin each fourchette to its palm slit, starting at **W**. Sew from the web to one fingertip, then from the web to the other. Do the same on the back. Take two extra stitches at each web.
5. Fold the trank, right sides together, and close each fingertip.
6. Sew the little-finger side from the tip down to "close from here up". The back is longer here (about 4 %, see the report): match the ticks and ease it in.
7. Turn the palm edge under below that mark. The back's underlap sits behind it. Add three flat hooks or thin snaps, clear of the wrist joint.
8. Trim finger allowances to about 2.5 mm, turn right side out, then hem.

For the first toile, skip the turning and wear it inside out. The seams cannot catch in the joints, and pinning corrections is easier.

**Putting it on:** power off. Open the wrist, feed the fingers in part way, work the thumb into its sleeve, then ease the fingers home from the tips. Never drag the cuff over a powered hand. Remove the glove if it catches on a link.

## Correct the toile

| What you see | Change |
|---|---|
| Tight or baggy everywhere | `fit.girth_scale` |
| One finger tight | that finger's `diameter` |
| Fingertip seam sits on the pad | raise `tip_pad_extra`; lower it if the seam sits on the nail side |
| Finger ends baggy or tight | `fingers.tip_diameter_ratio` |
| Cloth strains between fingers | lower that `root_y`, or raise `dorsal_web_drop` |
| Wrinkles inside bent joints at rest | raise `pattern_curl_share` (up to 1) |
| Glove pulls the finger into a curl | lower `pattern_curl_share` |
| Thumb drags the palm | `base_center_*`, `splay_deg`, `lift_deg`; then a larger `thenar_base_diameter` |
| Will not go over the thumb | raise `opening_top_y` |

## Input fields (`hand_input.json`)

All fields are required. Lengths in mm, angles in degrees. `y` runs from the wrist crease (0) towards the fingertips. Values out of range stop the run with a message.

| Field | Meaning |
|---|---|
| `hand.hand_length` | Wrist crease to middle fingertip. Must equal middle `root_y` + `exposed_length` (within 3 mm) |
| `hand.palm_width_mcp`, `palm_depth_mcp` | Palm across and through the knuckles, without the thumb |
| `hand.wrist_width`, `wrist_depth` | At the wrist crease |
| `hand.cuff_end_width`, `cuff_end_depth` | Where the cuff ends |
| `fingers.<name>.exposed_length` | Web to tip, finger straight. Names: `index`, `middle`, `ring`, `little` |
| `fingers.<name>.diameter` | Average width near the finger base (girth / 3.14 if it is not round) |
| `fingers.<name>.root_y` | Height of the finger's web above the wrist crease. A shared web uses the mean of its two fingers |
| `fingers.<name>.pip_from_web`, `dip_from_web` | Joint centres, measured from the web |
| `fingers.tip_diameter_ratio` | Finger end / base diameter: girth 12 mm below the tip, divided by 3.14 and by `diameter`. One value for all four |
| `fingers.tip_pad_extra` | How much longer the way to the highest point of the tip is over the pad than over the nail side. 0 = round tip. One value for all four |
| `fingers.dorsal_web_drop` | How much lower the slits end on the back of the hand |
| `thumb.exposed_length`, `diameter`, `tip_diameter_ratio` | As for the fingers; length is on the side facing the index finger |
| `thumb.thenar_base_diameter` | Thickness of the thumb where it enters the palm |
| `thumb.base_center_y`, `base_center_from_radial_edge` | Centre of the thumb base on the palm: above the wrist, and in from the index-side edge |
| `thumb.splay_deg`, `lift_deg` | Resting direction: sideways from the fingers, and up out of the palm |
| `rest_pose.pip_deg`, `dip_deg` | Resting bend of the finger joints |
| `rest_pose.pattern_curl_share` | Share of that bend cut into the pattern (0 to 1) |
| `max_flex.mcp_deg`, `pip_deg`, `dip_deg` | Largest bend, used only for the stretch estimate |
| `fit.girth_scale` | Glove girth / hand girth |
| `fit.test_finger`, `test_girth_scales` | Which finger and which sizes to print for the test |
| `fabric.*` | Name, thickness, `greatest_stretch` (`"length"` or `"width"`), and the swatch results (`null` until measured) |
| `sewing.seam_allowance`, `hem_allowance` | Added outside the stitch line |
| `cuff.length_past_wrist`, `opening_top_y` | Cuff length below the crease; top of the opening above it |
| `cuff.underlap`, `palm_turn_under` | Extra cloth on each side of the opening |
| `cuff.radial_dart_share` | Share of the wrist narrowing taken by the dart (the side seam takes the rest) |
| `page.*` | Paper size, margins, tile overlap |

Before cutting the final cloth, check these on the printed hand: all `root_y`, the thumb placement fields, the cuff end and the rest pose. **The quickest check is a string around the knuckles, the wrist and each finger base:** compare with "Finished girths" in the report, which are 5 % smaller at `girth_scale` 0.95.

## Limits

- **Simplified hand:** oval palm and wrist, round tapered digits, a thumb that is a straight cone on a flat palm. Joint gaps, pins and screws are not modelled. Smooth sharp points before fitting.
- **Fingertips:** in the last 8 mm the cloth is up to 17 % smaller around than the model and has to stretch. The index and little fingers have a blunter end, with loose cloth in the last 2 to 3 mm. One shared tip size also leaves the slim index end 3 to 4 % loose 12 to 18 mm below the tip.
- **Thumb tip:** still a round end with equal halves, although the modelled thumb has the same raised tip. Its seam has not been checked against the model.
- **Thumb direction:** the pattern leans the thumb 25° away from the fingers, like its first bone. At rest the two free bones lean only 8° and −9°, so the cloth may drag towards the palm. If the toile shows it, lower `splay_deg` first. `../pattern.py` sets it back to 25.
- **Knuckle bend** is not cut into the back of the hand. The cloth supplies it, and the report counts it.
- **Cloth along the fourchettes** turns up to about 50° away from the stretch arrow near the fingertips. This is one more reason to use cloth that stretches both ways.
- **Putting it on** is estimated with the thumb folded onto the palm. The real thumb may not fold that far, so measure with a string in the narrowest pose it can reach.
- **Drag, spring return, heat, slip and grip** are not predicted. Only the bought glove or the test finger shows them.

## Sources

- [US7062791B2](https://patents.google.com/patent/US7062791B2/en): pre-curved gloves, longer back and shaped fourchettes.
- [US2343449A](https://patents.google.com/patent/US2343449A/en): extra room from the shape of the thumb piece, instead of stretching the material.
- [The Shapes of Fabric, making gloves from scratch](https://www.theshapesoffabric.com/2022/02/15/exploring-how-to-make-gloves-from-scratch/): fourchettes as part of finger girth, thumb hole, 3 mm allowance.
- [ASTM D2594](https://store.astm.org/d2594-20.html): scope and terms for knit stretch and growth (public summary only).
