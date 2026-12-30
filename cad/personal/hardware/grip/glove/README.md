# White exam glove for the right hand

**Start with one size S, fully textured white exam glove, 85 mm wide when flat.** Try a sample before ordering a box. The finish is a single colour. The [fully textured Shamrock 10111](https://smcgloves.com/products/10000-series-shamrock-latex-exam-powder-free-gloves) is natural latex white. Use non-latex material for anyone with [latex sensitivity](https://www.fda.gov/medical-devices/personal-protective-equipment-infection-control/medical-gloves). Use the foam pieces below, the [finger pads](../contact_pads/README.md) and a removable palm pad. For the loaded prototype, substitute the index wrap on page 3 of the [contact templates](../contact_pads/templates_letter.pdf). The solid index wrap on the test card would overlap the pad.

**Status:** calculated from CAD. No glove has been bought, worn or gripped with. Grip strength is unknown until the [test card](test_card.pdf) is filled in.

![Sections and size guide](preview.png)

## Which glove

| | Texture | Colour | Film, palm / finger | Notes |
|---|---|---|---|---|
| **First choice:** [10000 Series latex](https://cdn.shopify.com/s/files/1/0023/0981/6429/files/10000_Series.pdf), item 10111 | all over, fine | "natural latex white" | 0.114 / 0.127 mm | Matches the look best. A reseller calls it ivory, so expect cream |
| [AMMEX GPPFT42100](https://cdn.shopify.com/s/files/1/0402/4713/2328/files/Datasheet-GPPFT.pdf) | textured | ivory | about 0.10 / 0.13 mm | Easy to find |
| [Ansell Micro-Touch Nitrile White](https://ansell.com/dk/en/products/micro-touch-nitrile-white) | fingers only | white | 0.07 / 0.11 mm | Latex-free. From search results, sheet not opened |

An alternative is [Ansell MICROFLEX TQ-601](https://www.ansell.com/gb/en/products/microflex-soft-white-nitrile-tq-601), a white nitrile glove with textured fingers. It has 0.12 mm film at the fingers. Repeat the grip and return checks for each material. **Do not use latex near anyone sensitive to it** ([FDA](https://www.fda.gov/medical-devices/personal-protective-equipment-infection-control/medical-gloves)). No maker's grip claim is used here.

**Size:** the bare hand is 180 mm round the knuckles, 240 mm with the thumb.

| Size | Palm, flat | Stretch at the knuckles | Stretch while putting it on |
|---|---|---|---|
| XS | 75 mm | 20 % | 60 % |
| **S** | 85 mm | **6 %** | 41 % |
| M | 95 mm | loose | 26 % |

Makers do not publish finger widths, so mine are estimates (about ±10 %). Lay a real glove flat and compare it with page 2 of the card. If S fingers are too wide, try XS.

## The four foam pieces

The robot's index and thumb shafts are only 42 mm round. A size S finger hangs loose on them. Cut these from 2 mm soft white foam with the 1:1 templates on page 2. They weigh about 0.3 g together.

| Piece | Where | Why |
|---|---|---|
| Wrap, index | 16 to 35 mm from the knuckle pin | Takes up loose film. Seam stays open over the clamp screw |
| Wrap, thumb | 10 to 22.5 mm from the knuckle pin | Same |
| Patch, nuts | Back of the thumb base | The nuts stand 1.6 mm proud and would cut film |
| Patch, bolt heads | Palm side of the thumb base | The heads stand 1.1 mm proud |

Checked in 45 poses and over the full bend of each joint: at least 3.7 mm to any moving part, 1.7 mm to any line, and clear of the bottle. They reach up to 1.8 mm past the approved outline at the thumb base and 1.1 mm at the index in a fist. No joint, fingertip or palm part is covered.

## Fit it

1. Motors unplugged, lines slack. Rub a cotton swab over every printed edge, pin end and screw. Smooth whatever pulls fibres. The film rests on about 49 mm of bare metal edge even with the patches, mostly pin ends on the index and ring fingers.
2. Tape on the four foam pieces. Fit the [small palm insert](../pad/palm_core.3mf) and its [2 mm face](../pad/pattern/palm_face_letter.pdf). Use the windowed wrap from the contact templates and keep the thumb guide and screw accessible. **Do not skip the pad:** without it the film can lie on the moving finger lines. The current liner shields most of them, but film could still touch lines beyond its edges. Rub chalk on the lines and look for marks inside the glove.
3. Use no powder, oil or lotion. Powder gets into the line guides and oil weakens latex.
4. Puff air into the glove. Slide the four fingers in halfway, then the thumb, then ease each tip home. Never pull by a fingernail or tweezers.
5. Draw the glove about 6 mm towards the wrist with the fingers straight.
6. **Cuff:** about 48 mm is left over. Roll it **outward** until the roll sits 1.5 to 8 mm in front of the wrist face, then put the band on. Nothing goes over, between or behind the line exits. For a cleaner look later, cut the spare 10 mm past the fold and turn it over the band. Cut smoothly, a nick will run.
7. To remove it, take the band off and peel from the wrist. The wrist fitting and lines stay in place. Replace the glove at the first nick or sticky patch.

The [cuff check](cuff.json) covers the original 10 line exits and the four new assist ports. Minimum radial clearance to the band is 2.81 mm in CAD with straight, seated tubes. Keep the rolled edge clear of the clamp screw.

## What to watch

- **The glove fights the bend lines.** At the bottle pose it adds about 0.8 to 1.2 N per line if the film slides freely, 1.4 to 2.8 N if the finger crotches are pulled tight. With very stiff rubber it could reach 7.7 N. That comes out of the same line-force budget as the grip. Leave a little film between adjacent fingers. Measure the added drag, which depends on material and fit.
- **A full fist can nip the film** at the middle and end joints of the index, middle and ring fingers, and at the ring and little knuckles. No glove size cures that. Stay with the bottle grip until 20 slow bends leave no marks. At the bottle pose it can happen only if film gathers at a crease.
- **Fingertips stay slightly loose** in size S: about 3 mm of flat fold on index and middle, 5 mm on the thumb. I added no caps.
- **The film can also slip on the hand.** The card records whether it slid inside or outside.

## Test it

Print [test_card.pdf](test_card.pdf) at 100 %. Everything is unpowered. The order is: slip dry and damp, line pull and return, then 30 s holds at 30, 265 and 530 g over a padded catch, then a pull-down to twice the bottle's weight.

```sh
python slip.py readings.csv                  # copy the card into readings.csv first
python slip.py readings.csv --squeeze 18     # if you measured the total contact force
```

The script stops if a hold was powered, had no catch, or skipped a load. The 530 g and 30 s come from [target.json](../target.json). The 2 mm slide, 3 mm return and 3 N line limits are my working values.

## Files and rebuild

`changes.json` lists the foam pieces for the assembly. Its `stl` paths are relative to this folder, in the rest pose, mm.

```sh
python fillers.py && python cuff.py          # foam solids and wrist rule
python check_fillers.py                      # 25 s
python fit.py --thickness 0.12               # 35 s. Also --glove my_glove.json, --pad other_pad.stl
python card.py && python preview.py
python -m pytest -q test_glove.py            # under a minute
```

These need the part cache from `python -m hardware.build`, or `--cache DIR`. They use two cores at most. Rerun everything if the thumb base, palm or knuckles change.

## Not modelled

- Wrinkles, tearing, ageing, sweat, heat, and rubber pressed between bottle and plastic.
- Rubber stiffness is a range built from 300 % stretch figures in patents ([2.5 and 5 MPa](https://patentimages.storage.googleapis.com/8a/c1/e4/67ac9999caecea/US8117672.pdf), [over 7 MPa](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/7176260)). The 7.7 N case doubles the stiffest one.
- The film is treated as tight straight bridges. Real film also sags into the palm.
- The foam pieces fit today's thumb base. A braced thumb will need new patches.
