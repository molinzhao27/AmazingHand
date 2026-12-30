# Matched return experiment

**Start with the [round cord index](../../START.md).** If it changes shape with orientation, fit the [optional check cord](../../synchronizer/README.md) on one digit. These strips are a second experiment to tune the curve across the range. They go inside the links. There is no TPU on the fingertip.

Only the example **62 MPa** linear material model has the results below. This is an illustrative tension slope divided by the deposited cross-section. It is neither a Shore hardness nor a claim about any TPU spool. A soft grade may fall far short. All results are calculated or sliced. There are no bench readings.

## Check a spool before printing fingers

1. Open [matched_coupons.3mf](plates/matched_coupons.3mf) in Anycubic Slicer Next. Match the Kobra X 0.4 mm nozzle, external-spool TPU profile, Arachne, 0.20 mm layers, two walls, solid fill. Verify filament compatibility, temperatures and feed path before printing. Do not feed a flexible spool through an unapproved feeder. The PETG [hook pair](../plates/hooks_petg.3mf) is a separate print.
2. This plate takes about **21 min and 2 g**. Keep track of the numbered objects in the slicer as you remove them. Label the two heads before mixing pieces. The seven sections come from the actual design. Coupon 1 tests the particularly thin two-layer return. The [slicer record](coupon_report.json) gives expected area and target force by specimen.
3. In a separate guarded test fixture, support the heads and mark roughly 100 mm between two fine lines. Use the actual relaxed gap as zero. Keep the load close to a catch surface, keep hands and eyes clear, and stop on slip, whitening, local thinning or damage. Stay within the weakest component limit. Never use the hand to hang weights. Stop by 40% extension even if this leaves the trial incomplete.
4. Copy [coupon_template.csv](coupon_template.csv). Enter the relaxed distance, at least four increasing, **net** masses including the moving fixture and the same masses on unloading, then the released distance. Wait the same interval, e.g. 60 seconds, before each reading. Move in small increments. Leave unused mass and gap cells empty. Do not chase a force target if the test rig or material is unsuitable.
5. Run `python hardware/elastic/qualification.py my_coupons.csv` from `cad/personal`. The checker flags missing force coverage, over 10% departure from the assumed slope on either leg or more than 1% residual set. These are screening choices. Even a match calls for a test of the assembled strip because the screw and taper can change its response.

If results disagree, use [the material fitter](../README.md) for a nonlinear curve. A different nearly linear stiffness can be explored with `python hardware/dynamics/trim.py --slope 50 --output out/my_fit --slice` and `python hardware/dynamics/trim_replay.py --folder out/my_fit`. Do not use an unverified result just because the solver converges. A fit may have no feasible solution. Recheck the return path, creep, mark locations, release and jaw margin.

## Fit one set

| Digit | Tapered TPU | Full-scale marks | PETG cartridge |
|---|---|---|---|
| Index | [Project](plates/balanced_index.3mf) | [Guide](balanced_index.pdf) | [Index](../../layout/plates/index_check_cord.3mf) |
| Middle | [Project](plates/balanced_middle.3mf) | [Guide](balanced_middle.pdf) | [Middle](../../layout/plates/middle_check_cord.3mf) |
| Ring | [Project](plates/balanced_ring.3mf) | [Guide](balanced_ring.pdf) | [Ring](../../layout/plates/ring_check_cord.3mf) |
| Little | [Project](plates/balanced_little.3mf) | [Guide](balanced_little.pdf) | [Little](../../layout/plates/little_check_cord.3mf) |
| Thumb | [Project](plates/balanced_thumb.3mf) | [Guide](balanced_thumb.pdf) | Use the standard thumb. No check cord. |

Keep the base and three links together. The index, middle and ring take [Lee LEM050AB 03 M](https://www.leespring.fr/download/Extension_Springs_LeeSpring_US_Eng.pdf#page=39). The little uses [LE 016A 002 M](https://www.leespring.fr/download/Extension_Springs_LeeSpring_US_Eng.pdf#page=10). Inspect the thin groove walls. Trial the unloaded leader through each print. The largest nominal working diagonal is about 1.24 mm. A drooping tunnel may leave only 1.15 mm. **Never force it.**

Print the guide at actual size. Check the 100 mm bar. Follow [mark and fit](../README.md#mark-and-fit) using the sheet for this version. Bring the check cord just taut at the target rest pose. Recheck after knots settle. A 0.2 mm mark shift is material to the result. Keep the check cord out of the closing gap.

## How the prediction works

[Solver](../../dynamics/trim.py) · [Per-digit cases](screen.json) · [Closing sequence](replay.json) · [Model limits](../../dynamics/README.md)

The fit chooses a relaxed length and a two-, three- or four-layer section for each bend hinge. It integrates reciprocal deposited area over the actual layer changes and linear tapers between clamp marks. It then recalculates force and angle with gravity and the rounded bend path. Trial desk displacement includes about 0.17 mm extra at index rest and leaves 0.30 mm of index and 0.40 mm of middle and ring displacement unused at closure. These are model offsets only. Keep using the geometric card for the bare trial.

Across the staged six-orientation sweep the smallest predicted angle reserve before a loose 0.5 mm line could be trapped was about **1.6°**, at the ring finger. Wear, backlash or printing errors could consume it. The predictor assumes a taut bend line during closure. It does not validate a safe grip or opening with a blocked finger.
