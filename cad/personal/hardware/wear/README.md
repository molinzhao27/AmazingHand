# Rounded tendon guides and stroke

The four long fingers and loaded palm ports use rounded turns in the [current STEP](../assembly/hand_10.step). [The assembled 0.5 mm braid](../renders/guides.png) lies against the inside of each bend. It travels farther during closure than a line drawn through the centres of all the eyelets.

| Geometric stroke across target poses, mm | Through centres | Sharp comparison | Current rounded path |
|---|---:|---:|---:|
| Index | 18.83 | 22.31 | 24.13 |
| Middle | 21.45 | 24.81 | 26.63 |
| Ring | 19.55 | 22.92 | 24.63 |
| Little | 16.07 | 19.33 | 20.85 |
| Thumb | 5.54 | 6.48 | 6.62 |

Use [travel.json](travel.json) for the geometric motions, [trial.json](trial.json) for the comparison and [the desk budget](../layout/budget.json) for the added losses. Thumb joints are unchanged. Their line also sees the palm.

## Where to inspect

- The finger tongue lips have 0.8 mm radius. Fork lips use 1.6 mm. The entry and selected heel ports use up to 4 mm. The thumb bend port has only 1.5 mm radius to preserve the neighbouring wall. Smooth visible layer steps without opening up the pin or cutting the guide away.
- [The sweep](report.json) checks leverage and closing gaps over joint combinations. A slack line could be pinched near the stops. The index has less than 0.5 mm jaw space beyond roughly 86.2°, 96.3° and 70.1° in the three respective joints. Its target is 85°, 94° and 66°. Other fingers have different limits. Do not drive to the stops. A glove makes the opening more critical.
- [The rim comparison](trial.json) finds some sampled centre distances near 0.21 mm for a 0.25 mm radius line. The computed path can cut a rounded corner by roughly 0.04 mm. Treat contact and local pressure as approximations. A smooth bend reduces the local concentration, but the wrap angle still causes friction.
- The [sliced bore tests](../passage/README.md) check interior threading separately. Inspect every roof and mouth on the print before fitting.

## Wear trial

Use the [wear pair](../layout/plates/wear_pair.3mf) in the intended PETG. One notch is the sharp comparison and two mark the rounded path. Keep the guide horizontal at the desk edge, with support at the mounting hole. Shield the travel, keep eyes and fingers clear, and use a catch below any test weight.

Thread the actual 0.5 mm line. Start lightly and check that the fixture is secure. The comparison uses a right-angle wrap, up to about 4.9 N of tension on the separate coupon, and 12 mm of travel. Try a fresh line per lane. Inspect at 50, 200 and 500 cycles and stop on fraying, cracking, increasing drag or a wear groove near 0.15 mm. This is a screening criterion only. Repair the route before using a drive.

## Reproduce

From `cad/personal` after [the hand build](../REBUILD.md), run the following.

```sh
python -m hardware.wear.sweep
python -m hardware.wear.trial
python -m hardware.wear.travel
python -m hardware.wear.coupon
```

The sweep assumes a taut frictionless line. End terminations, local fibre damage, dry friction, slack, creep, stretch and printing flaws need separate checks.
