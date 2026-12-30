# Desk drive rack for the bottle grip

Four MG996R drives with 14 mm drums and six MG90S drives with 6.75 mm drums, on wood, in printed PETG mounts. No metal shelf. The whole drive row slides 40 mm toward the hand to slacken all ten lines at once.

**CAD and hand calculation only. Nothing has been printed, assembled, pulled or powered. Servo sizes are partly assumed. Keep this unpowered.** The hand limits in [START.md](../../START.md) still apply: stop at 8 N on a line or 5 N at a fingertip.

![Rack. Purple: equalizer space. Green: power board space](preview.png)

![Large and small drive, exploded and cut through the shaft](modules.png)

## Buy and measure one of each servo first

| Measure | Assumed, large / small | Accept |
|---|---|---|
| Real rotation | 150° / 150° | at least **145° / 150°**. One published MG996R sheet says about 120°, which is not enough |
| Horn top face above the **underside of the ears** | 16.0 / 15.0 mm | 15.3–17.5 / 14.4–16.5. Shims make up the rest. See the next row if yours is lower |
| Lowest screw or nut under the horn, to the case | 1.0 / 0.9 mm | at least 0.3 mm. Low heads (1.3 mm) make a small horn work down to 13.7 mm. A large one below 15.3 mm needs a new horn screw |
| Shaft to front ear hole | 14.75 / 8.85 mm | ±0.7, the holes are slots |
| Case length × width | 40.7 × 19.7 / 22.8 × 12.2 | up to 0.6 larger |
| Ear underside to the bottom of the case | 28.5 / 18.5 mm | up to 29.5 / 27 |
| Horn | round, 22 mm OD, 2.5 thick / two-arm, 1.6 thick | large up to 24 OD and 2.9 thick. Trim the small arms to 10.5 mm from the centre |

Only the case sizes are published by the seller. Hole and shaft positions were scaled from its top-view photos. **I found no drawing for horn height, horn thickness or horn holes, so those are estimates.** Put your readings in `measured.json`, for example `{"large": {"horn_face": 15.6}}`, then rebuild. Names are in `SERVO` in [rack.py](rack.py).

The drums use the supplied horns. No printed part has a spline.

## Print

PETG, 0.4 mm nozzle, 0.16 mm layers, 4 walls, 40% infill, no supports. STLs are already turned the right way up. **They have not been sliced.** All parts solid would weigh 1.23 kg, so allow one full spool.

1. [fit_coupon](stl/fit_coupon.stl). Notches mark the hole groups, smallest first. Adjust the pilots in `rack.py` if needed.
2. One large and one small `cradle`, `guard`, `drum` and set of `shim`, plus both `centre_plug` tools.
3. One `link_base`, `link_lid` and two `link_shuttle`.
4. The rest, only after one of each drive turns freely. Quantities are in [rack.json](rack.json).

## Drill

[drill.csv](drill.csv) has every hole measured from the left and motor edges. [base_drill.dxf](base_drill.dxf) and [sled_drill.dxf](sled_drill.dxf) are 1:1.

- Use the [bench board layout](../bench_fit/README.md). The base is 400 × 711.1 × 12 mm, raised on four 71 mm blocks. Allow an 83 mm clamp opening plus the thickness of the desktop.
- **Sled:** 376 × 109.5 × 6 mm flat plywood.
- Counterbore the 34 small base holes **from below, 8 mm wide and 3.5 mm deep**. Screw heads then stay inside and the board lies flat.
- Drill the 12.5 mm RUN pin hole through sled and base together, with the sled in its rails and its front edge 40 mm back from the rail stops. Slide it to the stops and drill the SLACK hole through the same sled hole.

## Assemble one drive

1. Bolt the cradle to the sled with its two diagonal screws, **heads below, nuts on top**. The gap below the sled is only 3.5 mm.
2. Off the servo, put the horn on the flat side of the drum. Push the centre plug through until its cone sits in the horn's screw hole. Fasten, then remove the plug.
   - Large: four M2×10 from above through the slots, nuts under the horn. Open the horn holes to 2.2 mm.
   - Small: two M2×6 from below, through arm holes 5.6–7.7 mm from the centre, into the narrow slots.
3. Put shims under both ears until the drum's flat underside is **47.3 mm (large) or 44.3 mm (small)** above the sled. Drop the servo in and lead its cable through the front window, back beside the case and out at the rear.
4. Tie the line above the drum and seat the knot in its pocket. It must not pull through the 1.4 mm hole.
5. With the servo unpowered and the line slack, fit the drum so the knot is at the **released** mark on the guard, then fit the centre screw.
6. Lower the guard over the line. Turn the drum by hand through the whole range. The gap must stay even, and a piece of the real line must not fit between flange and guard.

The two dots beside the guard opening are the knot angle when released and after 150° of pull. Pulling is clockwise from above. There is no mechanical stop on the drum.

## Screws

The rack alone uses **142 M3 screws and 94 M3 nuts, 64 M2 screws and 20 M2 nuts**. Exact counts are in [bom.csv](bom.csv).

| M3 length | Needed | In the [M3 kit](https://www.amazon.com/dp/B0GV4K44W2) | Use |
|---|---:|---:|---|
| 8 | 32 | 40 | guards, link lids |
| 10 | 16 | 40, the hand takes 8 | MG996R ears |
| 12 | 18 | not confirmed | link trays, port blocks. reserve the 16 and 20 mm screws for other joints |
| 16 | 26 | 30 | drive feet, rails |
| 20 | 30 | 30 | beams and hoods. No spare |
| 30 | 20 | not confirmed | equalizers, five each |

- The [M2 kit](https://www.amazon.com/dp/B082XRX17Z) has 30 of each length. This needs 20 × 6, 12 × 8, 28 × 10 and 4 × 12 mm. **No low-head M2×6 pack is needed** if the small horn sits at 14.4 mm or higher.
- For the complete hand, check [the combined counts](../order/fasteners.csv). The panel consumes the four remaining M3×16. The stand takes two extra M3×20 beyond the kit. Reserve 20 M3×30 for the four splitters.
- Try the ear screws supplied with the servos first. That could save the 16 M3×10 and 12 M2×8.
- Feet, guards and lids went from four screws to two on a diagonal. At 13.8 N of line pull a foot screw sees about 15 N.
- I kept four screws on beams, large servo ears and large horns, and five on each equalizer. Those joints carry the line load.

## Lanes

| Lanes | Path after the drum |
|---|---|
| 5–8, long fingers | Bare line straight into the [equalizer](../equalizer/), which has its own break pins. Two tubes leave each. Lane 5 is mirrored |
| 1, 4 | Thumb link tray, then a single port block. |
| 2, 3, 9, 10 | [Preloaded spring cartridge and line hood](../short_lanes/README.md), break link, then a single port block |

- **Link tray:** two shuttles joined by a loop of thread around two M2 posts, 20 mm apart. Change the loop to change the strength. It has 53 mm of slide, more than any drum can pull. Notches are 9 mm apart.
- **Gauge:** put `gauge_eye` on the line and hang a scale from it, on an isolated fixture and not on the hand.
- **Magnetic release:** the older [release](../../release/) fits the same holes and line height, and it is adjustable. I checked it for space in lanes 4 and 9.
- **Equalizer:** three 2 mm `eq_spacer` strips bring its line port to the right height. Five M3×30 go through equalizer, spacer and beam.
- **Changed interface:** copy the new `interface.json` over [equalizer_interface.json](equalizer_interface.json) and rebuild. The beams and drill files follow.

Port positions are in [ports.csv](ports.csv). Use [the installed lengths](../bench_fit/lines.csv) for all 14 tubes. The deck and sole put the hand axis 143 mm over the desk, 60 mm over the rack base. The bench is for horizontal motion checks only.

## Slacken all lines

1. Remove motor power. Keep hands out of the space in front of the drives.
2. Push the sled back slightly to unload the red pin, and pull the pin up.
3. Let the sled move toward the hand to its stops. Put the pin back in to hold it there.

Without step 2 the pin could need up to about 76 N to pull. This is not an emergency stop. 40 mm covers the 36.7 mm a large drum pulls in 150°, but not the 44 mm of a full 180°.

## Checked

`report.json` has the details.

| Check | Result |
|---|---|
| Collisions, all parts, sled at 0, 20 and 40 mm | none |
| Drums and horns turned through 180° | no contact with guard, cradle or case |
| Bare lines | clear, at least 1.6 mm to any screw head |
| Screw lengths and unit holes | all fit on paper |
| Line kept in its groove | 0.45 mm gap for a 0.5 mm line |
| Travel left, six short lines | 6.20–8.75 mm nominal, 1.02–6.50 mm in the adverse case at 150°. Pull limits still apply |
| Travel left, long lines | 2.9 mm reported by the equalizer's author. The drum radius is unchanged |
| Fourteen tubes to the wrist | 5.4 m in total, closest pair 1.1 mm apart, tightest bend about 108 mm |
| Highest line pull used | 13.8 N at a large drum if an equalizer pin breaks. Plastic stress stays at or below 4 MPa by hand calculation |

## Open problems

1. **No break thread has been chosen or tested.** At 7.65 N working pull it must break between 9.6 and 12 N every time. Thumb side is similar. The alternative magnetic release would need its own test. The cartridge spring runs out of travel and cannot limit a jam.
2. **Servo stall is not covered.** A stalled MG996R could pull about 63 N at 4.8 V, five times the loads used here.
3. **Slack can still tangle a line.** Test 50 slack and re-tension cycles by hand.
4. **Measure actual leads before cutting.** Allow the full service loop to the board, including the sled ties. See [installed lengths](../power/leads.csv). For 175 / 300 mm leads, extend six channels with 160–190 mm tails.
5. **Two screw lengths are unconfirmed.** I could not see how many M3×12 and M3×30 the M3 kit holds. Check the listing before buying.

## Rebuild

```sh
PY=python
$PY build.py     # stl/, step/, json, csv, dxf
$PY check.py     # report.json, exit code 1 on a failed check
$PY render.py    # pictures
```

## Sources

- Case size and 180° listing: Waveshare [MG996R](https://www.waveshare.com/product/robotics/motors-servos/servos/mg996r-servo.htm) and [MG90S](https://www.waveshare.com/mg90s-servo.htm). Their photos show the ear holes and supplied horns. TowerPro lists the same case sizes for [MG996R](https://towerpro.com.tw/product/mg996r/) and [MG90S](https://towerpro.com.tw/product/mg90s-3/).
- About 120° of rotation: [MG996R sheet hosted by Cornell](https://people.ece.cornell.edu/land/courses/ece4760/FinalProjects/f2017/kmv48_rp625/kmv48_rp625/kmv48_rp625/MG996RTowerPro.pdf).
- Ear heights of similar servos, used only as a guide: [OpenSCAD MCAD](https://github.com/openscad/MCAD/blob/master/servos.scad), models of the SG90 and Futaba S3003.
- Lanes, forces and travel: [motion.csv](../../../shopping/budget/motion.csv) and [engineering.md](../../../shopping/budget/engineering.md).
