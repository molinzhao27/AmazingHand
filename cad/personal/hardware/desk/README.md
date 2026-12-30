# Desk rack for ten tendon drives

Production candidate for ten **Feetech STS3215-C001** servos (7.4 V type, 1:345), run from an isolated 6.0 V rail. Two five-servo modules and a wiring tray, 365 x 78 x 66 mm. **CAD and slicing only. Nothing has been bought, printed or powered.** Print the one-servo cell and measure the first servo before the full rack.

| Covers on | Covers off, from behind |
|---|---|
| ![Rack](preview.jpg) | ![Open rack](preview_open.jpg) |

The servos hang shaft-up under a deck. Each line leaves its drum in a straight run to a sheath stop on the same deck, so line pull stays inside the module and the desk mount only holds the rack in place.

| | Flexors, IDs 1-5 | Small drums, IDs 6-10 (four spreads, thumb opposition) |
|---|---|---|
| Line radius | 6.75 mm | 3.25 mm |
| Travel | 27 mm in 229° | 5 mm in 88°, 10 mm in 176° |
| One servo count | 0.010 mm | 0.005 mm |
| Pull at rated / stall torque, 6 V | 58 / 240 N | 121 / 498 N |
| Torque limit for 20 N | 8% of stall | 4% |

- **Slack:** a keeper reaches into each groove, 0.9 mm from the drum. Two 0.5 mm lines cannot pass each other there, and the flanges overlap it by at least 1.6 mm. The small drum's upper flange has four screw notches, so there it overlaps only at the lobes between them. The slot where the line leaves is the only full opening.
- **Knot:** the line rises through a Ø1.4 hole and a figure-eight knot sits in a pocket on top. At full pay-out about 110° of dead wrap stays on a flexor and the knot faces the open back.
- **Adjustment:** an M3 x 20 jack screw moves each sheath stop 6.5 mm. Sliders lift out with the line still threaded.
- **Small drums turn either way** from centre. The sheath stop suits a clockwise pull, seen from above, which is also the servo's counting direction.

## Dimensions and where they come from

| Item | Used | Source |
|---|---|---|
| Case, shaft offset, 25T Ø5.9 spline, M3 x 6 shaft screw | 45.22 x 24.72 x 35, 10.11 mm | [Feetech C001 sheet](https://files.seeedstudio.com/products/Feetech/108090023_STS3215-C001_Datasheet.pdf), [Waveshare drawing](https://files.waveshare.com/upload/0/08/ST3215-2D.zip) |
| Front case holes | 20.7 x 20.5 mm, PA2.0 | Waveshare drawing, matches [SO-ARM100 CAD](https://github.com/TheRobotStudio/SO-ARM100/blob/main/STEP/SO100/STS3215_03a.step) |
| Horn | four holes on Ø14, Ø20 x 2.5 | Waveshare draws Ø19.2, SO-ARM100 Ø20 |
| Horn holes are M3 threads | **inferred** | drawn Ø2.5; [LeRobot](https://github.com/huggingface/lerobot/blob/main/docs/source/so101.mdx) uses M3 x 6 there |
| Horn top above the raised case face | 3.1 ±0.3, **measure** | models give 2.8 and 3.2, spline height allows 3.4 |
| 2.2 mm of plastic under the M2 x 6 heads | **inferred** | same as the SO-101 motor holder; hole depth is not published |
| Plug stands 8 mm off the case | **guess, measure** | leaves 7 mm to bend the wires |
| Adapter board | 42 x 33, holes 37 x 28 | [Waveshare](https://docs.waveshare.com/Bus_Servo_Adapter_A) |

The frame clears both published servo models. Those are for the same body, not the C001 itself.

## Buy

| Qty | Part | Use |
|---|---|---|
| 10 | Feetech STS3215-**C001**, 7.4 V, 1:345. Not C018 (12 V) | drives |
| 10 | 25T disc horn, M3 x 6 shaft screw | [one listing](https://openelab.com/products/seeed-studio-feetech-st3215-c001) includes 2 horns and 18 screws per servo; Feetech's own sheet says no accessories |
| 40 | M2 x 6 self-tapping | servo to deck |
| 20 | M3 x 6 cup-point set screw | flexor spools |
| 20 | M3 x 6 pan head, head up to Ø5.7 x 2.4 | small drums |
| 10 | M3 x 20 cap | sheath jacks |
| 12 / 8 | M3 x 16 cap / M3 x 10 cap | bars / keepers |
| 4 / 4 | M3 x 16 button / M3 x 10 button | covers, rear / front |
| 4 + 4 | M3 x 8 button + M3 nut | tray |
| 4 | M2.5 x 6 | adapter |
| 10 | 2.5 mm zip tie | sheath collars |
| 1 | Waveshare Bus Servo Adapter (A) | USB data |
| 1 | Isolated 6.0 V supply, 10 A, that cannot be set above 7.4 V | hand rail only |
| 2 + 1 | Fused branches + switch | one branch per module |

Ten servos draw about 5 A at rated load and 20 A stalled. Feed each module from its own fused branch and take only data and ground from the adapter. Do not run the full current through the adapter or one servo chain: the contact rating was not confirmed.

## Print

PETG, 0.4 nozzle, 0.16 mm layers, 4 walls, 40% infill, **no supports**. STLs are already in print orientation; counts are in [rack.json](rack.json). Sliced for the Kobra X, details in [plates.json](plates.json).

| Plate | Parts | Time | PETG |
|---|---|---|---|
| `0_first_fit` | one-servo cell, both spools, one slider | 3 h 54 min | 69 g |
| `1_frames` | 2 frames | 8 h 22 min | 173 g |
| `2_bars_keepers_tray` | 2 bars, 4 keepers, tray | 4 h 51 min | 89 g |
| `3_covers` | 2 covers | 1 h 43 min | 41 g |
| `4_spools_sliders` | 5 + 5 spools, 10 sliders | 2 h 53 min | 37 g |

The rack is plates 1-4: 17 h 47 min, 339 g. Watch the bridges at 37 mm (cable windows, 14 mm) and 48 mm (clamp flats, 22 mm).

## First servo

1. Measure horn diameter, thread, height above the raised face, and the plug. If the horn height is not 3.1 ±0.3, change `HORN_TOP` in `rack.py` and rebuild.
2. Print `0_first_fit` and assemble it as below. Try the small drum on the horn too; the cell's bar and keepers suit the flexor only.
3. The spool must turn freely by hand with both keepers on. Pull the line slack, shake the cell and re-tension 50 times. No line may leave the groove.

## Assemble

1. Set IDs 1-10 one servo at a time, alone on the bus. Centre each at 2048.
2. **Flexor spool:** hold the horn on it and drive four set screws from the horn side until flush. Press it on the shaft and fit the M3 x 6 through the middle. **Small drum:** fit the horn and its shaft screw first, then four M3 x 6 from above.
3. Push each servo up into its bay, shaft toward the sheath side, and fit four M2 x 6 from above. Do not overtighten; the case is plastic.
4. Thread the line up through the spool, knot it, pull the knot into its pocket.
5. Slide the front keeper in from the front with the line in its slot, then the rear keeper from behind. Bolt on the bar.
6. Thread slider and sheath, seat the sheath on the ledge, zip-tie the collar with the tie head away from the jack. Drop the slider in and fit the cover.
7. Fix the inner feet before the tray. Use 4.5 mm holes, tape, or a clamp on the flat of each outer foot.
8. Plug the servos from below. Cables run in front of the servos, through the side window and over the tray wall.

To replace a line, remove the cover and rear keeper only. To replace a servo, take off the bar and both keepers; it drops out below with its spool.

## Before it pulls a finger

- **The torque limit is mandatory.** Start at 6% on flexors and 3% on small drums, about 15 N. A stall would break the line, the small drum or the hand.
- Keep to one turn: ±1300 counts for a flexor. The multi-turn count is lost at power-off.
- **Bare PTFE is the weak point.** Its cut end carries 10 MPa at 20 N and will creep. Fit a metal ferrule before going higher.
- With the ferrule fitted, hang 40 N on one flexor and one small drum for an hour, the servo holding. Check the drum, slider, bar wall and knot for movement.
- Then test at the arm's real sheath bends, with motor temperature logged, before fitting ten.
- Give the arm and hand separate supplies and one shared stop that cuts the 6 V rail.

## Files

- `rack.json`: ports, line radii, bounds, counts, servo IDs. `rack.glb`: same frame in metres, Z up, 95 named parts. Drawn sheaths end at the ports.
- `rack.step` and `step/` in mm. `report.json` holds the checks: overlaps, a full turn with the horn 0.3 mm off, slider travel, tool access, part removal, load estimates and file readback.
- Not covered: printed tolerance, creep, wear, line stretch, servo dynamics, glove or arm clearance.

```sh
python rack.py
python check_rack.py ST3215.step STS3215_03a.step   # the published models are optional
python slice_plates.py
blender -b -P render.py -- hero out.png
```
