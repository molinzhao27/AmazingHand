# Fingertip links with a shorter DIP lever

Four replacement parts for the bottle grip: `index_distal`, `middle_distal`, `ring_distal`, `little_distal`. The bend line now enters the fingertip link closer to the DIP pin. **CAD and slicer checks only. Nothing has been printed, threaded or loaded.**

| At the [bottle pose](../target.json) | Index | Middle | Ring | Little |
|---|---:|---:|---:|---:|
| DIP arm before, mm | 4.755 | 4.664 | 4.828 | 4.573 |
| DIP arm now, mm | 3.541 | 3.252 | 3.531 | 3.615 |
| **Now / before (goal 0.70)** | **0.745** | **0.697** | **0.731** | **0.790** |
| At rest | 0.742 | 0.696 | 0.729 | 0.802 |
| At the fist | 0.604 | 0.559 | 0.591 | 0.677 |
| Pull, rest to bottle, mm | 2.61 → 2.34 | 3.92 → 3.90 | 3.52 → 3.26 | 0.26 → 0.07 |
| Pull, rest to fist, mm | 19.18 → 17.76 | 20.42 → 18.70 | 18.77 → 17.28 | 15.03 → 14.12 |

Only the middle finger reaches 0.70. The pin sets the limit for the others: going closer would leave less than 0.65 mm of plastic between the line and the pin bore.

## For the force model

- [travel.json](travel.json): `digits.<name>.poses.bottle.arms_mm.after` is torque per newton of line for `[side, MCP, PIP, DIP]`. It also has every standard pose, pulls from rest, and a DIP sweep from 0 to 75°. No friction or stretch.
- [changes.json](changes.json): part name to bone, operation and STL. Paths start in this folder. The STLs are in mm, in the hand frame at rest.
- `digits.digit.flexor_at` and the MuJoCo model still describe the old route. Do not mix them with these parts.

## What changed

- The tunnel is 1.98 mm below the pin axis (was 3.00 to 3.59) and 1.2 mm wide (was 1.7). The groove round the pin is deeper on the palm side only.
- The mouth keeps the 0.8 mm wear radius of the other link mouths. A 1.2 mm radius would raise the bottle ratios by 0.04 to 0.05.
- The outside, pin holes, stops, elastic tunnel, clamp screw and the pocket's place along the finger are unchanged. The pocket is up to 1.6 mm deeper.
- No other part changes. Moving the middle link's tunnel too could reach 0.70 on the index and ring, but the PIP arm would drop by about 1.0 mm at straight.

## Checks

[report.json](report.json), nominal geometry, all passing:

- **Motion:** 677 poses per finger, including every hand motion, rest to bottle and the full DIP range in 1° steps. No overlap with any other part. Both stops still work.
- **Line:** about 435 poses per finger out to the joint limits. The line stays outside the plastic within the hand's existing 0.20 mm centre-distance rule.
- **Access:** a 0.7 mm wire path through the bent joint is clear and a 3.2 mm stopper drops into its pocket.
- **Slicing:** [slicing.json](slicing.json). The bend tunnel passes a 1.0 mm line as sliced and 0.64 mm in the assumed bad print. No supports. The plate takes 34 min and 7.2 g.

## Print and fit

1. Open [plate.3mf](plate.3mf) or use `print/*.stl` as oriented, palm side down. PETG, 0.16 mm layers, four walls, no supports. The slicer warns that the bed is hot for the filament. Check the temperatures.
2. Print one index link first. With the part loose, pass a 0.7 mm wire through the bend tunnel. Reprint if it does not go. **Do not drill the tunnel through the mouth:** a straight 1.0 mm bit cuts into the wall at the pin.
3. Smooth the rounded mouth. In a fist the line turns about 60° there, up from about 14°.
4. Feed the line with the DIP bent about 35°, or before fitting its pin. At straight the two tunnels do not line up.
5. Slacken the DIP elastic to about 74% (index), 70% (middle), 73% (ring) and 80% (little) of its present tension. Otherwise the fingertip rests too straight.

## Limits

- **Fist:** the pose is still reachable, but the DIP has less leverage there. Even with the elastic slackened as above, that joint needs about 1.18 to 1.25 times the line tension it needs now. It may close late.
- **PIP near straight:** its arm is unchanged at rest, bottle, curl and fist. Below about 10° of PIP bend it falls by up to 0.9 mm. With MCP and PIP both near straight, the MCP arm falls by up to 0.3 mm.
- **Loose line:** the conservative pinch angle for the closing DIP faces drops from about 70° to 66.5°, just past the 66° fist target. Do not drive to the stop.
- **Strength:** the pin wall is 0.66 mm at its thinnest. No stress analysis was done.
- **Other versions:** the check-cord fingertip links and the tapered return strips were tuned for the old route. They need their own update.

## Rebuild

From `cad/personal`. macOS and Anycubic Slicer Next are needed for the slicing step only.

```sh
python -m hardware.grip.distal.build
python -m hardware.grip.distal.check      # about 2 min on two cores
python -m hardware.grip.distal.slicing
python -m pytest -q hardware/grip/distal/test_distal.py
```

`HAND_CACHE=/path/to/out/hardware` reuses existing part meshes, read only. Without it they are made from the STEP in a temporary folder.
