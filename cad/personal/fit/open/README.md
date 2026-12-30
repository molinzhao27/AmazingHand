# Open-hand sizing (right hand, from photos)

Six views calibrate the same tabletop. Three back-of-hand views and one palm-up view constrain the open shape. Two side views provide additional cues. Only numerical observations are included.

| File | What it is |
| --- | --- |
| `measurements.json` | **Result**: `value` and `u95` (95% half-width) for positions, lengths, widths |
| `landmarks.json` | Hand-read pixel marks |
| `observations.json` | Camera poses, height map and finger edges extracted from the photos |
| `extract.py` | Photos to `observations.json` (`--photos DIR`, private photos needed) |
| `measure.py` | JSON to `measurements.json`; `--check` recomputes and compares (about 15 s, no photos) |

Run with `uv run --with numpy --with scipy --with opencv-python-headless python measure.py --check`.

**Frame:** origin at the wrist-crease centre, +x to the pinky, +y distal through the middle MCP, +z dorsal.
z = 0 is the table (volar contact) plane, not the height of the crease. Joint points are on the dorsal skin, so a joint axis sits
roughly half a finger thickness below them.

## Result (mm)

| Digit | MCP-PIP | PIP-DIP | DIP-tip | MCP-tip | Width PIP / DIP / pad |
| --- | --- | --- | --- | --- | --- |
| Index | 45.8 ± 2.5 | 27.9 ± 1.5 | 26.0 ± 1.2 | 99.7 ± 3.5 | 22.8 / 20.2 / 18.6 |
| Middle | 50.2 ± 2.7 | 30.2 ± 1.3 | 30.0 ± 1.6 | 110.5 ± 3.8 | 22.7 / 19.2 / 19.5 |
| Ring | 43.7 ± 2.7 | 31.5 ± 1.4 | 29.6 ± 1.4 | 104.7 ± 3.5 | 22.0 / 19.6 / 19.4 |
| Pinky | 28.9 ± 2.7 | 23.2 ± 1.3 | 27.6 ± 1.4 | 79.6 ± 3.3 | 19.5 / 17.4 / 17.4 |

Finger widths are ± 0.9. Hand length (crease to middle tip) 200.6 ± 5.2; crease to middle MCP 91.2 ± 3.7; breadth across the
knuckles with soft tissue 95.8 ± 2.8; wrist-crease breadth 67 ± 5. Thumb from the side views: IP-tip about 37, MCP-IP about 39, IP width about 30.

## Evidence

- **Registration:** 260 table-grain tracks tie all six views together (median error 0.9 px). The ruler ends land on the same table points in every view to about 1 mm.
- **Ruler scale:** the ticks count half-inches from the lower dot and the last interval is oversized, giving an estimated 7.62 in for the line labeled "7½ in". Using the label literally would reduce the estimates by 1.6%.
- **Elevation:** the hand held still over the three dorsal shots (skin rays miss each other by 0.2 mm), so heights are triangulated. Table points used as a control come out at 0.0 to 0.2 mm. Reading straight off the table ruler overstates hand length by about 7 mm and wrist breadth by about 3 mm.
- **Perspective:** camera tilt is 4 to 8 degrees and is solved, not assumed. Changing focal length from 1400 to 1650 px moves hand length by 0.2 mm.
- **Cross-check:** the separate palm-up photo gives hand length 199 ± 8 and knuckle breadth 94 ± 3.

## Limits

- **Scale is the main risk.** At this tick scale the "7 in" line is 7.34 in, which nearest-half rounding would label 7½. Either the app rounds down or the true scale is at least 1.2% smaller. A 1.2% (1 sigma) scale error is in every `u95`. One caliper reading, such as index PIP width, would settle it.
- MCP centres are read from knuckle marks (ring and pinky repeat only to about 2 mm). The pinky MCP-PIP length is the weakest finger length.
- The thumb is bent and partly hidden by the ruler label. Its dorsal heights (about ± 11) are not usable as thickness, and its CMC joint is not visible, so none is given.
- The dorsal-view wrist breadth (76) includes the thumb-base flare; use the palm-crease 67.
- `width.pinky.proximal` runs into the web and reads high. `hand_depth_mcp_oblique_upper_bound` (40) is an oblique view, not palm thickness.
- Heights in the palm-up and side views are assumed (their spread is in `u95`). Fingers were spread, so `splay_deg` describes this pose only.
