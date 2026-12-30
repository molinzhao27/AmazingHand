# Resting curl of the right hand

Joint angles for the hand's natural rest pose, solved from two photos (`relaxed` = IMG_6881, primary; `less_curled` =
IMG_6879) and sized from four open-hand photos. The photos are private and not here; the picked pixels are in
`observations.json`.

This fit calls the primary photo `relaxed`. The integrated hand uses it to set `rest` in [profile.json](../../profile.json), refined against the silhouettes. The profile's separate `relaxed` is an earlier shape study. The more open photo sets `easy`.

| deg | relaxed MCP / PIP / DIP | total curl (5-95 %) | less_curled MCP / PIP / DIP | total curl (5-95 %) | seen in the photos |
|---|---|---|---|---|---|
| index | 19 / 28 / 13 | 60 (55-66) | 20 / 14 / 4 | 38 (32-44) | whole finger |
| middle | 22 / 29 / 17 | 68 (60-74) | 22 / 14 / 6 | 42 (33-45) | tip edge only; fully hidden in less_curled |
| ring | 22 / 29 / 14 | 65 (56-71) | 22 / 17 / 11 | 50 (42-57) | tip and part of the middle phalanx |
| little | 20 / 30 / 20 | 70 (66-77) | 20 / 18 / 11 | 49 (43-56) | tip only |

| deg (5-95 %) | relaxed | less_curled |
|---|---|---|
| thumb metacarpal, radial / palmar abduction | 23 (0-43) / 17 (8-27) | 35 (21-45) / 9 (2-17) |
| thumb MCP / IP flexion | 17 (-6-34) / 22 (-11-44) | 12 (-7-30) / 13 (-10-33) |
| thumb nail direction (0 dorsal, 90 radial) | 69 (53-87) | 65 (47-83) |
| wrist extension | 16 (10-22) | 30 (23-36) |

Frame: origin at the wrist crease centre, +x toward the little finger, +y distal along the dorsal line of the
metacarpals, +z dorsal. Flexion is relative to the previous bone; 0 is straight. Side angles, joint positions in mm,
pixels and every interval are in `findings.json`.

## How far to trust it
- **Index: good.** Seen side-on; about 4 deg error per joint.
- **Middle, ring, little: total curl is good, the split is not.** The knuckles are hidden behind the index. The split over
  MCP, PIP and DIP is the natural one with the photo's total; single joints can be off by about 10 deg.
- **Thumb flexion: weak.** The camera looks at the thumb nail, so the flexion points along the line of sight. The MCP and
  IP intervals include straight. A photo from the palm or finger side would settle it.
- **Side spread and wrist tilt to either side: not measured.** They stay at their assumed values (sigma 5-8 deg).
- The hand hung free, thumb side up, about 6 to 12 cm over the table. Palm-down rest may differ by some degrees.

## Checks (`findings.json`, `checks`)
- Camera: the ruler ticks come back to 0.11 mm and the table points to 1.3 px. The 7 x 7.5 in overlay solves to
  7.24-7.28 x 7.56-7.61 in in four photos; the labels appear rounded to half inches.
- The rounded angles above land 3.4 px (relaxed) and 2.9 px (less_curled) rms from the picked joints, under 1 mm. Swapping
  the two profiles gives 19 and 18 px, straight fingers 41 and 28 px.
- Depth ambiguity: five starts from -20 to 60 deg of hand roll end in the same solution. Rolls of about 5 to 20 deg fit
  almost as well; over that range the index moves by under 1 deg, the little finger's split by up to 16 deg.
- Synthetic hands with known angles and the same pixel noise (60): rms error 4 deg index, 10 deg hidden fingers, 12 deg
  thumb flexion, 4 deg wrist extension.
- A skin mark near the thumb base, not used in the fit: its two sight lines pass 1.0 mm apart, but they meet at bone depth
  instead of on the skin. The thumb base may be about 1 cm off in depth.

![Fit against the picked pixels, and the recommended poses](evidence.png)

## Run
```
uv run --with numpy --with scipy --with matplotlib python fit_rest.py    # about 40 s; rewrites findings.json, evidence.png
```
`register_table.py` made `registration.json` (matched wood-grain points, no image content) and needs the photos.
