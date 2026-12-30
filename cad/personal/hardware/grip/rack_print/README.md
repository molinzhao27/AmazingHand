# Print projects for the desk drive rack

Ten Kobra X projects for the parts in [../rack](../rack/), in exactly the quantities of [rack.json](../rack/rack.json). PETG, 0.4 mm nozzle, no supports.

**Sliced and checked only. Nothing has been printed.** Times and weights are the slicer's estimates.

![Plates](plates.png)

## Print in this order

Measure the servos first, as the [rack README](../rack/README.md) says. If a reading changes a part, rebuild the rack and run `plates.py` again before printing it.

| Project | Contents | Print | Time each | PETG each |
|---|---|---:|---:|---:|
| [01_hole_coupon](plates/01_hole_coupon.3mf) | rack fit coupon | 1 | 40 min | 11 g |
| [02_horn_coupon](plates/02_horn_coupon.3mf) | one drum of each size, both centre plugs | 1 | 40 min | 10 g |
| [03_shims_spacers](plates/03_shims_spacers.3mf) | all 60 shims, 12 equalizer spacers | 1 | 57 min | 11 g |
| [04_first_drives](plates/04_first_drives.3mf) | cradle and guard of each size, one link tray with two shuttles, port block, gauge eye | 1 | 5 h 25 min | 103 g |
| [05_large_drives](plates/05_large_drives.3mf) | 3 cradles, 3 guards | 1 | 6 h 30 min | 124 g |
| [06_small_drives](plates/06_small_drives.3mf) | 5 cradles, 5 guards | 1 | 8 h 11 min | 153 g |
| [07_drums](plates/07_drums.3mf) | 3 large, 5 small | 1 | 1 h 36 min | 26 g |
| [08_beams](plates/08_beams.3mf) | beams a, b and c | **2** | 6 h 56 min | 159 g |
| [09_links](plates/09_links.3mf) | second thumb tray, lid and 2 shuttles | 1 | 1 h 16 min | 26 g |
| [10_rails_ports](plates/10_rails_ports.3mf) | rails, glides, pin, 5 port blocks | 1 | 3 h 18 min | 70 g |

**These 11 prints take 42 h 25 min and 853 g.** The [spread cartridges and hoods](../short_lanes/README.md) need four spread_lane_first projects and one [two-hood plate](../delivery/plates/thumb_hoods.3mf), about 148 g extra. Skip drive_first when using these full rack plates. Have a second spool before the complete run.

**Stop after 01 and 02.** Try real M2 and M3 screws, the line and the tube in 01, and the supplied horns and plugs in 02. Change `rack.py` if they do not fit. The parts of 02 and 04 count toward the rack if they are good. Print 05 to 10 only after one drive of each size turns freely.

Open a project, check printer, PETG and plate type, slice, and look through the layers. The projects contain no G-code.

## What the audit found

| Problem | What these projects do | Better fix in the rack |
|---|---|---|
| **Guard screw holes started in mid air.** The guard prints roof down, so each 3.4 mm hole began as loose rings above the 6.2 mm head pocket | A 0.16 mm skin closes each hole for one layer. **Open it with a 3.4 mm drill** | Add the skin to `guard()` |
| **Small shims split in two on the first layer.** One wall beside the 2.4 mm hole is 0.05 mm and is never printed. The other is 0.45 mm | Finer first layer without edge shrink. The shim prints as a fragile open fork | Make both walls at least 0.9 mm, or make it an open fork on purpose |
| The shuttle's thread post hole also started in mid air | Slicer setting `counterbore_hole_bridging: partiallybridge` | none needed |
| A brim would leave a burr on the drum rim, which runs 0.45 mm from the guard | No brim on drums, plugs, shims and spacers | none needed |
| Port block: 0.4 mm wall beside each screw head is too thin, so a slit about 0.6 mm high opens there | Left as it is. It carries no load | Make the block 1 mm wider |

**Slicing the rack STLs yourself brings the first four problems back.** Use these projects.

## After printing

- **Guards:** drill out the two skins. Check that nothing hangs into the drum well.
- **Cradles:** the roof of each cable window is a bridge of up to 21 mm. It may sag a little into the window. Trim any loose strand before the lead goes in.
- **Beams, rails, port blocks:** their screw holes lie on their side and may sag at the top. Clear the 3.4 mm ones with a drill. The hole coupon only tests upright holes, so try the port block's M2 clamp screw on plate 04.
- **Drums:** scrape the bottom edge smooth and pass the real line through the 1.4 mm knot hole.
- **Beams and drilling:** the outer foot screws of a beam are 144 mm apart. PETG shrinks a little, so compare a printed beam with the drill template before drilling the board.

## What was checked

`plates.py` compares every sliced layer of each different part with its model. All checks pass: [report.json](report.json).

- No part or wall loop starts in mid air, no piece is loose, no support is used.
- Upright round holes stay within 0.03 mm of the model in the sliced lines.
- Walls are complete, except the port block slits above.
- Each saved project slices again with the same settings and weight, and has no G-code, personal text or printer address.
- Foot holes of the cradles, glides and beams match the spacing in `drill.csv`.
- The checker does catch both faults when the fixes are switched off.

**Not covered:** real shrinkage, bridge sag, stringing, warping, layer strength and screw grip. The slicer also gives its usual warning that the 75 °C bed is hotter than this PETG's softening point. Print without an enclosure, as noted in [printing](../../../printing/README.md).

## Rebuild

```sh
PY=/Users/molin/AmazingHand/.venv/bin/python
$PY plates.py                  # everything, about 70 s
$PY plates.py 01 02            # only these projects
$PY -m pytest test_plates.py   # about 5 s. Fails if the rack STLs have changed since
```

Needs macOS, Anycubic Slicer Next in `/Applications`, trimesh, shapely, manifold3d and matplotlib. The slicer runs one job at a time without network access, and each call stops after 240 s.
