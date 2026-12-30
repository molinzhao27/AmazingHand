# Slicing check for the Kobra X

Slices the committed STLs with the real Anycubic Slicer Next CLI and checks the G-code. **Nothing here has been printed.**
Times and weights are the slicer's estimates.

    .venv/bin/python cad/personal/printing/check_slicing.py              # writes report.json, about 40 s
    .venv/bin/python cad/personal/printing/check_slicing.py --save-3mf   # also keeps the arranged projects in plates/

It needs macOS, Anycubic Slicer Next in `/Applications`, and `trimesh`, `shapely` and `networkx`. Each slicer call stops after
240 s, has no network access and uses an empty settings folder. G-code is deleted with the temporary folder.

Settings: Kobra X, 0.4 mm nozzle, Anycubic PETG preset (230 °C, textured plate 75 °C), 0.16 mm Standard, 4 walls, 40 % infill,
3 mm outer brim, one filament. Everything else is the stock preset.

| Plate | Parts | Supports | Time | PETG |
|---|---|---|---|---|
| `coupon` | pin fit coupon | none | 14 min | 1.9 g |
| `bench_index_coupon` | 4 index parts + coupon | none | 57 min | 14.1 g |
| `wrist_A_B` | wrist A and B | none | 1 h 16 min | 22.6 g |
| `fingers_19` | all finger and thumb parts | none | 3 h 57 min | 57.5 g |
| `open_palm` | palm | tree, from the plate only, blocked in the spare line holes | 3 h 55 min | 49.6 g, 12.4 g of it support |

The five-line test hand uses the last three plates for 22 parts, 9 h 8 min, 129.7 g. The bench plate is extra.

## Print order

1. `coupon`, to choose the pin hole sizes. If they change, rebuild the STLs before going on.
2. `bench_index_coupon`, one complete finger with the hand's own index parts.
3. `wrist_A_B`, `fingers_19`, then `open_palm`.

Open a project from `plates/`, check that the printer, PETG and plate type match yours, slice, and look through the layers. The
projects hold settings and models but no G-code.

## Look out for

- **Palm line holes:** all ten 2.6 mm wrist holes slice free of support, and the script checks each one. Four of the five spare
  holes run into a beam 12.4 mm up, and the slicer used to fill three of them to hold up that ceiling. The script now adds two
  small support blockers there, only in the slicer project; the STL is unchanged. **Slicing `open_palm.stl` yourself brings the
  support back**, so use `plates/open_palm.3mf`. The blocked ceilings bridge 2.6 mm and may sag a little inside holes nobody uses.
  Do not drill these holes through: the beam is behind them.
- **Palm supports:** four spots start in mid air and all have support below, the same as without the blockers. One
  beam underside next to a spare hole, 13 mm up, has 70 % support instead of 81 %. The thumb and finger sockets rest on tall trees, so
  watch the first layers and remove the support gently.
- **Finger parts:** the bases, proximal and middle parts have a thin bridge near the top, about 5 to 7 mm across the fork. Check
  it on the bench finger first.
- **Bed temperature warning:** `bed_temperature_too_high_than_filament` appears on every plate. Anycubic's own Kobra X PETG preset
  sets a 75 °C bed and a 60 °C softening point, and the slicer warns whenever the bed is hotter. Its message is about the nozzle
  clogging in a closed printer. The Kobra X preset is an open-frame machine, so print without an enclosure. The temperatures are
  Anycubic's, unchanged, and the warning stays in the report. Follow your spool's label if it gives a lower bed temperature.
