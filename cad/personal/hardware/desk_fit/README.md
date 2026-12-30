# Desk fit: the whole remote bench together

Do the rack, spread springs, couplers, gang release, shelf, board, combs and wrist stand fit each other, and can they be put together?
**Nominal CAD only. Nothing has been printed, assembled, pulled or powered.** The arm is not included.

**Result: no clash and no length to change** with the couplers at Y194 and the larger drums. One small addition is needed before
a coupler lid can be refitted on the shelf, and a few jobs have a fixed order.

## Do this

1. **Put a second M3 nut under each lid nut (20 extra).** Once a coupler is on the shelf, a loosened lid nut drops 2.7 mm onto the plate. The M3x20
   lid screw then reaches only 0.2 mm into it and will not catch. Two nuts stacked in the pocket give the full 2.4 mm. A longer screw would hit the shelf.
   First assembly off the shelf works as drawn.
2. **No normal washer under the four M4x70 heads** on the gang release rails. The pocket is 8.5 mm wide, an M4 washer is 9. Use none, or an 8 mm one.
3. **Spread-line jacks need an L key** (2.5 mm). The spring housing leaves 26.5 mm in front of the four jacks, so no straight driver. The key can swing at least 160°.
   The other six have 150 mm or more.
4. **Leave the 10 mm between spring plug and coupler bare.** A sheath stub there would stop the plug from coming out. With the plug drawn out 2.5 mm
   only 7.5 mm remain, too little for a finger: use the grooves on its rear face or small pliers.
5. **Changing one servo:** it cannot drop out below, as the desk README describes, while the module is bolted down. Take off cover, bar and keepers,
   lift the spool with its horn out upwards, lower the servo 3 mm and slide it out at the back.

## Order

1. Fill both rack modules, then bolt them down. Inner feet before the tray, which covers them.
2. Fit couplers and springs to the shelf while it is off the board. Their 28 nuts sit underneath, with 42 mm of height once it is mounted.
   Secure them so they stay put when a screw is loosened later.
3. Shelf on its nine pillars, then the gang rails, one screw at a time. Bar last: it must come off (four M3x10) before any coupler lid can.
4. Combs and stand, then the sheaths.

## Numbers

| Check | Result |
|---|---|
| 537 solids, every pair from different modules | no overlap |
| Line height and lane, rack to spring to coupler | same axis, with a 0.1 mm shim under the springs |
| Rack to spring / rack to shelf / spring to coupler | 26.5 / 13.0 / 10.0 mm |
| Couplers / springs side by side | 4.0 / 6.0 mm |
| Gang bar to coupler lids, whole stroke | 0.7 mm. The tightest gap between modules: check it on the first print |
| Sheaths to combs / shelf / gang release | 0.67 / 9.7 / 14.5 mm |
| Bare line to the nearest plastic, all travel | 0.19 mm, in the coupler's own line slot |
| Board feet to nearest M4 | 9.8 mm |
| Largest optional steel coil to rails, bar, shelf, screws | 9.0 mm |

**Ten lanes over all the line the drum can take in** (34.7 mm bend lines, 13.0 mm spread lines and thumb side), more than the budget uses: moving parts
stay 0.8 mm or more from other modules. The bend couplers keep 5.6 mm to their end wall, the spring drawbars 8.0 mm.

| Screw | Qty | Thread past the nut | Tip above the desk |
|---|---|---|---|
| M4x25 rack / combs / stand | 8 / 4 / 4 | 5.0 / 4.5 / 3.0 mm | 6.0 / 6.5 / 8.0 mm |
| M4x65 pillars, 9 without the gang release | 5 | 2.7 mm | 8.3 mm |
| M4x70 gang release rails | 4 | 2.7 mm | 8.3 mm |
| M3x20 couplers / M3x10 springs, into the shelf | 20 / 8 | 1.4 / 1.7 mm | - |

These need a 12 mm board, a 4 mm shelf and 42.3 mm pillars. Measure the real ones first.

## Not covered

Print tolerance, sag, creep, cables and plugs, hands and gloves, the strength of anything. The six 15 mm feet have no fixing in the layout.
Clashes inside one module are left to that module's own checks. The rack's STLs are checked by `desk/check_rack.py`, those of the release, relief, splay and combs here.

## Run

From `cad/personal`, with the project's Python:

```sh
python -m hardware.desk_fit.fit                          # about 1 min, writes report.json, exit code 1 on a failure
python -m pytest -q hardware/desk_fit/test_fit.py        # planted faults, about 20 s
```

Parts are built from the Python sources of [layout](../layout/scene.py), [desk](../desk/rack.py), [release](../release/release.py),
[relief](../relief/relief.py), [splay](../splay/module.py) and [bench](../bench/bench.py). No GLB or STEP is read. All values are in [report.json](report.json).
