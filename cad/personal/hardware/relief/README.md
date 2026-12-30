# Gang release

One push bar that separates all ten [magnetic couplers](../release/README.md) and latches them apart.

**Checked in CAD, by calculation and in the slicer. Nothing has been printed, assembled or pushed. It is a convenience, not an
emergency stop, and has no safety or force rating.** It does not switch anything off.

![Parked, latched, and sections through one lane](preview.png)

## How it works

- **Parked,** the bar sits behind every tab, even one pulled fully in. The tabs move freely below it, and can still be pushed one by one.
- **Push:** the bar moves 45.1 mm towards the hand, takes along each tab it meets and stops on the two posts.
- **Latched:** a printed spring finger rises behind each shoe. The hand halves stay at the hand end, so the servos cannot pull the fingers.
- **Slack servo line:** the original coupler does not separate then, because the drive half simply follows. The replacement lid has a
  small bridge in its slot that stops the drive half first. A 2.8 mm gap is left and the latch keeps it open.

**All ten lids must be replaced.** With the original lid a slack line can stay joined.

## Numbers

| | |
|---|---|
| Push | up to 19 N per tab. **Up to 192 N if all ten let go together, 96 N per hand** (about 10 kg each) |
| When that happens | with all fingers straight, as the tabs then line up. Otherwise they let go one after another |
| Left on the latches | about 25 N in total, all lines slack |
| Clearance over the sweep | 0.7 mm above the lids, at least 5 mm to springs, drawbars, sheaths, shelf and remaining screws |
| Rails | 3.5 mm beside the couplers. **No new holes** in board or shelf |
| Print | 95 g and 4 h 20 min for bar parts and rails; 7.8 g and 30 min per lid. PETG, no supports |

Forces are calculated for couplers set to 10 N with tab friction 0.35. A stronger setting needs more push.
The push was not made lighter by staggering the blades: every 1 mm of stagger takes 1 mm off the gap that a slack line needs.

## Parts

| Qty | Part |
|---|---|
| 10 | `lid_stop`, instead of `lid` from `../release/stl/` |
| 1 each | `comb_left`, `comb_right`, `rail_left`, `rail_right`, `shoe_left`, `shoe_right` |
| 1 | Aluminium flat bar 20 x 5 x 380 mm |
| 6 + 6 | M3x12 button head screw and nut: combs to bar |
| 4 + 4 + 4 | M3x10 button head screw, nut and thin washer (0.5 mm): bar to shoes |
| 4 + 4 | M3x16 button head screw and nut, threadlocker: cross screws of the shoes |
| 4 | M4x70 screw, instead of the outer pillar screws at y 190 and 323 |

M4x70 allows for a 12 mm board, 42.3 mm spacer, 4 mm shelf and 5 mm rail foot, plus a washer and a nut. Use the bottom washer under the nut only. The rail head seat is 8.5 mm across. Omit a washer at the head or use a narrow one up to 8 mm OD. A standard 9 mm washer will foul the rail. Measure the stack first.
All STL files are already the right way up.

## Install

Servos off and lines slack.

1. **Lids:** fit `lid_stop` with the couplers' own screws. The orange tab goes in front of the bridge, the drive half's short tab behind it.
   Slide both halves by hand. The drive half must stop against the bridge.
2. **Check the zero:** with the finger straight the tab must stand at 0. The joined pair can now pay out only **1.35 mm past 0, not 5**. Beyond
   that the joint opens. Correct the line length.
3. **Bar:** clamp the combs under the bar with their blades flush with its rear edge, outer blade centres 44.46 mm from the bar's left end and
   34.46 mm from its right end. Use them as drill guides, 3.4 mm. Then two holes at each end, 10 mm from the end, 4.5 and 15.5 mm from the rear edge.
   All positions are in [relief.json](relief.json). Deburr, and round the ends.
4. **Shoes:** put each on its rail, fit the two cross screws from outside and the nuts inside. Do not tighten: it must slide under its own weight. Secure the nuts.
5. **Rails:** posts towards the hand. Replace one pillar screw at a time so the shelf stays supported.
6. Nuts into the shoes, washers under the heads, bar on top. Before tightening the combs push them back against their screws.
7. Slide the bar through its whole travel. It must not touch a lid, and both latches must click.

## Use

- **Release:** cut the servo power as well. With **both hands**, thumbs or palms on the posts and fingers behind the bar, squeeze until both sides click.
  Pushing the bar without holding the posts would move the whole board, so clamp it if you want to push.
- Look at both latches and at all ten joints. One click is not enough.
- **Reset:** servos off, lines paid out, cause found. Press both latch fingers down and slide the bar back. **Treat this as reconnecting:** a drive
  half that rests on the bridge can snap back to its magnet as soon as the bar moves away. Re-arm the others with the key as before.

## Limits

- **One hand is not reliable.** The bar can jam when pushed more than about 100 to 145 mm away from the load, at friction 0.35 to 0.25. The outer tab is 155 mm from the middle.
- **It needs a person and takes a moment.** It does not replace a power cut or the automatic release of each coupler.
- **It frees the desk end only.** A sheath that binds, or a caught line, still holds the finger.
- The bridge touches the drive tab over only 1.2 mm of height. Check that contact on a printed coupler first.
- The latch fingers bend 0.42 % at each use. Wear, creep, dirt and tolerances have not been tested. A small gap error anywhere takes
  directly from the 2.8 mm.
- Keep fingers out from between bar and posts: the gap closes completely.

## Test before relying on it

1. One coupler with `lid_stop`, servo line loose: push the tab to the end 20 times. It must part every time.
2. Whole bar, servos unplugged, all tabs at 0: measure the push at each end with a luggage scale. Stop above 100 N per hand.
3. Again with the tabs at mixed positions, then with all servo lines slack. All ten joints must be open with both latches in.
4. Latched, pull each servo line by hand. No hand half may move.

## Rebuild and check

From `cad/personal`, with the project's Python:

```sh
python -m hardware.relief.relief            # stl/, step/, relief.json
python -m hardware.relief.test_relief       # clearance.json
python -m pytest -q hardware/relief/test_relief.py    # 16 checks
python -m hardware.relief.check_slicing     # Kobra X, PETG: slicing.json, projects in plates/
python -m hardware.relief.render            # preview.png
```

The slicer now compares the complete XY outline of each part against its placed hull. The L-shaped rails pass this check. Both plates show the same bed temperature warning as the couplers. Verify the actual spool and build surface before printing.

## Sources

- Tab positions, travel, line height and lid: [release.py](../release/release.py). Push and magnet pull: [force.json](../release/force.json).
- Lanes, shelf, pillar holes, sheath routes: [paths.py](../layout/paths.py) and [board.py](../layout/board.py). Springs and drawbars: [module.py](../splay/module.py).
- Stiffness used: aluminium 70 GPa, PETG 1.8 GPa, my handbook values. Screws and bar are standard sizes; prices and stock were not checked.
