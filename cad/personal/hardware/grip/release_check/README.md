# Release check: how hard may each drive be pulled?

One place to check the pull limits and break links for all ten drives and fourteen lines, by hand, with every motor unplugged.

**Calculated only. Nothing has been printed, pulled or measured. This is not a load rating and gives no permission to connect power.**

![Assist pull against drum pull](windows.png)

## Answer

- **No link can protect the assist lines at the bottle load.** The study pulls 8.75 N on each long drum. That puts 7.5 N on the assist line, up to 9.4 N with all tolerances, and its hand test cap is 5 N. A link there must hold at least 9.4 N, so it cannot also part below 5 N.
- **Provisional maximum: 3.6 N (366 g) on any long drum**, set by the little finger. A person stops there on a scale. No link enforces it.
- **First pull: stop at 2.1 N (214 g).** That stays under 5 N even if the output pulley sticks.
- **3.6 N will not hold the bottle.** It moves an empty finger to a fist, except that the middle needs its own 4.2 N limit. In the study the bottle slides 6 mm at 5.6 N, 2.2 mm at 8 N and passes the 2 mm screen only at 8.75 N.

| Drive | Stop, N | Stop, g | First pull, N | Empty fist needs, N | Study input, N |
|---|---:|---:|---:|---:|---:|
| Index | 4.3 | 438 | 2.5 | 2.9 | 8.75 |
| Middle | 4.2 | 428 | 2.5 | 3.6 | 8.75 |
| Ring | 3.9 | 397 | 2.3 | 3.3 | 8.75 |
| Little | 3.6 | 366 | 2.1 | 3.1 | 8.75 |
| Thumb bend, with a tested link | 3.6 | 366 | 3.6 | 3.3 to bend | 5.75 |
| Thumb side, with a tested link | 4.0 | 407 | 4.0 | 6.9 to hold it out | not in the study |
| Four spreads, locks in | **0** | 0 | 0 | | 0 |

For a linked test, the table's manual stop alone is insufficient. The installed sheet also limits each branch to its measured proof and the weakest break divided by 1.25. It rejects an upper break estimate or sample above the lower of half the weakest part, 12 N and the tube-adjusted 5 N assist or 8 N main cap. A 6 N assist link fails even if the equalizer card alone passes. Use the lower of the measured and modeled drum limits, and stop at the entered plan or sooner. See the [link trials](../weak_link/README.md) and [thumb return trial](../thumb_return/README.md) before cutting cord.

The little finger gets less because its tube bends most. If something pushes the finger open, tube friction makes the pull at the hand up to 18 % higher than at the desk.

## Can a link work?

"Room" is the cap divided by the lowest allowed link force. A link with the permitted 20 % spread needs at least 1.22.

| Line at the study input | Working, N (worst) | Link must hold, N | Cap seen at the desk, N | Room | Link possible? |
|---|---:|---:|---:|---:|---|
| Four assists | 7.5 (9.4) | 9.4 | 4.2–4.9 | 0.45–0.52 | **No** |
| Index, middle main | 5.0 (6.4) | 6.3 | 7.8 | 1.24 | Barely. No for the worst unit |
| Ring, little main | 5.0 (6.4) | 6.3 | 7.3, 6.8 | 1.15, 1.08 | Too narrow |
| Thumb bend | 5.75 (5.8) | 7.2 | 7.5 | 1.04 | Too narrow |
| Thumb side, held out | 6.9 (10.2) | 8.6 | 6.2 | 0.73 | **No** |
| Spreads, if ever pulled | 7.6 | 9.5 | 6.2–7.0 | 0.65–0.74 | **No** |

**Judged by the 12 N ceiling alone,** the assist link fits as drawn (9.4 to 12 N) but not on the worst unit (11.7 to 12 N). Up to 7.2 N on the drum would fit every unit. The 12 N figure is unproven: it needs every part of that line to survive 24 N in a test.

**The parts on the list cannot reach the low forces either:**

- **Pencil lead:** the narrowest tongue breaks at about 6.3 N with the weakest lead allowed. The assist needs 4.9 N or less.
- **2 lb loop line:** two strands are about 18 N by the label, before knot losses. The thumb needs 4.6–7.5 N.
- **Magnetic coupler:** fits the thumb lanes and can be tuned there. Its estimate lands in range at 8–13 flats for the bend and 10–12 for the side. A real one may be 35 % weaker or 18 % stronger, so set it by pull test. There is no space for it inside the equalizer.

## Link in the drum line, or in each tendon?

**Keep one in each tendon.** A drum link only sees the input.

| What fails | Result |
|---|---|
| Output pulley sticks at 8.75 N | One tendon gets up to 14.7 N |
| Drum link that just holds the bottle load, 10.9 N | Lets 11.6 N into the assist, or **18.2 N if the pulley sticks** |
| Drum link that would keep 5 N with a stuck pulley | Must part by 2.6 N, too low to move a fist |
| One tendon link parts | The other goes slack, then can load again when the loose half meets its lane end |
| Large motor stalls, 63 N | Only the tendon links are left. The controller cannot feel it |
| Drum turns 1 mm too far | About 1.75 N more, enough to go from 3.6 N to over the cap |

The last row is why pulse limits in the [controller](../control/README.md) cannot replace a scale. Its motor table is still empty.

## Test by hand

You need a scale with 10 g steps, a 500 g weight, and J0 and all servo plugs disconnected.

1. Copy the three blank sheets: [drives](drives_blank.csv), [outputs](outputs_blank.csv) and the [equalizer card](../equalizer/setup_template.csv). For a magnetic thumb link, also copy the [coupler sheet](../../release/pulls_template.csv) and use the lane number as `module`.
2. **Locks:** screw all four finger locks in. Leave all four spread lines slack. Write `yes` only after checking each one.
3. **Tube drag, ten lines.** Hang 500 g on the hand end. Read the desk pull while it rises slowly (`lift_g`) and sinks slowly (`lower_g`).
4. **Equalizers:** do the [bench test](../equalizer/README.md#bench-test-no-hand-and-no-motor), including ten breaks for each link. Record its working pulls at your planned stop, not at the bottle load.
5. **Thumb links:** ten breaks for a loop, or twelve pulls for the magnet. Also test the weakest part of that line on spare samples.
6. Enter `planned_stop_g` and run the check. Pull only drives marked READY.
7. Pull slowly to the first-pull limit, let go and feel both pulleys. Then pull to the stop. Enter `peak_g` and the force of the fingertip on a scale, and run it again.

```sh
PY=/Users/molin/AmazingHand/.venv/bin/python
$PY sheets.py check my_drives.csv my_outputs.csv --card my_card.csv [--magnet my_pulls.csv]
```

Each drive ends as BLANK, HOLD, READY or DONE, with the reasons. **Your readings can lower a limit, never raise it.** A sticky pulley or tube does so automatically. Blank, swapped, mislabelled or newton-for-gram entries are held. One gap: it cannot tell if you wrote `yes` without looking.

Stop at once for whitening, cracks, a slipping knot, a sticking pulley or 5 N at a fingertip.

## Short lanes

- **Spreads:** each has one spring, held at 6.9 N. Below that force the cartridge acts as a solid piece, so it does **not** cushion a locked finger. Never pull one with its lock in.
- Even unlocked, a normal spread pull is 7.6 N, and 8.1 N with the stiffest accepted spring. That is at or over the 8 N cap, and its link would need 9.5 N. Loaded spreading needs a softer design or proven parts first.
- **Thumb side** cannot hold the thumb out at its limit. Set the thumb by hand. The seat stops it going too far, but does not hold it closed.
- **Thumb pad:** the bend line can put up to 1.38 N on the pad per newton, so the 5 N fingertip limit sets the 3.6 N stop.
- **Servo sweep:** at 5.75 N the thumb bend keeps 1.9 mm with a 120° servo, but only 0.2 mm with high friction. At 3.6 N that is 1.6 mm.

## Cost

No change to the $227–259 core. Hold off on the $5.39 loop line: it is unlikely to suit the thumb lanes, and it is only the backup in the equalizer. That makes the first order about $222–253. Still buy the lead ($2.79), which joins the link halves, and the 10 g scale ($5–12). Two magnetic couplers for the thumb are **not priced**.

## What would allow the bottle load

1. Pull spare assist lips, knots and sheath ends to failure. They must survive **at least 24 N** before a 12 N link makes sense.
2. Measure each equalizer. The as-drawn split leaves room under 12 N, the worst case does not.
3. Then someone has to raise the 5 N assist cap and the 8 N line cap on purpose. This check will not do it.

## Assumed, not measured

- Pulley friction 0.10–0.35 and ±0.15 mm on every groove, the same corners as the equalizer study. The assist gets 0.80–1.01 N per newton of drum pull.
- The rubber strand and tray rubbing add up to 0.8 N to the tendons that the drum scale does not show.
- Tube friction 0.21. Friction inside the hand, creep, wear, shock and fast pulls are left out.

## Files

[limits.py](limits.py) calculates [report.json](report.json) from the existing reports. [sheets.py](sheets.py) writes and judges the sheets, using the equalizer's and coupler's own rules for their links.

```sh
$PY limits.py                                # report.json, windows.png
$PY sheets.py blank                          # blank sheets
$PY -m pytest -q test_release_check.py       # 51 checks, 36 of them planted sheet faults, under a second
```
