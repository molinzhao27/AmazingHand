# One bench for rack, tubes and hand

The [rack](../rack/) pulls its lines 60 mm above its board. The [printed stand](../../bench/) holds the hand 131 mm up. **Eight wood blocks close that 71 mm gap.** No printed or metal part changes, and every tube keeps its bend.

**CAD and calculation only. Nothing has been cut, printed, assembled, pulled or powered. Keep it unpowered.** The limits in [START.md](../../START.md) still apply: stop at 8 N on a line or 5 N at a fingertip. The arm is not used.

![Plan and side view](plan.png)

## Wood

All boards are flat 12 mm plywood. Blocks are cut across a 38 × 89 mm stud (a "2×4") and stand on the cut end, so the saw stop sets the height.

| Piece | Qty | Size, mm | Job |
|---|---:|---|---|
| Base | 1 | 400 × 711.1 | the rack's own board, made longer at the hand end |
| Deck | 1 | 270 × 139.6 | carries the three combs |
| Sole | 1 | 200 × 267 | ties the printed stand to the rest |
| Block A | 4 | **71.0** high | desk to base |
| Block B | 2 | **59.0** high | sole to base |
| Block C | 2 | **39.3** high | base to deck |

- All three boards fit one 610 × 914 mm sheet. The blocks need about 505 mm of stud. Offcuts are fine.
- **Measure the plywood first.** A = 71 + sole − base thickness, so two pieces of one sheet always give 71. B = 71 − base thickness. C = 51.3 − deck thickness.
- 1 mm of height error adds at most 0.25° of bend, so do not chase tenths.
- Screws: 24 countersunk 4 × 30 mm for boards and blocks, 10 pan head 4 × 16 mm for combs and stand. **They replace the ten M4×25, nuts and washers** in the wrist list. In a board thinner than 11.5 mm the comb screws would poke through, so use shorter ones.
- Two clamps that open to **83 mm plus your desk top**. The small clamps in the rack list will not reach.

Drill from the 1:1 drawings [base.dxf](base.dxf), [deck.dxf](deck.dxf) and [sole.dxf](sole.dxf), or from [holes.csv](holes.csv). Block positions are in [blocks.csv](blocks.csv). Measure from the left edge and the motor end, seen from above with the hand end away from you. The 36 rack holes in the base are where [drill.csv](../rack/drill.csv) has them.

## Where the two halves meet

The equalizers and the six rack ports do not end on the same plane. The equalizer faces go on the plane the wrist drawing used, so nothing gets longer.

| Seat | Front face | Tube end | Seat depth | Straight before the bend | Tube length |
|---|---:|---:|---:|---:|---|
| Equalizer, 8 tubes | y = −363.0 | −371.0 | 8 mm | 18.0 mm | as before |
| Rack port, 6 tubes | −360.5 | −370.5 | 10 mm | 15.5 mm | **0.5 mm shorter** |

The faces are 2.5 mm apart, the tube ends 0.5 mm. To turn rack coordinates into hand coordinates add (0, −573.5, −60). The old rack note put the hand 576 mm from the rack origin. **It is now 573.5 mm.**

[lines.csv](lines.csv) replaces the length table in `../wrist`. Total tube is 5.36 m, bends stay at 6–69°, and the tightest radius stays 109 mm. The old rough cuts still suit.

## Build

1. Fit rails, glides and beams to the base as in the [rack guide](../rack/README.md).
2. Turn the base over. Screw the two C blocks on from below, heads flush.
3. Turn it back. Screw on the A and B blocks from above, then the sole to the B blocks from below. Glue on the block joints helps, because screws hold less well in end grain.
4. Put it on the desk. Shim any A block that does not touch. Clamp over both A blocks on one side.
5. Screw the combs to the deck and the deck to the C blocks. Fit the rest of the rack.
6. Screw the printed stand to the sole with its rear edge 10.4 mm in front of the base.
7. Fit each tube at the wrist first. The equalizer seats are open on top with the lid off. For a rack port, bow the tube about 25 mm sideways in the free 148 mm in front of the rack and let it slide in. That bends it to about 45 mm radius, close to the 40 mm limit, so do not force it.

**Desk space:** 400 × 886 mm, or 991 mm with straight fingers, and 153 mm high before the hand. It has to lie along the desk.

**Still removable:**

- Hand: the same four stand screws, with 45 mm of room behind them. 43 mm is needed.
- Deck with combs, and the stand: from above with a straight driver.
- Rack screws: from below, through 71 mm of free height. No block covers one.
- The red pin and the 40 mm slack slide work as before.

## Checked

[report.json](report.json) has every number.

| Check | Result |
|---|---|
| Real rack, four real equalizers, wrist, stand and wood, sled at 0 and 40 mm | no collision |
| Tubes against everything | clear. 0.8 mm to the deck, as before |
| Tube ends | all 14 meet a real stop |
| Tubes under load, 12 N | stay 1.1 mm apart |
| Hand in nine poses, including the bottle grip | at least 30 mm above the stand |
| All 34 screws and both clamps | miss every other part |

## Gravity: the flat bench is not the bottle test

![Separate gravity fixture](gravity.png)

[target.json](../target.json) wants gravity along the bottle, which is almost sideways across the palm. On this bench gravity points out of the palm instead. **That is 90.8° off, so a flat-bench hold says nothing about holding an upright bottle.**

| Set-up | Gravity off the bottle axis |
|---|---:|
| This bench, palm down | 90.8° |
| Hand turned little side down on the stand | 17.8° |
| The same, finger end raised 17.7° | **0.8°** |

The turned hand cannot use this tube fan, because tubes would collide. Do not tip or hang the loaded bench either. The safe way is a **separate, supported fixture** with no rack and no motors:

- A second sole and stand on two wedges, 250 mm long and 80 mm high at the finger end, cut from stud and screwed to the sole. Clamp it to the desk.
- A fixed shelf, 290 × 89 × 12 mm on two 128 mm legs, straddles the sole. **The bottle can drop 3 mm at most.** Set the gap with card. My bottle is a 65 mm gauge that ends 75 mm below the grip centre, so measure the real one.
- Balance: with twice the bottle weight on the hand, the centre of mass stays 71 mm inside the front edge even without clamps.
- Collisions: none between hand, bottle, stand and shelf.

**This is geometry only, not permission to test.** Nobody has designed how the lines are held and let go without the rack. Numbers are in [static.json](static.json).

## Limits

- The equalizer seats give each tube only 1.47 mm² to push on, against 2.01 mm² elsewhere. That is 8.2 MPa at 12 N, so check those tube ends for squash first.
- Wood sag, creep, warp and screw strength are not modelled. The blocks see mostly weight.
- The rack's own open problems remain, including break-loop calibration and grip load limits. The [new drums](../short_lanes/README.md) recover the travel budget at 150° of real sweep.
- Power board and wiring are untouched. The rear of the base keeps its free space.

## Rebuild

`HAND_OUT` points at a checkout that has the part cache. It is only read.

```sh
PY=/Users/molin/AmazingHand/.venv/bin/python
export HAND_OUT=/Users/molin/AmazingHand/cad/personal/out
$PY fit.py && $PY static.py          # tables, drawings, interface
$PY check_fit.py                     # report.json, about 45 s, three processes
$PY -m pytest -q test_fit.py         # planted faults, about 20 s
$PY draw.py                          # pictures
```
