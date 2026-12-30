# Wrist and tube breakout for fourteen lines

> For the current horizontal layout, cut from [bench_fit/lines.csv](../bench_fit/lines.csv). Print the slotted upright, wrist guide and three combs. Skip both breakout blocks and their M4 hardware. The [motor-free station](../station/README.md) has its own [ten routes](../upright/routes.csv) and wood supports. The original breakout below is a design reference.

Ten commands need fourteen tubes, because each long finger now has a main bend line and an assist line. This folder takes them from the rack exits to the wrist. **The adapter, its two caps, the stand base, the palm screws and the ten old ports are unchanged.**

**Calculated, checked in CAD and sliced. Nothing has been printed, loaded or powered.** This is for pulling lines by hand only.

![Fan on its deck, and the wrist from behind](preview.png)

## Print

PETG, 0.4 mm nozzle, 0.16 mm layers, 4 walls, 40 % infill, 3 mm brim, no supports. Ready projects are in [plates](plates/).

| Part | Sliced | Time | Why |
|---|---|---|---|
| [wrist_comb](stl/wrist_comb.stl) | 1.8 g | 9 min | **Print first.** Tests the 2.4 mm bores. Keeps the four assist tubes straight |
| [upright_slotted](stl/upright_slotted.stl) | 46.1 g | 1 h 57 min | Replaces `stand_upright` |
| [comb_front](stl/comb_front.stl), [comb_middle](stl/comb_middle.stl), [comb_rear](stl/comb_rear.stl) | 11.4 + 15.3 + 20.9 g | 3 h 30 min | Keep the fan in order |
| [breakout_left](stl/breakout_left.stl), [breakout_right](stl/breakout_right.stl) | 28.7 + 29.0 g | 3 h 19 min | Tube seats at the rack exits, for tests without the rack |

That is 153 g in total, or about 107 g more than the original stand plan. Skip the breakouts if the rack already exists.

**Why a new upright:** the assist tubes run through its window. The old window is closed, so it would trap them and the hand could not lift off. The new one is open at the top. If the old upright is already printed, saw a 10.4 mm wide slot down the middle from the top into the window, and round the edges.

Also needed: 5.4 m of bare 2 x 1 mm PTFE plus trimming spare, ten M4x25 with washers and nuts, two M3x25 in place of two of the M3x20 stand screws, and a flat 368 x 303 x 12 mm board.

## Order and cut lengths

![Plan and side view](routing.png)

Count from the thumb side, looking towards the hand. [lines.csv](lines.csv) has every coordinate.

| # | Tube | Length, mm | Total bend | Pull reaching the hand* | Travel lost at working pull** |
|---:|---|---:|---:|---:|---:|
| 1 | thumb_side | 403.8 | 69° | 86 / 78 % | 1.35 mm |
| 2 | index_side | 388.4 | 54° | 89 / 82 % | 1.25 |
| 3 | middle_side | 377.1 | 37° | 93 / 88 % | 0.88 |
| 4 | thumb_flex | 370.4 | 17° | 96 / 94 % | 0.19 |
| 5 | index_flex | 368.8 | 7° | 99 / 98 % | 0.01 |
| 6 | **index_assist** | 379.9 | 6° | 99 / 98 % | 0.01 |
| 7 | **middle_assist** | 380.4 | 11° | 98 / 96 % | 0.06 |
| 8 | middle_flex | 368.8 | 7° | 99 / 98 % | 0.01 |
| 9 | **ring_assist** | 384.6 | 28° | 94 / 90 % | 0.54 |
| 10 | ring_flex | 372.9 | 26° | 95 / 91 % | 0.47 |
| 11 | **little_assist** | 392.8 | 45° | 91 / 85 % | 1.35 |
| 12 | little_flex | 381.9 | 45° | 91 / 85 % | 1.09 |
| 13 | ring_side | 388.4 | 54° | 89 / 82 % | 1.25 |
| 14 | little_side | 403.8 | 69° | 86 / 78 % | 1.35 |

\* Sheath only, at friction 0.12 / 0.21. \*\* From the tube model at 7 N assist, 4.7 N main and 5 N side. It leaves out creep and end gaps. Budget the larger squash numbers in `lines.csv` until a tube is measured.

- Lengths run from stop to stop: 8 mm inside the rack seat, 17.5 mm in the adapter, or 28.7 mm for the assist tubes. Cut long and trim in place.
- Each tube has two gentle opposite bends. The tightest radius is 109 mm.
- **Three crossings, all by height:** 8 over 9, 10 over 11, 8 over 11. The least free height there is 3.2 mm.
- The closest tubes are 1.25 mm apart, at the assist window.

## Put it together

1. Fit the adapter, caps and base as in [the bench guide](../../bench/README.md), with the slotted upright. Do not fit the lower two stand screws yet.
2. Set the board so its top is **122.3 mm above the desk** and level with the stand: 110.3 mm blocks under a 12 mm board. Its hand end must stop at y = -82.4. Drill from [deck.csv](deck.csv) or [deck.dxf](deck.dxf).
3. Bolt down the combs. The front comb has its feet towards the rack, the other two towards the hand.
4. From the rack end, push tubes 6, 7, 9 and 11 through the combs, the wrist comb, the upright and the adapter window, into the palm until they stop at y = 8.7. The adapter has no stop for them. Then tighten the clamp in the palm.
5. Fit the wrist comb on the lower two stand screws with M3x25. The upper two stay M3x20.
6. Fit the other ten tubes, then the breakouts. Use a short 2 mm hex key: there is 45 mm of room behind the stand.

**To take the hand off:** remove the four stand screws, slide the wrist comb back along the tubes, nudge the outer assist tubes 2 mm inwards and lift. The lines still have to be freed at the rack before the hand can go further away.

## Hand test

1. Pass one 0.5 mm line through tube 5, then tube 11. They have the least and the most bend among the finger lines.
2. Hang 100, 300 and 500 g at the hand end, and pull slowly at the breakout with a scale. Write down the pull going up and coming down.
3. Compare with the table. Stop at **8 N**, or sooner if a tube bows sideways, creeps out of a seat or a line sticks.
4. Then fit all fourteen and move one line at a time. No neighbouring tube should move.

The main and assist lines of a finger must share one command through the equalizer. Pulling them separately here only tests the tubes.

## Interface

[interface.json](interface.json) has all of this for other parts. Hand frame: +X little side, +Y to the fingertips, +Z back of the hand, wrist face y = 0.

| Feature | Value |
|---|---|
| Rack or equalizer front face, where the tubes leave | y = -363, tubes seated 8 mm deep, straight along +Y |
| Drum line height | level with the hand axis, 131 mm above the desk |
| Rack mounting face | z = -8.7, 122.3 mm above the desk |
| Main line exits | 3.3 mm above the drum line |
| Assist ports | x = -6.1, -2.7, 2.7, 6.1, z = -3.6, stop and clamp in the palm |
| Space for the board | y below -82.4 |
| Combs | y = -210, -147, -87 and -34.5 |

The combs still work with the real rack. Only the breakouts come off.

**To change coordinates,** edit [inputs.json](inputs.json) and run:

```sh
PY=/path/to/.venv/bin/python
$PY route.py                      # quick table, gaps and crossings
$PY parts.py                      # STL, STEP, interface, drill list
$PY check.py --slice              # all checks, about 1 min
$PY -m pytest -q test_wrist.py
$PY draw.py
```

`parts.py --inputs other.json --out folder` tries a change without touching these files. It stops if a tube would rub on the deck.

## Limits

- **Palm down only.** With the hand turned little side down on the stand, as the bottle target needs, this fan collides. Turn the whole bench on its side instead, or route a second set of combs.
- **Keep the rack level with the hand.** With the rack straight on the desk, every line gains bend. The index main line goes from 7° to 62°.
- Moving the rack 30 mm to the thumb side cuts the little finger lines from 45° to 30°, but raises the thumb swing line from 69° to 80°.
- At 12 N the model bows the two outermost tubes by 13 mm near the rack. They stay clear of the others. Bowing starts suddenly and depends on small details, so watch for it.
- Use bare tube. The optional steel coil does not fit the assist window or these 2.6 mm comb holes.
- The slotted upright sees about 5 MPa at 10 N on the fingertip in a simple beam sum. That is not a load rating.
