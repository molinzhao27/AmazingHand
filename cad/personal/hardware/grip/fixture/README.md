# Sideways bottle pull on the flat bench

**Set aside. Do not build this as a grip qualification test.** When the [free carriage rotates](../study/sled.py), the first stop can engage with only 1.97 mm of centre movement and before the pull starts. Hypothetical guide rails reduce the rotation but the predicted contact forces could lift one end of the bottle off its saddle. The [runs](../study/sled.json) fail even with free bottle roll. The motion below is preserved for troubleshooting the mechanism. Use the separate upright test plan for grip work.

**A 565 g water weight pulls the real, full bottle sideways with 5.20 N while three marbles carry its weight.** The bottle is never lifted. Ten dead weights pull the hand lines, and one 40 mm slide slackens them all. No motors.

**CAD and calculation only. Nothing has been built, loaded or measured.** Friction values are guesses until step A.

![Plan and side view](preview.png)

## What it shows, and what it does not

The pull runs along the bottle axis, 0.8° off the direction in [target.json](../target.json). Marbles roll every way in the desk plane, so the sled can hide only about 0.03–0.2 N. A sled that slides on wood could hide 2 N.

**A pass means: at these line pulls, the grip resists 5.20 N along the bottle for 30 s. It is not proof of a free-hanging hold.** Not covered:

- The saddles carry the bottle's weight and stop it dropping or tipping. The shim test only shows whether that matters a lot.
- Gravity still pulls the hand and fingers in the flat-bench direction.
- Dead weights keep their pull when a finger creeps. A locked motor would not.
- No bumps, twist, wet film, glove wear or the 2× margin in `target.json`.

The tipped stand in [static.py](../bench_fit/static.py) is not needed for this.

## Make

| Piece | Qty | Size, mm |
|---|---:|---|
| Sled plank | 1 | 300 × 70 × 6 ply |
| Marble tracks, same sheet as the sole | 2 | 55 × 90 and 46.5 × 100 × 12 |
| Pull arm / its stud block | 1 + 1 | 128.5 × 40 × 12 / **49.5** high |
| Slide, instead of the 109.5 mm rack sled | 1 | 376 × 278.5 × 6 ply |
| Riser glued on its rear edge | 1 | 376 × 40 × 18.5 (12 + 6 ply + card) |
| Seat strip / stud blocks | 1 + 2 | 340 × 42 × 12 / **39.3** high, same as block C |
| Two weight shelves, one pull catch | 3 | scrap. The upper shelf needs 12 mm slots for the lower lines |

- **Print:** 2 [saddles](stl/saddle.stl), 2 [posts](stl/post.stl), 11 [forks](stl/fork.stl), 11 [wheels](stl/wheel.stl). 185 g if solid. No supports planned, **not sliced yet**. Print one fork and wheel first.
- **Already in the plan:** base, sole, stand and tubes from [bench_fit](../bench_fit/), both `breakout` tube seats from [wrist](../wrist/), rack rails, red pin and glides (two extra).
- **Household:** three equal 16 mm glass marbles, eleven 500 ml bottles, sand for weights over 500 g, two 3 × 40 mm nails, M3 screws from the kits.
- **Cost: about $3–8 of new spend**, mostly filament and marbles. My estimate, no prices looked up.

Holes: [holes.csv](holes.csv). Positions: [dimensions.json](dimensions.json) and [lines.csv](lines.csv). Assembly: [fixture.step](fixture.step).

**The bench base keeps its size and old holes.** It gains eight small ones. Do this before fitting drives, equalizers and beams: the seat blocks stand where beam C goes later.

The [print projects](plates/) were sliced without support. One sled project, one single-wheel test, and two five-wheel batches make the complete set. Keep them out of the purchase and print queue.

## Build

1. Line up the bench so its motor end is flush with the desk end. Clamp over **both middle feet**, x = ±179, y = −325. The slide covers the old rear clamp spot.
2. Fit rails, glides, slide, red pin, seat strip and breakouts. Tie a cord to the pin ring so you can lift it from above the lines.
3. Set the tracks on the desk at the corners in `dimensions.json`. Level them to 0.3° and tape them down.
4. **Measure your bottle first.** I drew 65 mm wide, 75 mm below the grip centre and 109 mm above it. Move the cap post so its M3 × 30 screw touches the cap. A bottle 1 mm wider sits 0.7 mm higher, so shim the tracks to keep its axis **93.5 mm above the desk**.
5. The pull arm must overhang the desk edge, in line with the bottle. Hang the pull bottle 10 mm above its catch. The sled stops after 6 mm.
6. Tie the ten line weights with the slide forward and the weights **on their shelves**. In RUN each should hang 15 mm above its shelf.
7. Set the four finger side locks. Leave the four finger spread lines unused and slack.

**To slack everything:** push the slide back slightly, lift the pin, let the slide go forward. The weights land after 15 mm and 25 mm of slack is left. If the pin fails, it goes the same way. Loading takes about 90 N by hand, so load in stages.

## Line weights

| Stage | Main ×4 | Assist ×4 | Thumb ×2 | Highest line pull |
|---|---:|---:|---:|---|
| 1 | 200 g | 200 g | 200 g | 2.1 N |
| 2 | 350 | 350 | 350 | 3.6 N |
| 3 | 480 | **460** | 600 | main 5.0, assist 4.8, thumb 6.2 N |
| 4 | 740 | **460** | 740 | main and thumb 7.7 N |

- **Assist never goes above 460 g**, which is 4.8 N with wheel friction. The planned 7 N needs its lip coupon to pass first.
- **Before each stage, without the bottle, press each fingertip on a scale. Stop at 5 N.**
- Never hang more than stage 4. That is the 8 N limit.
- Stop for whitening, cracks, a slipping knot, a frayed line or a weight that sticks.

## Test

Write into a copy of [readings.csv](readings.csv). For any slip or hold row, record `yes` for both `clear_of_stops` and `seated` only after verifying both pegs stayed clear and all three marbles and both bottle seats kept contact. A missing check invalidates the trial. Add water about 25 g at a time.

**A. Fixture alone, hand open**

1. **Known load.** Hook a spring scale between the cap post and a fixed point, taut, so the sled stays off its stops. Hang 100 to 600 g and write down the scale. This gives the real grams for 5.20 N, wheel and marbles included.
2. **Empty sled.** It must start below 40 g both ways, within 25 g of each other. For the backward pull, move the pull arm to the other end.

**B. Slack hand**

3. Swing the thumb under the palm first and hold its line. Slide the sled in from the fingertips, push the bottle in end first from the little side, then fit the pull post. With the thumb still at rest, the bottle hits it.
4. All lines slack: the bottle must move below 60 g. If not, it is wedged and nothing after this counts.

**C. Grip**

5. At stages 1, 2 and 3, add water until the bottle moves 2 mm against the hand. That is the slip pull.
6. **Shim.** Add 0.6 mm of card under both tracks and repeat the highest stage. More than 20 % change means the saddles are part of the grip.
7. **Slick.** Wrap the bottle in baking paper and repeat. It must slip at 75 % or less of the plain pull. If it holds as well, it is wedged, not gripped.
8. **Hold.** Hang the calibrated weight for 30 s, three times. Slide 2 mm or less each time.

`python loads.py my_readings.csv` judges the card. It gives **no result** if any control fails. If stage 4 still slips, that is a valid answer: record the slip pull and do not add weight.

## Checked

[report.json](report.json), all in CAD or by calculation:

| Check | Result |
|---|---|
| Fixture, bench, stand, rails and clamps, slide at 0 and 40 mm | no overlap |
| Sled to hand, three poses | 13 mm or more on the way in, 15 mm in the grip. The sled moves 6 mm |
| Bottle to hard hand parts at the grip | 2.0 mm, so it touches pads only |
| Bare lines to the rails, pin and wood | 13 mm or more. **Only 1 mm beside the pin flange as it lifts** |
| Load on each marble | 1.4 N or more with the bottle's centre 25 mm off |
| Level and rolling error | up to 0.24 N, 5 % of the pull |

**Not modelled:** wheel wobble, tube friction in the hand's share of each line, foam creep, plank flex and swinging weights. Bottles in one weight row have about 9 mm between them.

## Rebuild

```sh
PY=/Users/molin/AmazingHand/.venv/bin/python
export HAND_OUT=/Users/molin/AmazingHand/cad/personal/out    # read only
$PY fixture.py && $PY loads.py && $PY check.py    # check: about 15 s, four processes
$PY -m pytest -q test_fixture.py                  # planted faults
$PY draw.py
```
