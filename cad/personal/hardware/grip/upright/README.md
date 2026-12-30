# Holding and releasing the lines for the upright bottle

The [upright fixture](../bench_fit/static.py) had no way to pull or let go of its lines. This adds one: **ten dead weights over ten wheels on a wooden slide. Pull one pin and every line goes slack.** No motor, no rack, and the flat bench is not tipped.

**CAD and calculation only. Nothing has been cut, printed, loaded or measured. The weights in [inputs.json](inputs.json) are placeholders**, not a prediction that the bottle holds.

![Side view and view from behind](preview.png)

## How it works

- Hand, stand, wedges, 3 mm gap and shelf are exactly those of `static.py`. They now stand on one **bed board** instead of the desk, so nothing can shift.
- Ten 2 x 1 mm tubes fan out from the wrist to ten **plywood blocks**, each turned to face its wheel. Thumb-side ports go left, assists in the middle, little-side ports right. Blocks are 4, 3 and 2 tiles high, so the tubes pass over each other without touching.
- The tube pushes on its block about as hard as the line pulls the hand, so little of the pull lands on the printed stand.
- Bare line runs from the block over a wheel to a weighted 500 ml bottle.
- **Release:** the lines pull the slide 43 mm towards the hand by themselves. The weights land on catch boards after 15 mm.
- The four finger spread lines get no tube and no weight. Set their locks by hand first.

![Routes from above](routes.png)

## Routes

Full table: [routes.csv](routes.csv). "Turn" is tube bend + block edge + wheel. "Reaches the wrist" is with bad / likely friction, both guesses.

| Line, left to right | Tube, mm | Turn, deg | Reaches the wrist | Never hang more than |
|---|---:|---:|---:|---:|
| thumb_side | 328 | 29 + 4 + 70 | 82 / 90 % | 665 g |
| index_flex | 291 | 24 + 4 + 70 | 84 / 91 % | 680 g |
| thumb_flex | 318 | 20 + 4 + 69 | 85 / 91 % | 685 g |
| index_assist | 294 | 11 + 0 + 72 | 90 / 95 % | 455 g |
| little_assist | 323 | 5 + 0 + 72 | 92 / 96 % | 465 g |
| ring_assist | 293 | 5 + 0 + 72 | 92 / 96 % | 465 g |
| middle_assist | 325 | 11 + 0 + 72 | 90 / 95 % | 455 g |
| little_flex | 286 | 19 + 4 + 76 | 85 / 92 % | 690 g |
| ring_flex | 322 | 24 + 4 + 77 | 83 / 90 % | 675 g |
| middle_flex | 295 | 28 + 3 + 77 | 82 / 90 % | 670 g |

- Tightest bend 226 mm radius. The closest tubes are 1.3 mm apart, set by the wrist ports.
- The last column keeps the line at **8 N, or 5 N for an assist**, even if a finger is forced open against bad friction. It is a line limit, **not a fingertip limit**.

## Make

- **Wood:** one 610 x 1220 x 12 mm plywood sheet and 1.2 m of 38 x 89 stud. Sizes in [wood.csv](wood.csv), a cutting layout in [report.json](report.json).
- **Drill** from the 1:1 [bed](bed.dxf), [slide](slide.dxf) and [seat board](seat_board.dxf) drawings or [holes.csv](holes.csv). Slots: [catch_upper.dxf](catch_upper.dxf).
- **Blocks:** glue the tile strips into stacks of 4, 3 and 2 layers and cut 24 mm blocks off them. Drill 2.3 mm x 14 deep in the middle of the top tile, then 1.2 mm right through. **End grain of the middle ply must face the tube.**
- **Print:** ten forks and ten wheels, the same files as the [sideways test](../fixture/stl/). Move them over if you already have them.
- **Also:** 3.1 m of tube plus spare, 0.5 mm braid, ten M3 x 20 and twenty M3 x 16, one M6 x 20 bolt with a cord as the pin, wood screws (4 x 30, 4 x 25, 4 x 20), two clamps, ten 500 ml bottles and sand.
- **Cost: roughly $25–45** if you own the screws, clamps and braid. My estimate, no prices looked up.

## Build

1. Screw each block to the seat board from below with one 4 x 25, sight it at its fork holes on the slide, then glue it. In the 2-tile blocks the tip ends 3.9 mm below the hole.
2. Screw posts, wedges, shelf legs and guides to the bed from below. Then the seat board onto the posts from above.
3. Wax the slide's underside. Fit the forks on the marks. Drill the pin hole through slide and bed together.
4. Clamp the bed with its rear notches flush with the desk edge. The desk must be at least 540 mm deep and at most 45 mm thick.
5. Fit each tube at the wrist first, then bow it about 40 mm sideways into its block.
6. Stand the catch frame under the wheels, on a 160 mm high box for a 730 mm desk.
7. With the slide back, the pin in and the fingers closed on the bottle, tie each weight 15 mm above its catch.

## Use

1. **First without the hand:** tie the lines to a fixed bar, load stage 1 and pull the pin ten times. It must run every time.
2. Slide forward, weights down, lines slack. **Swing the thumb under the palm by hand first, then lower the bottle from above, base first,** onto 3 mm of card on the shelf. There is only 2 mm to spare, and a thumb left at rest blocks it. It comes out the same way.
3. Push the slide back by its two front corners, about 25 N at stage 1 and 60 N at stage 3. Drop the pin in.
4. **Press each fingertip on a scale, without the bottle, before every new stage. Stop at 5 N.** The hand is not proven at 5 N.
5. Pull out the card. Watch for 30 s, hands clear of bottle and weights.
6. Pull the pin cord. The bottle may drop 3 mm at most.

Stop for a sticking slide, whitening, a fuzzy line, a tube leaving its block or a crushed block.

## Checked

| Check | Result |
|---|---|
| All solids, tubes and lines, slide back and forward | no overlap |
| Slide lets go by itself | up to a friction of 0.99 at stage 1. Bare plywood is about 0.4 |
| Slide tipping | front stays pressed down at every load |
| Slack left after release, fingers fully straight | 12 mm or more |
| Lines during release | stay 1 mm off the bed edge until the weights are down |
| Balance without clamps, with the highest weights | 92 mm inside the desk edge |
| Hand in nine poses | over 200 mm in front of the blocks |
| Bottle lowered from above, thumb swung first | 2.1 mm to hard parts. Hits the thumb if it is not |

## For the parent and the shelf check

- Put the needed weights in a copy of `inputs.json` and run `pulls.py --inputs mine.json`. It prints the pull at the wrist for each line and fails above a cap. A stage can set single lines: `"lines": {"ring_flex": 500}`.
- [interface.json](interface.json) has the frames, wheel and catch positions and the share that reaches the wrist.
- **The shelf is unchanged and its strength and tip-over are not checked here.** Its legs get two 4 x 30 screws each from below, at x = ±126, y = 190 and 236.

## Limits

- **It is not known whether these pulls hold 530 g.** If the parent needs more than the last column of the route table, this fixture must not be used for it.
- All friction values are guesses. Between bad and likely friction the wrist pull differs by up to 9 %.
- Plywood under a tube end sees 4 MPa at 8 N. Try one block first. If it crushes, the weight just sinks a little.
- Drilling a straight 1.2 mm hole through 10 mm of plywood edge is the fiddliest step.
- Dead weights keep pulling as a finger creeps. A locked motor would not, so a pass here says nothing about the motors.
- The pin may need about 26 N to pull at stage 3. Keep it greased.
- Glue the posts. At all line limits together their front screws would see about 56 N, and I only assume 80 N for a screw in end grain.
- Lines pass the bed edge with 1 mm to spare during release, so build the rear edge to the drawing.
- A released bottle may still tip on the shelf.
- Not modelled: swinging weights, line stretch, wood warp, wheel wobble and tube shape under load.

## Rebuild

```sh
PY=/Users/molin/AmazingHand/.venv/bin/python
export HAND_OUT=/Users/molin/AmazingHand/cad/personal/out    # read only
$PY upright.py --step && $PY pulls.py
$PY check_upright.py                  # about 15 s, three processes
$PY -m pytest -q test_upright.py      # planted faults, 5 s
$PY render.py
```
