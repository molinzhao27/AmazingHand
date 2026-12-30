# Catch for the upright bottle

> For the assembled rig use the [two-slide station](../station/README.md) and its cut list. Only empty-bottle drills are specified at this stage. The gauge script interprets recorded observations. It cannot distinguish a transient rest on the plate between two readings and cannot authorise a load.

The bottle stands on a small plate while the hand closes. **Pulling out a stepped card strip lowers the plate by 3.0 mm.** The bottle then hangs in the hand, with the plate as its catch. A low fence and a cap collar stop it tipping.

**CAD and calculation only. Nothing has been built, loaded or measured, and this is not a load rating.** No motors. Do not start until the [line holding and release](../bench_fit/static.py) are checked too.

![The catch around the tipped stand](preview.png)

It replaces the shelf and legs in [static.py](../bench_fit/static.py). The lowered plate is at the same height, 139.9 mm above the board the stand rests on.

## What I found

- **A bare shelf is not enough.** A full bottle dropping 3 mm has 15.6 mJ. Tipping it over takes about 11 mJ on five feet and under 2 mJ if one foot is 1 mm long. About 1 N sideways at thumb height also does it.
- **2 mm of slip and 5° of tilt together always touch a 3 mm catch**, for all eight base shapes I tried. After 2 mm of slip, 2.1 to 3.7° is enough. So **touching the catch is never a hold**.
- **The bottle goes in and out from above**, with the thumb swung under to 36°. It then just touches the foam, 2.2 mm from hard parts. At 30° the thumb blocks it.
- **A slack thumb swings right through the bottle's place.** Take the bottle out before letting go of the thumb.
- A 67 mm bottle has 1.4 mm to hard parts, a 70 mm one only 0.3 mm. Use 67 mm or less.

## Make

Exact sizes are in [parts.csv](parts.csv). Print [gauges.pdf](gauges.pdf) at 100 %.

| Material | Parts |
|---|---|
| 12 mm ply scrap | shelf, collar, 2 posts, rear and front fence, front stop |
| 6 mm ply scrap | plate, 4 pucks, 2 reading strips |
| Stud and batten offcuts | 2 legs, 2 side fences, 2 cleats |
| Paper | about 15 index cards, baking paper |
| Hardware | wood screws, two 3 mm nails |

I expect $0–5 if you have scrap. No prices looked up.

1. **Legs:** cut to 139.9 − 0.3 − plate − puck − shelf thickness. That is 115.6 mm with 12 and 6 mm ply. Pack with card.
2. **Ladder:** glue the strips on sheet 2. The ten steps must add **3.0 ± 0.1 mm**. The sheet under them does not count.
3. **Plate:** glue the pucks under the corners. Wax the edges. The empty plate must drop by itself when you pull the ladder.
4. Screw the frame together. **Screw both legs down from below**, 4 × 30 mm, to the same board as the stand's wedges, at x = ±126, y = 190 and 236. The board must be clamped.

**Fit it to your bottle:** use a disposable bottle, 184–225 mm tall, at most 530 g full. Stand it on the raised plate in the closed hand. Set the fence 10 mm from the bottle and the collar 17 mm from the cap, with the stair gauge. Then screw the fence and cleats down. The collar only rests on its cleats, held by two nails. Cut the plate 1 mm smaller than the fence on each side. The collar goes 22 mm below the top of the cap.

Bottle length and uneven feet need no correction. The bottle sets its own zero by standing on the plate.

## Run

Copy [readings.csv](readings.csv) and fill it in as you go. Keep fingers out from under the bottle. Use the tabs. "Front" is the finger side.

1. Try it without a bottle first: ladder in, plate up, pull 34 mm, plate down.
2. Ladder home, plate against the front stop, baking paper on top. All lines slack, collar off.
3. Swing the thumb under by hand and hold it. Lower the bottle from above onto the paper. **Put the collar over the cap and fit its two nails.**
4. Close the hand. Write down the four side gaps. The paper must still be held fast. If it is loose, the grip lifted the bottle, so start again.
5. Pull the ladder slowly to its second mark. Press each plate corner with a pencil: none may move.
6. Pull the paper out gently. **If it drags, the bottle is caught.** Stop.
7. Wait 30 s. Slide the thickest card you can under the whole base. The 1.5 mm go card should pass. Read the side gaps again, and pass a 1.5 mm card between the bottle and each guard.
8. Slack the finger lines with the thumb still held. **The bottle must come down onto the plate.** If it stays up, it was wedged, not gripped.
9. Take the collar off and lift the bottle out by the cap. **Let the thumb go last.**

`python judge.py my_run.csv` gives one of four answers: held in this run, not shown to hold, caught, or no result. It adds the gauge errors against you. All movement counts as slip, including sag of the stand.

## Checked

[report.json](report.json) has the numbers.

| Check | Result |
|---|---|
| Catch, stand and bottle, 184 and 225 mm tall, plate up and down | no overlap |
| Hand opening from the grip | 5.3 mm or more from the collar, 9.7 mm from the fence |
| Plate | drops level, 0.3 mm at a time |
| Base pushed against the fence | feet stay 2.5 mm inside the plate edge |
| Room left at the guards at 2 mm and 5° | 2.3 mm or more |
| Most lean after a full release | 10.6°, into a corner of the fence |
| Bottle lowered from above, collar put over the cap | no overlap |
| 1500 simulated runs through the judge | no false hold |

**Not modelled:** real bottle bases (the eight shapes are guesses), denting, a wet or bulging base, wood warp, bumps, and how hard the thumb springs back. The hand's own axis is 0.8° off vertical, which is up to 0.8 mm across the base.

## For the line side

[interface.json](interface.json) lists the space each part takes. I compared it with the unfinished line design in `../upright`, and nothing overlapped. The legs use the same four screw spots. Three things to settle there:

- Its slide slacks all ten lines at once. **Step 8 needs the thumb held while the finger lines go slack**, by hand or with a clip.
- This shelf, 290 × 140 mm on 115.6 mm legs, replaces the 290 × 89 mm shelf on 127.9 mm legs.
- Keep 40 mm free in front of the shelf for the ladder tab, and 200 mm above the collar.

## Rebuild

```sh
PY=/Users/molin/AmazingHand/.venv/bin/python
export HAND_OUT=/Users/molin/AmazingHand/cad/personal/out    # read only
$PY catch.py && $PY judge.py && $PY check_catch.py    # tables, blank card, report. About 20 s
$PY draw_catch.py
$PY -m pytest -q test_catch.py                        # planted faults
```
