# One station for the unpowered upright bottle test

This joins [the line holder](../upright/README.md) and [the bottle catch](../catch/README.md). **The weight slide is now two slides, so the fingers can let go while the thumb stays swung under at 36°.**

**CAD and calculation only. Nothing has been cut, printed, loaded or measured. No bottle load is authorised here, 530 g least of all.** The 650 g on `thumb_side` is a screening candidate for calculation, not a setting. Every step below uses 200 g weights and at most an **empty** bottle.

![Station, handles and the three states](preview.png)

## The two handles

| Handle | What it does | When |
|---|---|---|
| **Green knob**, lift 25 mm | Nine lines go slack. The thumb stays at its seat | loading, normal end |
| **Red lever**, lift its end 80 mm | The same nine, then the thumb line, in one movement | emergency, and last of all with the bottle out |

- `thumb_side` alone sits on its own narrow slide with its own pin. `thumb_flex` goes with the fingers.
- Both pin cords go up through the lever. The green knob rides on top of it. The thumb cord has 35 mm of slack, so its pin always comes out second.
- **No handle frees the thumb alone.** Never pull the thumb pin by hand while a bottle is in.
- The pins drop in by themselves when the slides are pushed back.
- In an emergency the slack thumb pushes on the bottle. The bottle can fall 3 mm and lean at most 10.6° into fence and collar. **This only holds with the collar on.**

## Make

Use only the lists in this folder. [superseded.csv](superseded.csv) names what they replace: **do not cut the old 376 mm slide, either older shelf set, or anything from the old wood lists.**

- **Wood:** [cut.csv](cut.csv), every piece once. One 610 × 1220 × 12 mm sheet ([layout](sheet.dxf)), one 8 ft 2×4, 0.8 m of 19 × 38 batten and a scrap of 6 mm ply.
- **Screws and small parts:** [fasteners.csv](fasteners.csv), every one once. The hand, its printed stand and their screws are on the hand's own list. Forks and wheels are the same prints as for the sideways test.
- **Holes:** [holes.csv](holes.csv) and 1:1 DXF: [bed](bed.dxf), [main slide](main_slide.dxf), [thumb slide](thumb_slide.dxf), [seat board](seat_board.dxf), [sole](sole.dxf), [shelf](bottle_shelf.dxf), [collar](collar.dxf), [beam](beam.dxf), [lever](red_lever.dxf), [upper weight board](weight_catch_upper.dxf). New parts in 3D: [new_parts.step](new_parts.step).
- Tubes and blocks: as in [upright](../upright/README.md). Card ladder and gauges: [gauges.pdf](../catch/gauges.pdf).

**Fork screws are now M3 × 12.** The old M3 × 16 end level with the underside of a 12 mm slide. US "15/32" ply is about 11.5 mm, so they would stick out and scrape.

## Build

1. **Before drilling:** wax both slides. Lift one end of the bare bed 200 mm. Each slide must run down by itself.
2. From below, screw posts, wedges, shelf legs, rail and thumb stop to the bed. The 4 × 50 screws go through the guides into the gantry legs.
3. Screw and glue the blocks to the seat board, then the seat board to its posts. **Do this before the beam goes on.**
4. Screw the sole to the wedges and the printed base to the sole. Add the rest of the printed stand.
5. On the table, screw fences and front stop to the shelf from below. Add collar posts to the legs, then shelf, then cleats. To move a fence later, take out the four shelf screws and slide the shelf out to the front.
6. Push both slides back until they stand 16 mm over the rear edge of the bed. Drill each pin hole through slide and bed together. Fit forks from the thumb side on, each with its wheel and axle before the next.
7. Screw the beam on the legs. Loop a cord round each M6 pin under its head and pass it up through beam and lever. Fit the hinge screw with its head 6 mm above the lever.
8. Pins in, lever flat: tie the main cord to the green knob with **3–7 mm** slack, the thumb cord to a washer with **30–40 mm**.
9. Clamp over both guides, screw handle below the desk. Screw the weight catch together and stand it under the wheels.

## No-load test

Copy [noload.csv](noload.csv) and fill it in top to bottom. `python noload.py my.csv` judges it. **Stop at the first miss.** The best answer it can give is "works without load".

1. **Handles** without lines: slack, order of the pins, leaning on the lever.
2. **Hand off, 200 g each:** tie the lines to the test bar, held against the front edges of the collar posts at wrist height. Green ten times, red ten times, red after green ten times.
3. **Hand on, thumb only:** 200 g must hold the thumb at its seat. After red it must swing back.
4. **Hand on, all lines, no bottle:** no fingertip over 5 N on a scale.
5. **Empty bottle:** the cycle below, then ten red-lever drills.

### One cycle

1. Both slides forward, all slack, collar off, ladder home, plate up.
2. Put both pins back in their slide holes. **Push the thumb slide back** until its pin drops. The thumb swings under.
3. Lower the bottle from above onto the plate. Put on the collar and its two nails.
4. **Push the main slide back** until its pin drops. The fingers close.
5. Pull the ladder. The plate goes down 3 mm.
6. **Green knob.** The bottle comes down onto the plate. The thumb stays.
7. Collar off, bottle out by its cap. **Red lever.** The thumb lets go.

**After an emergency:** leave the collar on. Hold the cap, push the thumb slide back until its pin drops, then go on from step 7.

Stand at the thumb side of the desk. Lever and bottle are about half a metre apart. Keep hands off the weights and out from under the bottle.

## Checked

[report.json](report.json) has every number.

| Check | Result |
|---|---|
| All parts, tubes and lines, in five slide and plate positions | no overlap |
| Red lever, all cord and pin tolerances | fingers free at 18–35 mm of lift, thumb at 43–60 mm |
| Pull at 200 g / candidate / every line at its limit | green 10 / 19 / 28 N, red 4 / 8 / 12 N |
| Slides start by themselves | friction up to 0.67. Bare ply is about 0.4 |
| Slides run far enough for full slack | friction up to 0.52. The tilt test stops at 0.37 |
| Slack left, fingers straight | 12 mm or more |
| Weights above their boards | 15 mm in the grip, 25 mm at most. 0.7 m/s, 0.16 J |
| Bottle in and out with only the thumb held | clear. 2.2 mm to hard parts at 65 mm diameter, 1.4 mm at 67 |
| Hand opening and closing | 5.3 mm or more from every part |
| All 110 screws and nails | bite, stay inside, miss each other, driver reaches |
| Two clamps, hands at slides, lever, knob, ladder and collar | clear |
| Balance without clamps | 110 mm inside the desk edge |

## Limits

- **Thumb return is open.** It must give way to 200 g and still pull the slack line back. That cord is being tuned elsewhere and is not in this model.
- The thumb slide has the least friction margin and leans on its rail. Keep the rail at full height, apart from its 0.5 mm.
- Friction, pin grip and wood strength are assumed. Swinging weights, cord stretch and warp are not modelled.
- How hard the slack thumb presses the bottle on the guards is not known. The empty-bottle drills only show that it stays in.
- A weight touches its board if the index closes to a fist with no bottle. That line then pulls nothing.
- [judge.py](../catch/judge.py) can print "held" up to 530 g. **Do not use it for permission.**
- **Cost: roughly $25–45** without screws, clamps, braid and sand, my estimate. The only price I found is an undated $3.26 for a [2×4×8](https://homedepot.com/b/Lumber-Composites/2x4/2x8/N-5yc1vZbqpgZ1z0ywxvZ1z0ywxx). Plywood and batten are unpriced.

## Rebuild

```sh
PY=/Users/molin/AmazingHand/.venv/bin/python
export HAND_OUT=/Users/molin/AmazingHand/cad/personal/out    # read only
$PY station.py --step && $PY noload.py
$PY check_station.py                  # 30 s, four processes
$PY -m pytest -q test_station.py      # planted faults, 15 s
$PY draw.py                           # 30 s
```

`slides.py` holds the slide forces, `nest_search.py` finds a sheet layout.
