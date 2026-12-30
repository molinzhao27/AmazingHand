# Short lanes: 6.75 mm drums and preload springs

Fixes the travel shortfall on the six MG90S lanes and adds the missing preload spring to the four finger spreads.
All ten controls stay separate. The break loop, line guards and 12 N ceiling stay as they were.

**CAD, calculation and slicing only. Nothing has been printed, loaded or powered. Keep it unpowered.** The hand limits in [START.md](../../START.md) still apply: stop at 8 N on a line or 5 N at a fingertip.

![Spread lane, closed and cut, and its loose parts](preview.png)

## What changed

| | Before | Now |
|---|---|---|
| Small drum, centre of the line | 5 mm | **6.75 mm**, same 18.4 mm flange and same horn screws |
| Line pulled in at 150° / 120° of servo sweep | 11.5 / 9.0 mm | **15.9 / 12.4 mm** |
| Spread lanes | No spring designed | Spring cartridge, held at 6.9 N, up to 7 mm of take-up |
| Drum line to the tray | Bare | Hood over 78 mm. **42 mm stays open** while running, because the sled needs it |

The drive positions, sled and base drilling, ports and tubes do not move. The line now leaves the drum 1.75 mm beside the lane and runs in at 0.7°.

**Why not a bigger drum?** At 7 mm the 12 V brick estimate passes its 5 A limit (5.01 A with two large motors starting during a full hold). 6.75 mm gives 4.95 A, and the shared 2 A fuses carry 1.43 A against a 1.5 A limit. Both margins are thin.

## Travel left, mm

At least 1 mm is wanted. "Worst" is the budget's case with high friction and soft line.

| Lane | Finger moves | Old, normal / worst | 150° servo, normal / worst | 120° servo, normal / worst | Sweep needed, normal / worst |
|---|---:|---:|---:|---:|---:|
| Thumb side | 5.3 | 1.9 / -2.4 | 6.2 / 2.0 | 2.7 / **-1.5** | 105° / 142° |
| Index side | 1.6 | 3.2 / -4.2 | 7.6 / 1.0 | 4.1 / **-2.4** | 93° / 150° |
| Middle side | 0.7 | 4.3 / 2.1 | 8.6 / 6.4 | 5.2 / 3.0 | 84° / 103° |
| Thumb bend | 6.6 | 1.9 / -0.7 | 6.3 / 3.7 | 2.8 / 0.2 | 104° / 127° |
| Ring side | 0.5 | 4.4 / 2.1 | 8.8 / 6.5 | 5.3 / 3.1 | 83° / 102° |
| Little side | 1.5 | 3.3 / -3.6 | 7.6 / 1.5 | 4.2 / **-2.0** | 92° / 146° |

**If your MG90S only turns 120°,** the same parts still work in the normal case, with 2.7 mm or more left on every lane. Measure all six. Put the widest ones on index side, little side and thumb side, and the narrowest on ring and middle side. If a narrow servo runs out, reduce friction. Do not raise the pull or the drum size.

The middle and ring spreads are only 0.7 and 0.5 mm of line, or 6° and 4° of drum. Expect reliable open and closed positions, not fine steps between them.

## Spread lane

The drum line passes through the spring to a puller. Below 6.9 N the cartridge acts as one solid piece. Above that the spring gives, so the finger can rest on its stop while the drum pulls a little further.

| Pull on the line | Value |
|---|---|
| Spring held at | 6.9 N, accept 6.5–7.3 |
| Normal, 1.5 mm of take-up | 7.6 N |
| Puller tube on the rear wall, 7 mm | 10.2 N, at most 10.9 with a stiff spring. The spring is then still over 8 mm from solid |
| Break loop | must part between 9.6 and 12 N, **not chosen or tested yet** |

Order along the line: drum, spring, break loop, hand. If the loop parts, the spring stays on the drive side.

**Spring:** 4 × [Lee LC 026E 12 M](https://www.leespring.com/product/compression-spring-lc026e12m-music-wire), music wire: 9.14 mm outside, 0.66 mm wire, 38.1 mm free, 0.473 N/mm, 6.07 mm solid. It replaces the LC 026E 14 M from [splay](../../splay/), which is longer and softer and would need 0.8 mm more line in the worst case. **I could not read its price.** The 14 M was seen at $8.04 each, so allow about $32 and buy one first. Hardware-store packs near this size cost much less but do not publish a rate, so I did not use one.

## Print

PETG, 0.4 mm nozzle, 0.16 mm layers, 4 walls, 40% infill, no supports. Sliced for the Kobra X with networking blocked ([slicing.json](slicing.json)). Ready projects without G-code are in [plates](plates/).

| Plate | Makes | Weight | Time |
|---|---|---:|---:|
| `drive_first` | One small cradle, guard and drum. Needed six times | 33.0 g | 1 h 53 min |
| `spread_lane_first` | Everything for one spread lane, with hood. Needed four times | 35.7 g | 1 h 53 min |
| `hoods_rest` | Five more hoods. Only two are needed after four spread lanes | 13.7 g | 49 min |

The slicer gives its usual bed temperature warning for this PETG profile. The cradle has 9 mm bridges over the cable tunnel, the sliders have 7 mm ones over the loop slot. Check both on the first print.

## Screws, against the rack's list

| Screw | Change | New total | In the kit |
|---|---|---:|---|
| M2×6 | +8, spring covers | 20 | 30, if it has this length |
| M3×12 | -6 | 18 | not confirmed |
| M3×20 | +6, through hood and tray | 30 | 30, **no spare** |
| M2×10, M3×8, nuts | none | | |

## Build one spread lane

Wear eye protection. The spring is held at about 7 N.

1. Pass the drum line through the cartridge's rear wall, one 2 mm ring, the spring and the puller's tube. Tie the knot in the puller's pocket. It must not pull through the 1.4 mm hole.
2. Set the spring on the rear wall, squeeze it with the puller and drop the flange behind the front wall. Fit the cover with two M2×6.
3. **Set the preload before it goes in the tray.** Hold the cartridge with its rear wall down and hang weights from the drum line. The puller must stay put at 660 g and move by 745 g. Add ring thickness if it moves early, remove some if late. 1 mm changes it by 0.47 N (48 g). Any stack from 0 to 4 mm is allowed.
4. Fit the M2×10 loop posts, 20 mm apart when the loop is tight. Put the loop, cartridge and hand shuttle in the tray and close the lid.
5. With the finger on its rest stop, tie the hand line so the shuttle's rear face is at the first notch, 3 mm from the front wall. Set the drum line snug, then back off 1.5 mm (13° of drum).
6. Lower the hood over the line and fasten it with the tray's rear screw.
7. Read the take-up through the lid against the cover notches: 0, 1.5, 5 and 7 mm. Work near 1.5. **Stop by hand at 2 mm**, which is 7.8 N.

The thumb lanes keep the rack's own tray and only gain the drum, guard and hood.

## Hand locks

**Manual lock ([knuckles](../knuckles/)): build this first.** It needs no extra travel, and the table above applies. Back the screw out before pulling a spread line.

**Self-setting lock ([autolock](../autolock/)): assessed only.** It needs 0.9 mm to lift the strut and then 1.5 mm more slack than now to drop back in, 2.4 mm in all.

| Left after that, mm | 150° normal / worst | 120° normal / worst | Sweep needed, normal / worst |
|---|---:|---:|---:|
| Index | 5.2 / **-1.4** | 1.7 / **-4.8** | 114° / 171° |
| Middle | 6.2 / 4.0 | 2.8 / 0.6 | 105° / 124° |
| Ring | 6.4 / 4.1 | 2.9 / 0.7 | 104° / 123° |
| Little | 5.2 / **-0.9** | 1.8 / **-4.4** | 113° / 167° |

- Travel is enough in the normal case. In the worst case index and little need a servo that really turns about 170°.
- **Seat it unpowered:** remove motor power and move the sled to SLACK. That frees 40 mm of line, far more than the 1.5 mm needed.
- The line must fall below 0.3 N at the finger. Slider weight alone gives about 0.04 N. Sheath and knot drag are unmeasured, so this is not proven.
- Switch only after 50 out of 50 unpowered cycles have set the strut, checked by pushing the finger outward.

## Limits

- **The worst case is a travel check, not permission to pull.** Index and little need about 9 N there and thumb side 10.2 N. All are over the 8 N hand limit. Thumb side would also need a loop above 12.7 N, which the ceiling forbids. Fix the friction first.
- The spring does not protect against overload. It hits a hard stop near 10 N, and a stalled servo can go higher. Only the break loop or the [magnetic release](../../release/) is meant to part.
- Cartridge walls see under 1 MPa at 12 N by hand calculation. Knots, creep and wear are untested.
- Servo sizes are still the rack's assumptions.

## Changes for the parent

Everything outside this folder is in [rack.patch](rack.patch). It applies cleanly to `d50953f`.

1. `git apply cad/personal/hardware/grip/short_lanes/rack.patch`. It edits `rack/rack.py`, `rack/build.py`, `rack/check.py` and `power/design.json` (drum 5 to 6.75 mm).
2. Run `build.py`, `check.py` and `render.py` in `rack/`, and `power.py` in `power/`.
3. Rack README: drum size, spring and hood, screw totals, and drop open problems 1 and 3. Open problem 2, the break thread, stays.
4. Budget: `motion.py` still uses 5 mm and the older spring. Set `MG90S` to 6.75, preload to 6.9 and rate to 0.473, then rebuild. `travel.py` here reads either version.
5. Shopping list: replace the four LC 026E 14 M with LC 026E 12 M if this rack is the one being built.

## Rebuild

```sh
PY=python
$PY spread.py     # stl/, step/, parts.json
$PY travel.py     # travel.json
$PY check.py      # report.json, about 1 min. Tests the patch in a temporary copy
$PY slicing.py    # slicing.json, plates/
$PY render.py     # preview.png
```

[report.json](report.json): no overlaps in six spread-lane states or with the full rack at three sled positions, drums turned through 180°, and all rack and power checks passing with the patch.
