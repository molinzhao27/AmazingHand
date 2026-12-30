# Stroke and force budget, ten desk lines

**Earlier sizing study.** The current [routed calculations](../layout/README.md) include rounded lips, the actual short fixed sheaths and a 7.9 mm bend drum. Use those for travel. Keep this study for the assumptions and sensitivity cases only.

**Calculated from CAD and assumed friction, stiffness and loads. Nothing here is measured.** Hand, rack and poses are those of commit `33573c5`. No servo settings: forces are line tension, and servo duty or PWM does not predict them.

## Decisions

1. **Keep both drums and the STS3215-C001.** All ten strokes fit in the nominal case at 13% of rated torque or less.
2. **Do not put rest at the servo's centre.** With ±1300 counts (±13.5 mm of line), a fist then falls short by 2.2 mm on index, 3.5 on middle and 2.0 on ring. Fit the spool with rest offset toward pay-out, as in the table.
3. **Friction decides whether this works.** The fist needs 6 to 8 N at the drum nominally, but 18 to 27 N on the four long fingers if every assumption is bad. That passes the 20 N limit of a bare PTFE sheath end. Measure one index line before buying ten servos.
4. **Treat middle and ring splay as two positions, in or out.** Their whole strokes are 0.54 and 0.38 mm. Line stretch at 4.5 N is 0.35 and 0.33 mm. Accurate angles in between need a sensor at the joint.
5. **Fix the desk sheaths in place.** Changing a sheath's total bend by 90° shifts the line 0.39 mm, more than the full ring splay.
6. **A mechanical release is still required.** At 6 V stall a servo could pull about 240 N on a flexor drum and 498 N on a small drum.

## Nominal budget

| Line | Poses need, mm | With stretch + 1 mm slack | Left of 26.9 / 13.0 mm | Finger N, assumed | Drum N (low to high) | Rest offset toward pay-out |
|---|---|---|---|---|---|---|
| index flex | 18.9 | 20.4 | 6.5 | 4.8 | 7.4 (5.0 to 24.5) | 5.5 mm, 47° |
| middle flex | 21.4 | 23.0 | **3.9** | 4.8 | 7.8 (5.1 to 26.6) | 5.6 mm, 48° |
| ring flex | 19.6 | 21.1 | 5.9 | 4.6 | 7.1 (4.8 to 22.7) | 5.0 mm, 42° |
| little flex | 16.1 | 17.5 | 9.4 | 4.0 | 6.0 (4.2 to 18.3) | 3.4 mm, 29° |
| thumb flex | 5.5 | 6.8 | 20.2 | 2.65 | 3.4 (2.8 to 6.9) | 1.6 mm, 14° |
| index side | 1.53 | 2.9 | 10.1 | 4.5 | 5.2 (3.1 to 11.8) | 0.9 mm, 16° |
| middle side | 0.54 | 1.9 | 11.1 | 4.5 | 5.4 (3.1 to 12.3) | 0.4 mm, 8° |
| ring side | 0.38 | 1.7 | 11.3 | 4.5 | 5.1 (3.1 to 11.2) | 0.4 mm, 6° |
| little side | 1.41 | 2.8 | 10.2 | 4.5 | 5.5 (3.1 to 13.0) | 0.9 mm, 15° |
| thumb side | 4.87 | 6.2 | 6.7 | 4.5 | 6.4 (3.3 to 18.3) | 2.6 mm, 46° |

- **Poses need** is the full range over all eight poses, including pay-out from rest to straight (5.3 mm on the middle).
- **High case:** the middle needs 29.5 mm, 2.6 mm more than ±1300 counts allow. One wrap of the drum allows 33 mm.
- **Full hard stops** need 24.3 mm on the middle before stretch, against 21.4 mm for the fist.

## Precision

| | Flexor | Side line |
|---|---|---|
| One servo count | 0.010 mm, up to 0.20° at one joint | 0.005 mm, 0.04° |
| Gear play, 0.5° limit | 0.059 mm. Hidden while the line stays tight | 0.028 mm |
| Travel lost on reversal, nominal | 0.03 to 0.11 mm | 0.03 to 0.09 mm |
| Same, high case | 0.8 to 3.5 mm | 1.2 to 2.4 mm |
| 3 N of unknown tension | up to 5.8° at one joint | up to 2.1°. Ring range is 3°, middle 4° |
| Leverage over the poses | changes up to 1.6x per joint | changes up to 8% |

Motor steps are not the limit. Friction and stretch are. The servo deadband is taken as one count; read the real setting.

## Servo choice, same drums, 6 V

| | STS3215-C001 | STS3032-C001 | SCS0009 |
|---|---|---|---|
| Rated pull, flexor / side drum | 58 / 121 N | 22 / 45 N | 11 / 23 N |
| Hardest pose, share of rated: nominal / high | 13% / 46% | 36% / 122% | 72% / 244% |
| Holding 1 N at the pad, nominal | 26% | 69% | **137%** |
| Step on a flexor drum | 0.010 mm | 0.010 mm | 0.035 mm |

SCS0009 suits only a light, empty finger. STS3032 would work with low friction but costs more. The STS3215's extra torque is margin, not usable force: the sheath end limits the line first.

## To reconcile with the release and splay-spring designs

| Item | Allowance |
|---|---|
| Release trip, at the drum | Between 1.25x the measured normal peak and 16 N. Aim near 15 N, so normal pulls stay at or below 12 N |
| Extra line for the release | 3.9 mm on the middle, 5.9 or more on other flexors, 6.7 or more on side lines |
| Splay spring | At the outer stop, no more than 8.4 N of line tension at the thumb and 9.8 N at the fingers (nominal friction). High friction cuts this to 3.9 and 5.5 N |
| 1 N at the pad | Needs 11 to 15 N at the drum. Index, middle, ring and thumb would exceed the 12 N ceiling. Needs metal ferrules, a higher proven limit or less friction |

A release at the desk protects the drum, not the finger. If something pulls a finger open, sheath friction adds to the line force: a 15 N trip then allows about 24 N at the middle finger nominally, and far more with high friction. Placing the release at the hand end avoids most of this.

## Calibrate: servo off, line off the drum

Use a force scale, a ruler or caliper, and known weights. Start with **index_flex**, then **thumb_side** and **ring_side**. Wear eye protection and stay at or below 12 N.

1. **Sheath friction** (`friction`). Lay the sheath as it will stay. Take the finger off and hang 2, 5 and 8 N at the hand end. Pull slowly at the desk and record `pull_n` while the weight rises and `payout_n` while it falls. Three repeats each.
2. **Stretch** (`stretch`). Lock the fingertip end. Pull 2, 5, 8 and 11 N at the desk and record how far the desk end moves as `drum_mm`. Average loading and unloading.
3. **Lost travel** (`lost`). Hang 5 N, pull up, then reverse. Record how far the desk end moves before the weight does.
4. **Finger fitted.** Move it by hand from straight to rest to fist. Line travel should match *Poses need* within 0.5 mm. Then pull slowly to the fist at the desk.

| Result | Then |
|---|---|
| Fist or outer stop at 12 N or less, stroke fits | Continue to one powered servo under the [bring-up steps](../electrical/BRINGUP.md), once a release is fitted |
| Over 12 N | Straighten the sheath, change liner or line, polish the finger guides. Do not raise the force |
| Stretch or lost travel over 0.1 mm on ring or middle side | Keep that splay as two positions |

At any held pose, √(pull x pay-out) estimates the real finger tension. Use it to replace the assumed loads in `LOADS`.

```sh
PY=python
$PY budget.py                            # all three cases, writes budget.json
$PY budget.py --check                    # inputs against the hand geometry, nothing written
$PY budget.py --readings readings.csv    # use your measurements
$PY budget.py --case high --set mu=0.15 --set release_mm=3
```

Units for `readings.csv` are N and mm. Leave cells a test does not use empty.

## Assumptions

| Variable | Low / nominal / high | Basis |
|---|---|---|
| Friction `mu` | 0.04 / 0.12 / 0.21 | [servo study](../selection/DECISION.md). None used this line and sheath |
| Line stiffness `ea_n` | 15000 / 8000 / 3000 N | guess from the same study |
| Hand to rack `run_mm` | 600 / 400 / 300 | assumed. Hand palm down, centred on the rack |
| Extra bend / sheath | 0 / 0 / 90° and 600 mm | assumed |
| Finger-guide wrap that counts | 0 / 50 / 100% | assumed. A fist wraps the long-finger lines 227 to 246° |
| Side tension | 3 / 4.5 / 6 N | supplied estimate, no spring chosen yet |

- At 400 mm the real port positions give 46 to 102° of desk bend, with radii well above 40 mm. `thumb_side` bends most.
- Finger loads are treated as frictionless values at the finger. If they already include finger friction, use `--set finger_share=0`.
- The high case stacks every bad value. It is a stress test, not a forecast.
- Sheath end crush (`seat_mm_per_n`) and release travel (`release_mm`) are **not included** until known. Glove, gravity, speed, creep, knots and wear are not modelled.
