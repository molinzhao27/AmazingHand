# What one pull per motion can do

The [MuJoCo model](trimmed.xml) uses **19 hinges and 10 pull-only inputs**. Bend and side are independent per digit. The finger joints on one bend line share its force. The five side joints use the actual [knuckle and thumb tables](../interfaces.json). The provisional geometry is retained for comparison only.

## Motion and calibration

1. [The kinematic check](report.json) compares the skeleton and guide-centre travel with the hand model. In [the isolated-input study](acceptance.json), each of ten pulls moves one digit while the other nine inputs hold their settings. Fourteen scenario sets each use eleven targets. These are 164 solver trials in total. They do not prove mechanical decoupling in the presence of a glove.
2. [The spring-calibrated sequence](trimmed.json) braids one bend line through each digit. Clear the thumb, fold the four fingers, bring the thumb outside, then reverse. The [moving replay](trajectory.json) sampled 103 configurations and found no overlapping hand solids in 2,793 close-pair checks. MuJoCo supplies poses and idealized tensions. A separate geometry check follows. The solver includes no contact response.
3. The shorter bend paths through guide **centres** suit the ideal model. For physical stroke and the viewer use [taut paths around the rims](../wear/travel.json) and the [bench budget](../layout/budget.json). Reference motions are in mm relative to a pose. Loading these numbers into a servo could move it farther than intended.

## Holding the shape under gravity

[Loaded balance](loaded.py) uses the printed-part mass estimates, gravitational moments, changing moment arms, an assumed sliding coefficient of 0.12 and effective line stiffness of 2.5 N/mm. It holds each side angle fixed and balances the remaining joints against their stops. Six orientations put the palm, fingertips and thumb alternately up and down. Actual spring, braid and sleeve measurements must replace these assumed values.

Worst **tip distance from target** in mm across the six orientations, rounded to 0.1 mm. The first columns use the [original return study](../elastic/README.md). The last two use [matched strips and check cords](../elastic/balanced/README.md). The thumb only changes strip.

| Digit | Original rest | Add check cord at rest | Original fist | Matched rest | Matched fist |
|---|---:|---:|---:|---:|---:|
| Index | 18.9 | 3.4 | 6.5 | 2.9 | 2.8 |
| Middle | 25.6 | 4.0 | 14.6 | 3.4 | 3.7 |
| Ring | 24.2 | 2.5 | 14.3 | 2.4 | 3.0 |
| Little | 19.3 | 2.2 | 12.6 | 1.4 | 1.2 |
| Thumb | 3.1 | — | 3.0 | 3.0 | 2.4 |

[Original cases](loaded.json) · [Matched cases](../elastic/balanced/screen.json) · [294 staged configurations](../elastic/balanced/replay.json)

A single flexor can have almost the same length for a straighter knuckle and a more tightly bent middle joint. The internal check cord blocks that exchange until its spring starts to open. It helps at rest, but it can increase pull on an object and may stay slack for part of a fist. The final example uses an assumed 62 MPa linear material and two spring sizes. It caps the last part of curl to keep margin for a loose line. The 294 independently solved equilibria had no overlaps in 4,212 close-pair checks of the original outer solids. The smallest computed clearance to a loose-line pinch was 1.6 degrees.

**Limitations.** The 1.0 mm round elastic recommended for first fit has unknown spring behaviour. None of the table entries predicts its performance. The balanced model uses the base mass distribution and external shapes, with separate internal cartridge checks. The side-angle constraint suppresses spread drift. Smooth sliding omits stiction, cloth, dynamic shock, changes in screw engagement, grip contact, cable snagging and some compliance. The palm calculation is separate. Read [the index gauge](../pose_gauge/README.md) before building the others.

## Reproduce

Use the project Python in `cad/personal` after [generating the solid models](../REBUILD.md).

```sh
python hardware/dynamics/links.py
python hardware/dynamics/check.py
python hardware/dynamics/balance.py
python hardware/dynamics/acceptance.py
python hardware/dynamics/trajectory.py --steps 16
python hardware/dynamics/loaded.py
python hardware/dynamics/trim.py --slice
python hardware/dynamics/trim_replay.py --steps 16
python hardware/elastic/qualification.py --slice
```

Keep each script in a separate Python process. The MuJoCo comparison uses virtual line springs, and the later fit uses actual rounded routes. A successful comparison can coexist with an inadequate travel or release budget.
