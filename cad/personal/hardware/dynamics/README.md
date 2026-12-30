# Ten-line dynamics model

MuJoCo model of the planned mechanism: 14 finger hinges, 5 side hinges, 10 pull-only lines.
It is separate from `../../simulation/`, which stays the five-line baseline.

**The side hinges are provisional until `../interfaces.json` exists.** Nothing here was measured on hardware.

```sh
PY=/Users/molin/AmazingHand/.venv/bin/python
$PY check.py                          # writes hand10.xml and report.json, tests both, about 10 s
$PY check.py --interfaces PATH        # same with another side-hinge file
$PY check.py --set elastic_ea_n=40    # change any number in ASSUMED (model.py)
$PY check.py --out DIR                # leave the files here alone
$PY model.py                          # only writes hand10.xml
$PY links.py                          # only after digit.py or mechanism.py changed
```

`check.py` exits 1 if a check of the model fails. Findings about the mechanism never change the exit code.

## Use the real side hinges

1. Save the CAD result as `../interfaces.json` (`cad/personal/hardware/interfaces.json`). It is picked up by default.
   The format is at the top of `interfaces.py`; `provisional_interfaces.json` is a complete example.
2. Run `check.py`. The first line must no longer say `PROVISIONAL`.
3. Commit the new `hand10.xml` and `report.json`. Both record the file's name and checksum.

A file is refused if a digit is missing, 0 is outside the limits, the table does not cover the limits, side pull
does not rise with outward angle, or the side spring cannot hold rest. Rows every 2 to 5 degrees with 0.001 mm
resolution are enough. Moment arms come from the slope of the table, so rounding to 0.1 mm would spoil them.

## Conventions

- Controls 0 to 9: index, middle, ring, little, thumb `_flex`, then the same order `_side`. Unit: mm of line reeled
  in from the calibrated rest pose, so all zeros is rest. The lowest command is slack in every pose.
- Load the `rest` keyframe first. Joint 0 is a straight digit at its rest splay.
- MCP angles are measured from the digit's own tab. Subtract 10 deg for the index and add 12 for the thumb to get
  the angle against the palm.
- When a side hinge moves, also add its `flex_pull` from the table to that digit's flexor command.

## What is modelled

| Part | Source |
| --- | --- |
| Finger hinges, stops, flexor guides, elastic path | `mechanism.py`, `digit.py`; torques agree to 1e-8 mm of arm |
| Link mass and inertia | CAD solids and steel pins (`links.json`), 65 g for all digits |
| Side hinge, both pull tables | interface file, matched by 1 to 3 equivalent guide spans, worst error 0.0001 mm |
| Five dorsal cords, clamped at each joint | path from `digit.py`, stiffness **assumed** (20 N per unit strain) |
| Five side return springs | **assumed**, 30 N·mm inward at rest. A pull-only side line needs one; the CAD has none yet |
| Line stiffness, 15 N cap, 2 N resting flexor tension, damping | **assumed** |

Cord preload is solved so that rest balances weight, palm down, at 2 N on each flexor.

## Results with provisional side hinges

| Question | Answer |
| --- | --- |
| Hinge positions against separate matrix maths, 300 random poses | within 1e-8 mm |
| Does one command move another digit? | No (rigid palm, separate lines) |
| Side command to its outer limit | reached with 1.0 to 1.9 mm of line for fingers, 3.8 mm for the thumb, under 6.5 N |
| Side command, effect on its own finger joints | up to 1.1 deg, thumb 9 deg; under 0.3 deg after the flexor correction |
| Flexor command, effect on its own side angle | up to 0.12 deg |
| Flexor to `curl` | **not exact**: up to 7.3 deg off at one joint (middle MCP), fingertip up to 7.8 mm off |
| Flexor to all hard stops | reached, 11 to 19 mm of line |
| Release to the rest command, no friction | within 1 deg in 0.34 s or less, then exact |
| Release with 1 mN·m dry friction per hinge | stops up to 4.5 deg from rest (fingers), 0.13 deg (side) |
| 0.5 mm of lost line motion | 2.4 to 5.7 deg at a finger joint, 3.6 to 4.2 deg of splay, 4 to 6.5 mm at the tip |

### Design problems it shows

- **Rest needs power.** With every line slack the cords pull all digits straight, up to 36 deg from rest. With
  no resting flexor tension (`hold_n=0`) the finger joints keep rest with slack lines, but only palm down. The side
  hinges always drop to their inner limit.
- **Turning the hand over breaks the rest pose.** The index MCP opens by 29 deg and the tip moves 29 mm, although the
  line does not move: the joints of one finger trade angle with each other. Weight there is 4.3 N·mm and the cord
  only resists with 6.7 N·mm per radian. Staying under 5 deg takes about 15 times the cord stiffness, and then
  curling needs almost the full 15 N.
- **Soft cord snaps.** At 8 N per unit strain, still stiffer than typical 1 mm silicone, a finger does not come back
  to rest (16 deg off).
- **One line can match `curl` only with cords matched joint by joint**, 1.3 to 3.3 N/mm at 4 N of line tension
  (values in `report.json`, `cords`). One cord type at the present clamp spacing cannot do it.
- **Side control is coarse.** The whole middle or ring splay is about 1 mm of line. A longer side arm helps directly.
- A side limit of exactly 0 lets the spring hold rest against a stop with that line slack. The first bit of travel
  then takes up slack, and the report says so under `lines_stay_tight`.

## Limits

- No collisions. Digits pass through each other and the palm; swept clearance needs the CAD.
- No glove, side yoke, cable or servo mass, and no glove stiffness. More weight makes the sag worse.
- Gear play stays hidden while a line is tight, and every line stayed above 1.7 N in all held poses. Sheath friction is not
  hidden. `report.json` has an example (friction 0.1, 180 deg of bend): 0.16 to 0.41 mm lost. It is a formula, not
  part of the simulation.
- Settle times follow from the assumed damping and are not a speed rating.
- The pull table has one angle, so a side line that also changes with finger curl is not covered.
- `*_eq*` sites are fitted points. Do not read them as routing.
- MuJoCo rounds numbers when it saves XML itself (0.005 deg after 0.5 s). Use the exported file.
