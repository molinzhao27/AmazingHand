# Passive-return simulation

A MuJoCo rig of the measured right hand: 14 spring-loaded flexion hinges and one
pull-only tendon per digit. With no command, the springs alone hold the `rest` pose.

![Rest, tendons reeled in, after release](preview.png)

Rows: rest, all tendons in, after release. Columns: dorsal, thumb side, palmar.

```sh
PY=/Users/molin/AmazingHand/.venv/bin
$PY/python check.py                    # all diagnostics, writes report.json
$PY/mjpython view.py --demo            # viewer, cycles each tendon
$PY/python view.py --skin --render out/skin.png
$PY/python model.py                    # regenerate hand.xml after a profile change
```

`hand.xml` also opens on its own; load its `rest` keyframe. Five sliders set the
tendon reeled in, in mm. Zero is slack in every reachable pose.

## Results (`slim`, MuJoCo 4.2.0)

| Test | Result |
| --- | --- |
| Joint and tip positions vs `rig.py`, rest and 200 random poses | under 0.000001 mm |
| Held 5 s at rest, gravity on, no command | no measurable drift |
| Released after all tendons pulled (36° off, tips up to 75 mm away) | within 1° in 0.21 s, then exact |
| Released after 1 N on each fingertip, dorsal / palmar | within 1° in 0.19 s / 0.16 s, then exact |
| Released from 20 random poses | within 1° in at most 0.25 s, then exact |
| Each tendon over its full travel (15 to 22 mm) | closes steadily, stays inside joint limits, moves no other digit |

Exact return is a property of the frictionless model in the palm-down orientation
the springs are preloaded for. Two things break it:

| Cause | Worst joint | Worst tip |
| --- | --- | --- |
| Hand turned palm up (worst of six orientations) | 4.9° | 8.9 mm |
| Dry friction 2 mN·m per joint | 1.2° | 2.5 mm |
| Dry friction 5 mN·m per joint | 2.9° | 6.3 mm |
| Dry friction 10 mN·m per joint | 5.7° | 12.7 mm |

The friction error is friction divided by spring stiffness, so on hardware this is
the ratio to measure: load a digit, release it, and record where it stops from
both directions.

## Limits

- **Not the mechanism.** Links are tapered, rounded solids from the measured
  widths. There are no real joints, springs, tendon routing or motors.
- **Assumed numbers.** Everything in `ASSUMED` in `model.py`: density, moment arms,
  stiffness, damping, joint ranges and tension. Tension only sets the scale of the
  springs. Return times follow from the assumed damping. Nothing here is a force
  or speed rating.
- **Fixed bases.** Finger splay and roll, and the whole thumb CMC, stay at their
  rest values. The profile's `curl` moves the thumb at the CMC, so the thumb's
  flexed target here is invented.
- **Ideal tendons.** Constant moment arms, no routing or sheath friction. Springs
  are chosen so that one tension closes every joint towards `curl`.
- **Digits pass through each other.** Links only collide with outside objects
  (`contype=2 conaffinity=1`). Closing the index alone overlaps the resting thumb
  tip by 2 mm; the other single-digit closures and the all-digit end pose stay clear.
- The skin is visual only. It adds no stiffness, though a real glove would.
- Joint friction needs the stiff solver settings in `model.py`. MuJoCo's defaults
  creep back to zero error and falsely show perfect return.
