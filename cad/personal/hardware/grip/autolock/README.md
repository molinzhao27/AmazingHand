# Self-setting spread lock (optional)

Replaces the four cone-point lock screws of [../knuckles](../knuckles/README.md). Nothing to turn under the glove and no extra motor.
**CAD and calculation only. Nothing has been printed, loaded or cycled, and no number here is a load rating.**

![Palm side, and cuts through the index strut: set above, raised below](preview.png)

## How it works

- **Set (top right).** A small strut hinged in the outer lug fills the gap to the clevis wall. The finger cannot be pushed
  outward. A spring keeps the strut down. Pushing inward is still stopped by the existing rest stop.
- **Raised (bottom right).** The spread line is tied to the strut's short arm. Its first 0.6 to 0.9 mm lifts the strut in front of a
  recess in the wall. The finger then swings as before.
- **Home.** With the line slack, the return cord brings the finger back and the strut drops in by itself.

Lifting needs 0.5 to 0.9 N by calculation and the finger does not start before about 2.5 N, so the strut is clear before anything pushes on it.
The lock depends only on the spread line, not on the bend, so all ten commands stay independent: a finger can spread straight, at rest or bent.

## Result

| | index | middle | ring | little |
|---|---:|---:|---:|---:|
| free movement before the strut holds, deg | 0.85 | 0.78 | 0.85 | 0.88 |
| extra turn in plastic at 100 N·mm, deg | 0.76 | 0.54 | 0.65 | 0.84 |
| push on the strut at 100 N·mm, N | 14.7 | 13.5 | 14.7 | 15.4 |
| extra line to raise the strut, mm | 0.67 | 0.91 | 0.79 | 0.59 |
| finger stroke after that, mm (unchanged) | 1.53 | 0.54 | 0.38 | 1.41 |

The screw lock is tighter: 0.04° of play. This one gives 1.3 to 1.7° in all at 100 N·mm, about 3 mm at a straight fingertip.
Assumes PETG at 1.8 GPa; read the stiffness as a rough estimate ([stiffness.json](stiffness.json)).

## Checked ([report.json](report.json))

- Set, half raised, raised and falling back, over the whole spread range. Nothing catches and the strut sinks steadily on the way home.
- 54 whole-hand poses: bottle, fist, full spread, and each finger spread alone while straight, at rest and at the bottle bend.
- **With the [assist lines](../../assist/README.md) fitted.** Their nearest approach to a strut is 4.6 mm. No assist part is changed.
- The base still slides in from the front with the strut fitted. Parts stay at least 1.3 mm under the skin.

## Limits

- **The line must go properly slack.** The strut sets only when the line pull at the finger is below about 0.3 N. The spring module's notes expect
  1.1 to 1.6 N of leftover sheath drag, so pay out at least 1.5 mm more than now. If it does not set, the finger is held only by the cord, as today.
- **Nothing reports that it has set.** Push each finger outward by hand before a grip test.
- **It will not release while the finger is being pushed outward.** Let go of the bottle first, then spread. Pulling harder does not help.
- **A knock from the side is no longer soft.** Below 1° the finger is now stiff until something gives.
- The return cord must stay at 2.5 N or more, or the finger starts to move before the strut is clear.
- It holds at zero spread only.

## Why not a tongue on the proximal link

The bottle bends the little finger's knuckle to 26.2°, but it already rests at 24.0°. A tongue that is home at 26.2° is within about 0.3 mm
of home at rest, less than normal print error, so the little finger could not be relied on to spread from rest. A finger that was
already spread would also bend into the guide and jam.

## Build

1. Print the bases back of the finger down, as before, and [all strut lengths](stl/strut_sizes_plate.stl) as laid out: index to little along x, short to long
   along y, 0.1 mm apart. Print the palm as before. The recesses open upward.
2. Ream the lug to 1.5 mm (firm push fit) and the strut to 1.65 mm (free).
3. Off the hand: spring in its pocket, strut over it, pin in from the outer side. The strut must snap down by itself.
4. **Choose the length.** On a temporary spread dowel, finger on its rest stop, use the longest strut that still drops in every time.
5. Pass the spread line through the clevis and lug, then the strut's arm, and knot it in front of the arm (3.2 mm at most).
6. To remove a pin, push it out through the 0.9 mm hole on the inner side.

Buy, per hand: 4 steel dowels 1.5 × 4 mm; 4 compression springs 3 mm outside, 5 mm long, about 0.5 N/mm, no more than 2.5 mm when solid.
The common 0.3 mm wire type is about twice as stiff and leaves too little margin.

## Files

[changes.json](changes.json) is a full list against the current hand. It **replaces** `../knuckles/changes.json`: it keeps the three clevis ties and drops
the screws, their holes and their bases. Struts are drawn set. For a spread pose, turn each strut 16° about its pin.

```sh
cd cad/personal && export HAND_OUT=/path/to/out ASSIST=/path/to/hardware/assist
python -m hardware.grip.autolock.design       # stl/, step/, changes.json, 10 s
python -m hardware.grip.autolock.check        # report.json, about 1 min
python -m hardware.grip.autolock.stiffness    # stiffness.json, 30 s
python -m pytest -q hardware/grip/autolock
```

## First test

Print one index base, its struts and the index clevis. By hand: 50 spread and return cycles, checking each time that the strut set. Then hang
100 g sideways at 100 mm from the dowel for 30 s and look at the strut nose, the pin holes and the wall edge. The changed parts have not been sliced.
