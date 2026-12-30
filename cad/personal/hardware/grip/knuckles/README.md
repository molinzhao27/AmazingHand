# Side support for the bottle grip, four long fingers

Keeps index, middle, ring and little from being pushed sideways while they hold the bottle at spread 0.
**CAD and calculation only. Nothing has been printed or loaded, and no number here is a load rating.**

![Changed parts and a cut through the index lock](preview.png)

## What was missing

At rest the tongue already sits on a hard stop, so a finger cannot be pushed *closed*. Only the elastic cord
stops it being pushed *open*, and that holds about 17–23 N·mm. The target is 75–100. Bracing the inner stop
would not have helped the ring or little finger, so this adds two things:

- **Spread lock, one screw per finger.** An M3×4 **cone-point** set screw goes through the clevis top plate, on
  the inner side of the dowel. Its cone wedges behind a small pocket in the tongue and pushes the tongue onto
  its rest stop. Opening loads go to the screw and closing loads to the stop, with 0.05° of play or less.
- **Three ties between the clevises.** Ø4.8 mm bars above the cables. They cut the sideways give at the bottle
  pose by 24–43 % and the palm-to-back give by 25–28 %, for about 0.3 g.

A support that releases itself as the finger curls needs a feature on the proximal phalanx, which was out of
scope. The lock is manual. **Set it for the bottle test, back it out for spreading.**

## Result at 100 N·mm per finger

| | index | middle | ring | little |
|---|---:|---:|---:|---:|
| pushed open, turn in plastic, deg | 0.53 | 0.56 | 0.56 | 0.58 |
| pushed closed, deg | 0.27 | 0.20 | 0.23 | 0.26 |
| extra as the cone beds in the first time, deg | 0.35 | 0.23 | 0.35 | 0.43 |
| side force on the screw, N | 23 | 21 | 23 | 25 |
| sideways give at the bottle fingertip, mm/N, before → after | 0.79 → 0.45 | 0.70 → 0.40 | 0.61 → 0.37 | 0.48 → 0.37 |

Assumes printed PETG at 1.8 GPa. Contact, thread give, dowel bending and creep are not in the first two rows.
A finer mesh moves the palm's share by at most 0.07° (19 %), so read these as ±20 %.
Inputs and finer-mesh values are in [stiffness.json](stiffness.json).

## Fit

- Spread range, travel stops, rest pose, phalanges, cables and thumb are unchanged.
- [report.json](report.json): 72 poses including the bottle pose, no overlap; line and finger gaps match the
  present hand. All 78 assembly-access checks still pass. Every new part is at least 4.6 mm under the skin.
- The screw stays below the plate surface both locked (1.4 mm) and backed out (0.2 mm), so it can stay in
  under the glove. Setting it needs the back of the hand uncovered.
- The pocket follows a flank printed 0.25 mm too far from the screw or 0.3 mm too close.

## Build

1. Print the four bases back of the finger down, as before. Clear any first-layer lip from the cone pocket.
2. Print the palm heel down with supports, as before. The new ties need support under them.
3. Clear the four new 2.5 mm holes. Cut the M3 thread with a tap or the screw itself, before fitting the base.
4. Assemble as in [ASSEMBLY.md](../../knuckles/ASSEMBLY.md). Set the play screw first, then the lock.
5. **Lock:** spread lines slack, finger on its rest stop. Turn in with a 1.5 mm hex key until it just stops
   the finger moving, then no more than a light nip. The thread is only plastic.
6. **Release:** 2½ turns out. The finger must swing its full range freely.
7. After the first load, check for movement and nip again. Stop if the thread turns freely or the plate marks.

**Never pull a spread line with its lock in.** The motor would work directly against the screw. Keep the spread
axes disabled in any powered grip test. Cup-point screws, like the M2 ones already on the list, will chew the pocket.

Buy: 4 × M3×4 cone-point set screw (ISO 4027 / DIN 914), 1.5 mm hex key.

## Files

[changes.json](changes.json) lists every part against the current hand: 4 bases replaced, 4 screws added
(drawn backed out), and 4 holes and 3 ties applied to `palm_10`. Holes and ties do not overlap, so their order
does not matter. All are in assembled rest position, mm. `*_splay_lock_seated.stl` shows the locked position.

```sh
cd cad/personal && export HAND_OUT=/path/to/out      # existing build cache, only read
python -m hardware.grip.knuckles.design              # stl/, step/, changes.json, 10 s
python -m hardware.grip.knuckles.check               # report.json, 1 to 2 min
python -m hardware.grip.knuckles.stiffness           # stiffness.json, 1 min; then again with --fine, about 5 min
python -m pytest -q hardware/grip/knuckles           # 20 s
```

## Still open

- Hang a known weight sideways from one locked finger before trusting any of this: 100 N·mm is about 100 g at
  100 mm from the dowel. Measure the turn in both directions, then leave it for the 30 s hold.
- Thread life in PETG, creep under the cone, and layer strength of the top plate are unmeasured.
- The changed palm has not been sliced. The integrated STEP, plates, parts list and guide are not updated here.
