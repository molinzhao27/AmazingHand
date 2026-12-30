# Assembly and tuning

Build and test **one module on the ring finger first**. It has the most force to spare. Wear eye protection when handling the spring.

## Print

As exported, no supports: PETG, 0.16 mm layers, 4 walls, 40 % infill. Then:

- Drill the line holes 1.3 mm (plug, housing rear wall) and the sheath bores 2.2 mm, 8 mm deep.
- The rod must slide through the cage by its own weight. File the rod's edges if not.
- Check that the plug seats, and lifts only after being pulled out.

## Build

```
servo ==sheath or bare==| [drawbar]--gap--[cage rear wall |~~spring~~|wheel]  [cage tray] |==plug==sheath== hand
                        rear wall                                                          front wall
```

1. **Wheel:** push the M2x16 through from the flat side, fit an M2 nut in the boss, tighten hard. Screw and wheel must turn as one.
2. **Rod nut:** drop an M2 nut into the slot near the rod's end.
3. Slide the rod through the cage's rear wall from the servo side. Put the spring over the rod, inside the cage.
4. Press the wheel onto the spring (about 4.5 N) and start the screw in the rod nut. Turn about 17 turns until the wheel stops on the rod end.
   The gap is closed and the scale reads about 7.
5. **Clamps:** M3 nut in the pocket underneath each tray. From above: washer, washer, M3x6. Leave loose.
6. Screw the housing to the board with two M3x10 button heads, holes 65 mm apart. They sit flush under the moving parts.
7. Lower cage and drawbar in together.

## Check the scale

Do this before the lines go in, with cage and drawbar out of the housing.

1. Clamp a line in each tray: 1.5 turns round the screw between the two washers. Hang the drawbar's line from a hook.
2. Hang 800, 1000 and 1300 g from the cage's line, over something soft. The gap should open near 725 g (600 to 860 g).
3. Run `settings.py spring 800:7.8 1000:9.8 1300:12.7` with your own readings. Copy `gain` and `offset` into `bench.json`.
   If `rate_in_tolerance` is false, it is the wrong spring or something rubs.

## Fit the lines

Servo off, plug out.

1. Thread the finger line through its sheath, the plug and into the cage tray. Seat the plug.
2. Finger on its rest stop, line just snug, cage front **between the two SET marks** (1 and 3 mm from the front wall). Wrap 1.5 turns and tighten.
3. Thread the servo line through the rear wall to the drawbar tray. Drum at its release position, line just snug, wrap and tighten.
4. Back the drum off 1.5 mm of line (26 deg at 3.25 mm). That slack lets the finger reach its rest stop.
5. Trim the tails so they cannot reach the wheel.

## Tune

1. Start with a low torque limit, about 5 % (near 25 N at stall figures). It protects the line. It is not what limits the finger.
2. Step the servo in until the finger touches its spread stop. If the gap is already open, enter the scale reading as
   `scale_at_spread_stop_N`. If it is still closed, the pull is under 7.1 N: leave `null`.
3. Go on until the gap is about 1.7 mm (stroke + 10 mm of line). Lift the hand on edge and check that the finger stays on its stop.
   If it does not, add travel up to the full setting in `settings.csv`. If that is not enough, straighten the sheath or soften the return cord.
4. Save this count as SPREAD. Save the slack position from step 4 above as REST. No position in between is meaningful.
5. Keep at least 2 mm of travel left (first mark from the rear wall).
6. Cycle 20 times. The finger must reach both stops every time and the reading should repeat within about 0.5 N.
7. Read the scale again after a day under use. A lower reading means the sheath has shortened: add travel.

## Better numbers for `bench.json`

| entry | how |
|---|---|
| `return_rest_N` | pull the bare spread line with a spring scale until the finger just leaves its rest stop |
| `return_full_N` | the same, just before the spread stop. This decides more than any other reading |
| `squash_mm_per_N` | finger on its spread stop, gap open: change in cage position divided by change in reading |
| `length_mm`, `bend_deg` | the real sheath: length, and all bends added up |

## Release

**Servo off first.** Hold the plug, pull it 2.5 mm towards the hand, lift, and let it ease towards the module. The finger returns to rest.
To reset: servo to REST, plug back in its seat, cage between the SET marks.
