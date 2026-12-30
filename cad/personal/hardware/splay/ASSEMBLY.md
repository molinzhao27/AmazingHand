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

## Tune by hand

Keep the drive disconnected. Clamp the module to the board, guard the spring and use a force gauge on the input
line. The gauge reads tension even when the module gap is shut. Back off fully before adjusting a clamp.

1. Take up slack slowly. Record the travel and gauge reading when the finger reaches its stop. Stop at
   binding, clamp movement, damage or a rise in force without movement. If the gap opens before the stop,
   record the actual scale reading as `scale_at_spread_stop_N`. Otherwise leave it null.
2. Check that releasing returns the finger to rest, then repeat with the hand on edge and with the glove.
   If reach is inconsistent, check the line ends, friction, bend radius and return cord before adding travel.
3. Record REST and SPREAD as measured distances. Leave at least 2 mm of drawbar travel in reserve. Cycle
   by hand 20 times, looking for repeatability within 0.5 N. Recheck after a day for creep.
4. The calculations in `settings.csv` use a sample sheath. The longer settings can exceed rack travel.
   Treat them as scenarios only. The spring has a finite stroke and a hard stop. It cannot provide
   independent overload protection. Require a separate tested mechanical release and the
   [electrical checks](../electrical/BRINGUP.md) before considering powered movement.

## Better numbers for `bench.json`

| entry | how |
|---|---|
| `return_rest_N` | pull the bare spread line with a spring scale until the finger just leaves its rest stop |
| `return_full_N` | the same, just before the spread stop. This decides more than any other reading |
| `squash_mm_per_N` | finger on its spread stop, gap open: change in cage position divided by change in reading |
| `length_mm`, `bend_deg` | the real sheath: length, and all bends added up |

## Release

Isolate power and remove stored line tension before servicing. With the drive line slack and spring
retained, hold the plug, draw it 2.5 mm towards the hand and lift it out. Before refitting verify that
the cage slides freely. Restore the plug and check the cage between the SET marks with the finger at rest.
