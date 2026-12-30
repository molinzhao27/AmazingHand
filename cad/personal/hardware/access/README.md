# Assembly access audit, ten-line hand

**The hand can be built as drawn, in the order below.** Nothing is permanently blocked, but some steps only work in one order and four screws need a long driver. Checked on the 67 solids in `assembly/hand_10.step` at parent `6b3e7cf`, with palm, truss, neighbouring fingers and lines present. **CAD only: nothing has been printed or assembled.**

```sh
cd cad/personal && python -m hardware.access.audit    # about 40 s the first time, exits 1 on a failure, -v lists every row
```

## What will stop a builder

Positions are hand-frame mm (X little side, Y fingertips, Z back of the hand).

| # | Problem | Where | Do this |
|---|---|---|---|
| 1 | The return clamps sit deep in a narrow bore. The 11 mm short leg of a 0.9 mm L-key does not reach | index (-19.7, 73.9, -4.3) 10.5 mm deep; middle (3.2, 74.5, -0.9) 12.25; ring (8.7, 70.7, -1.6) 11.25; little (27.1, 61.0, -4.2) 10.0 | Long straight 0.9 mm driver, sizes below |
| 2 | The curl line crosses 1 mm under each knuckle dowel, where the press support and removal tool go | under all four dowels in row 3 | Thread the curl lines last. `knuckles/ASSEMBLY.md` has it before the dowel |
| 3 | Seated dowels are not level with the plate. A flat press stops early and loses grip in the lower plate | middle (-4.6, 81.6, 4.5) 1.73 mm below; little (35.1, 67.3, -0.5) 1.41; ring (16.4, 77.4, 3.5) 0.87; index (-27.0, 79.7, 2.3) level | Finish with a 1.8 mm flat punch |
| 4 | Some finger dowels cannot go in or out on the hand. The middle MCP dowel is 14 mm long with 9.4 and 7.7 mm beside it | middle (-4.7, 94.8, 1.5) | Fit every finger dowel on the bench. For middle MCP, take the finger off |
| 5 | A straight driver does not fit the middle finger's three elastic clamps. The index finger is 14 to 17 mm away | (-7.0, 122.0, -5.0), (-7.3, 153.8, -27.9), (-7.4, 164.3, -45.9) | Set them on the bench. An L-key does fit later |
| 6 | The thumb hinge dowel is held by its press fit alone. Its inner end faces the thumb curl line | (-35.9, 20.1, -5.5) | Press from the outer side, before the thumb curl line. Check for creep |

## Safe tool sizes

| Job | Tool that clears | Limit |
|---|---|---|
| Return clamp | 0.9 mm hex, straight | last 1 mm: 1.5 mm across at most. From 1 to 13 mm above the screw: 2.0. Beyond 13 mm: 10 |
| Play screw | 0.9 mm hex | head is level with the plate; no practical limit |
| Seat a knuckle dowel | 1.8 mm flat punch, at least 3 mm long | body 8 mm at most, from 1 mm above the plate |
| Support while pressing | 6 mm post, centred 1.5 mm towards the fingertip, at least 3.5 mm tall | bears on the round lower plate; curl line out |
| Thumb dowel | clamp jaws | inner side 8 mm at most for the first 40 mm; outer side 12 mm is clear |
| Thumb nuts, M2 | 4 mm socket, 6.5 mm outside | clear. Full 2.0 mm high screw heads also clear through the whole swing |

### Taking a knuckle dowel out: the stepped tool works

Keep the 1.0 mm hole and the 0.6 mm shoulder. **Tip 0.9 mm x 5.5 mm, shank 1.8 mm.** The shank stays outside the hole; a handle up to 10 mm across can start 3.5 mm below the plate.

One full push lifts the dowel 4.9 mm. That frees it from the lower plate on all four fingers (grip there is 3.2 to 4.3 mm) and leaves enough to pull with pliers: 4.9 mm index, 3.2 middle, 4.0 ring, 3.5 little.

- Slacken the curl line and hold it 2 mm to one side first. It lies straight across the hole.
- Do not use a long plain 0.9 mm key. By hand calculation it buckles near 40 N with 20 mm exposed; the 5.5 mm tip holds about 500 N. The real press force is unknown.
- A 1.25 mm hole is not needed. It would remove 19 % of the shoulder area.

## Build order

**A. Bare palm**

1. Ream the knuckle dowel holes to 2.0 mm from the back and stop at depth: index 12.0, middle 13.7, ring 12.9, little 11.4 mm. Going deeper cuts the shoulder. Use a flat-ended reamer; a drill point is about as deep as the shoulder is thick.
2. Ream the thumb fork to 3.0 mm. Clear the 1.6 mm screw holes and all line holes.
3. Try each base and the carrier without lines. Bases have about 0.2 mm up and down, 0.3 mm sideways.

**B. Bench**

4. Build all five digits on their bases: dowels centred, elastics, elastic clamps. Use a temporary curl line to tune them, then remove it. The base elastic's knot must sit below the surface.

**C. Thumb hinge**

5. Slide the carrier into the fork and press the 3 x 10 dowel from the outer side.

**D. Fingers, any order.** Each one goes in with all the others fitted.

6. Thread the spread line and return cord through their lugs and clevis holes. Leave the curl line out.
7. Slide the finger straight back until the tongue touches the wall.
8. Support the lower plate and press the dowel until level, then to the floor with the 1.8 mm punch.
9. Set the play screw, then tension the cord and tighten the return clamp.

**E. Thumb**

10. Slide the finished thumb into the carrier. Fit two M2x16 from the palm side, nuts on the back. Use plain nuts and thread lock: only 0.2 mm of screw is left past the nut, so a lock nut does not fit.
11. Thread and knot the opposition line.
12. Feed the return elastic's ends in from the rear and tighten its clamp. The inner hole has only 10 mm of room behind it, so use a wire loop.

**F. Curl lines last**

13. Thread all five from fingertip to wrist with a stiff leader, thumb included. Then fit the sheaths and wrist.

**To replace a finger:** slacken its two knuckle screws, free the curl and spread lines at the wrist, push the dowel up, and slide the finger forward. The other fingers stay on.

## Suggested changes

No geometry change is needed to build it. In order of value:

1. In `knuckles/ASSEMBLY.md`, move Fit step 3 to the end. Replace "level with or just below the plate" and "0.9 mm drift" with the values above, and add the long driver and stepped tool to `hardware.json`.
2. In `thumb/README.md`, move the flexor in step 4 to the end.
3. If no long driver is available, M2x12 grubs in the same bores bring the hex up to about 2 to 4 mm deep. No reprint.
4. At the next palm print, add a small lip at the inner end of the thumb dowel hole as a depth stop.

## What was and was not checked

- Straight tool paths, straight insertion in 0.5 mm steps, and lines at both ends and the middle of each spread or thumb range. Four deliberate collisions confirm the probes detect contact.
- Finger poses are the rest pose. L-key legs are taken as 11 and 33 mm; measure yours.
- Not covered: print error, press force, plate strength while pressing, knot tying, threading friction, hands in the way, glove or covers. Bench adapter and stand parts were not loaded; only the palm's four M3 holes were checked.
- `ring_base` would not mesh cleanly from the STEP, so its committed print file stands in, matched by volume.
