# Removable Talon wrist adapter

Joins the personal tendon hand to the deskarm Talon roll stage. It keeps 12_roll_cup, 29_band and the J5 servo. Remove 36, 37, both TPU tips and J6.

| File | Use |
| --- | --- |
| `make_wrist.py` | CadQuery generator, all dimensions at the top |
| `check_wrist.py` | Fit, access and motion checks against the real Talon meshes, results in `check_report.json` |
| `transform.json` | Hand to Talon transform and palm interface numbers |
| `step/A_talon_base.step`, `step/B_palm_plate.step` | Parts in the Talon hand frame |
| `step/wrist_adapter_hand_frame.step` | A and B in the hand frame, for the parent assembly |
| `stl/` | Same parts and a palm trial block, in print orientation |

```bash
PY=/path/to/deskarm/.venv/bin/python
$PY -B make_wrist.py && $PY -B check_wrist.py /path/to/deskarm
```

## Frame

`talon = [y + 103, -z + 11.781, -x]` for hand `[x, y, z]` in mm. The wrist crease is 103 mm from J4. The hand is centred on the J5 roll axis, which sits 11.781 mm off the middle of the band. At roll 0 the thumb side points up and the palm faces Talon +Y. J5 then turns 84° toward palm up or palm down.

## Palm requirements

- Flat face at y = 0, up to 60 x 31 mm with 7 mm corners.
- Four M3 at x = ±18, z = ±8. Screws are M3 x 10 from the arm side and reach 7.2 mm into the palm. Use a 2.62 mm pilot at least 8 mm deep (the arm's own size), or a trapped nut whose near face is 3.5 to 4.5 mm from y = 0.
- Clear centre 16 x 12 mm (|x| < 8, |z| < 6) for the servo bus lead.
- Tendons enter at x = ±24, z = 0, ±3.6, ±7.2. All ten pass through A and B. The five-line prototype uses five ports. Four of its unused ports end at braces just past the heel.
- The Talon base rises to z = 37 on the back of the hand between y = -20.5 and y = -15. Keep any cuff or glove clear of it.

## Assembly

Hardware: the four M3 x 25 from the claw, eight M3 x 10 button heads, four plain M3 nuts.

1. Press four nuts into A from inside its hollow.
2. Bolt A to 29 and 12 with the original M3 x 25. The 3.5 mm seat matches the claw, so thread depth is unchanged at 7 mm.
3. On the bench, bolt B to the palm with four M3 x 10 from behind.
4. Slide B over A with the key on the thumb side. It cannot seat upside down. Fit four M3 x 10 from the palm and back sides.

To remove the hand, unplug the bus lead, free the sheaths and take out the four side screws. J5 stays assembled.

## Tendon path

Sheaths (2 mm outside diameter) run straight along the thumb and pinky sides of the cup, outside the servo. They drop sideways into the slots in A and stop against a 1.5 mm ledge in B. Put a loose tie around the cup to hold them. Behind the cup (Talon x < 32) they must hang in a free loop to a forearm tie. The end moves 33.5 mm between neutral and full roll, and J4 pitch needs about 42 mm more. Start with 80 mm of slack and check by hand.

## Print

The [Kobra X check](../printing/README.md) sliced both oriented wrist parts in PETG at 0.16 mm, 4 walls and 40% infill without supports. Use `palm_stub` to check the bolt pattern. Test the thread fit in scrap before assembling the palm.

## Assumptions and limits

- The arm meshes and J5 envelope are the Talon project's nominal models. Nothing here has been printed or load tested.
- **Mass is the main limit.** The claw and J6 being removed weigh about 104 g. For the same shoulder load as the claw with a 20 g cube, the hand can weigh about 77 g (solid adapter, centre of mass 75 mm past the crease). Keep the tendon motors off the hand.
- The tendon actuator location, tendon count and 2 mm sheath are assumed. The ledge holds only about 0.4 mm of sheath on each side, so use metal end ferrules for high tension.
- Motion checks cover the adapter and a 10 mm palm block, not the full hand, cables or desk.
