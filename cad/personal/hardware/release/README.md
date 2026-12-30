# Tendon release coupler

A magnetic link in each pull line, on the desk between servo and hand. Too much pull, or a push on the orange tab, separates it.
The servo then pulls against the enclosure instead of the finger.

**Checked in CAD, by calculation and in the slicer. Nothing has been printed, assembled or pulled. It is not a safety device
and has no force rating until you measure one.**

![Closed module, and sections joined and released](preview.png)

## Why this and not electronics

An STS3215-C001 can pull about 264 N on a 6.75 mm spool and 548 N on a 3.25 mm one ([source](../electrical/README.md)). Current
limits do not cap that, and a servo without power can still hold the line. This joint needs no power and has no latch or
friction surface. Only the magnet crosses it.

- **Release stays released.** A line cannot push, so the servo cannot rejoin the halves. You do that by hand.
- **Manual release** pushes directly on the hand half, whatever the servo is doing.
- **A runaway servo** pulls its half onto the end wall, 4 mm past full stroke. The hand half stays free.

## Numbers

| | |
|---|---|
| Size | 116 long x 24 wide x 22.2 high, tab up to 28.7. Fits the 28 mm lanes with 4 mm between |
| Line | straight through, 10.7 above the mounting face, x = 0 |
| Travel | 40.25 mm: 5 spare, **31 useful**, 4.25 spare |
| Middle finger | needs 24.3 mm, 28.2 with your 3.9 mm reserve |
| First target | **10 N at the desk**, never over 12 N until the parts below are tested |
| Range by calculation | 15.6 N down to 3.0 N; a real one may be 35 % lower or 20 % higher |
| One flat of the bolt | about 0.9 N near 10 N |
| Push on the tab | up to about 19 N with a slack line, less with a tight one |
| Print | 45 g PETG, 2 h 30 min, no supports. Shuttles alone: 11 g, 51 min |

![Setting chart, and pull left after release](setting.png)

## Parts for one module

| Qty | Part |
|---|---|
| 1 each | `base`, `lid`, `hand_body`, `hand_cap`, `drive_body`, `drive_cap` from `stl/`, already the right way up |
| 1 | Disc magnet 12 x 10 mm, N45, such as supermagnete S-12-10-N |
| 1 + 1 | M6x10 fully threaded hex bolt and M6 nut (10 across flats), **plain or zinc-plated steel, not stainless** |
| 2 | Smooth steel dowel 3 x 12 mm |
| 4 + 4 | M2x12 countersunk screw and nut |
| 4 + 4 | M3x20 button head screw and nut: 2 for the lid, 2 to mount on a plate 3 to 5 mm thick |

M6 is the one size outside M2/M3. An M3 head is too small to reach 10 N. PETG, 0.16 mm layers, 4 walls, 40 %, as the rest of the hand.
Print the four shuttle parts first and test them before printing the enclosure.

## Assemble

![Exploded shuttles](build.png)

1. Tie an eye in each line, 4 to 6 mm long inside, knot under 3 mm. The knot must end within 8 mm of the dowel.
2. **Lines first.** Feed each eye into its shuttle from the rear until it shows in the dowel slot. Put the dowel through, drop it in, pull back.
3. **Hand shuttle:** drop in the magnet and fit the cap straight away. Magnets snap together and splinter, so handle one at a
   time, with eye protection. Keep them away from children and pacemakers. To change a line later, take the magnet out first.
4. **Drive shuttle:** screw the bolt into the nut, drop both in with flats up, and fit the cap. The cap stops both from turning.
5. Lay both shuttles in the base, hand side towards the arrow. Seat the hand sheath, cut square, 8 mm deep. Fit the lid.
6. With the finger straight the tab must stand at 0. Fully curled it must stay below 31. Correct the line length, not the stops.

## Set the force, with the servo line disconnected

1. **Bolt at 12 flats** (head 2.0 mm deep), about 5 N. Always work up from weak.
2. **Bench pull.** Hang the drive shuttle from a hook with the hand shuttle under it, 20 mm above a soft pad. Hang a bottle below and
   add water slowly until it parts. Weigh the hand shuttle and bottle together: 100 g is 0.98 N.
3. Unscrew the bolt one flat at a time until it parts near the target. Never leave the head proud of the face.
4. **In the enclosure,** tie the servo line to a fixed post. Pull the hand line slowly with a peak-hold gauge, 4 times each at tab positions 0, 15 and 31.
5. **Working pull.** Pull the finger through its normal motion from the servo end with the gauge. Write down the highest reading.
6. Copy `pulls_template.csv`, fill it in and run `python calibrate.py pulls.csv --working 8`, with your own number.

| Rule | Reason |
|---|---|
| Lowest release at least 1.25 x highest working pull | no false releases |
| Highest release at most half the lowest failure you measured on that line | protects the weakest part |
| Without failure tests: 12 N at most | keeps clear of the unproven 20 N sheath stop figure |
| Spread under 20 % | more means rubbing or a crooked line |

With 8 N of working pull the window is only 10 to 12 N. If nothing fits in it, reduce friction. Do not raise the setting. A
measured 5 N on the bare line allows 6.3 N. Set each splay line from its own readings.

**Find the weakest part** by pulling spare samples to failure or slip: sheath end in its stop, both knots, fingertip stopper, cord
clamps, wrist fitting. My guess is the sheath end. It has 1.87 mm² of contact here, so 5.4 MPa at 10 N, while plain PTFE
gives 1 % at 4 to 5 MPa. Expect it to creep under long holds.

## Use

- **Before each session** push the tab once with the servo off and feel it part. Repeat the pull test after any change to bolt, magnet, line or lid.
- **Release:** push the tab in the direction of the arrow. There is one tab per line and no single release for all ten.
- **Re-arm:** find the cause, return the servo to its paid-out position, switch it off. Then slide the drive shuttle to the hand
  shuttle with a 2.5 mm key in its hole until it clicks.

## Fit to the rack

1. Order: servo, **splay spring, coupler**, sheath, hand. A spring on the servo side cannot pull the finger after a release and helps the joint open.
2. Bolt the module and its servo to **one rigid plate** with bare line between them, on the same axis. A stalled servo pulls the two together with the
   forces above, which a sheath cannot carry. The plate and its fixings need their own check.
3. Keep the servo's lower end, where its magnetic encoder is, at least 60 mm behind the servo face, so 100 mm from the magnet.
4. Set software limits inside 0 to 31 mm: 263° at 6.75 mm. The servo must not reach the end wall in normal use.
5. Software cannot see a release. Treat a sudden loss of load as one, stop, and never retry.
6. Ten lanes take 276 x 116 mm. Leave 10 mm of straight sheath, then bends of 40 mm radius or more. Leave room above the lid for a hand.

Hole positions and all other coordinates are in [release.json](release.json). The assembly is [release_module.step](step/release_module.step).
The coupler adds no spring to the line. Its 0.2 to 0.3 mm of play is taken up by the first pull; knot settling is extra.

## Limits

- **It limits the desk end only.** If someone forces a finger open, sheath friction adds to the release force: 10 N at the desk
  can be 11 to 19 N at the hand (180° of bend, friction 0.04 to 0.21).
- **Stall load on the enclosure is a hand calculation.** The dowel sees 157 MPa on a curl line and 326 MPa on a splay line, the plastic under it
  12 and 24 MPa. The line may break first; its strength is not chosen. Do not stall a servo to try it.
- **After a release** some pull remains until the halves are apart: about 2 N at 3 mm, if the servo stops right there.
- **Neighbours:** magnets 28 mm apart push each other along the line by up to 0.5 N. Test the release with both neighbours fitted.
  At 22 mm it would be 1.2 N.
- **The tab** jams only above a friction of about 0.73. Dirt and steel filings are drawn to the magnet, so keep the slot clean.
- Not covered: wear, creep, impact, temperature, fast pulls, line strength. Heat above 80 °C weakens the magnet for good.

## Rebuild and check

```sh
PY=/Users/molin/AmazingHand/.venv/bin/python
$PY release.py                       # stl/, step/, release.json
$PY force.py                         # force.json, setting.png
$PY -m pytest -q test_release.py     # 28 checks
$PY check_slicing.py                 # Kobra X, PETG, writes slicing.json
$PY render.py                        # preview.png, build.png
```

## Sources

- Magnet: [S-12-10-N data sheet](https://www.supermagnete.fi/eng/data_sheet_S-12-10-N.pdf) (1.32 to 1.37 T, 80 °C) and the maker's
  [force calculator](https://www.supermagnete.nl/eng/adhesive-force-calculation). For three similar magnets on a steel plate the calculator gives 0.82 to 0.93 of `force.py`, average
  0.85, and the best estimate uses that. The maker's [FAQ diagram](https://www.supermagnete.nl/eng/faq/What-factors-affect-the-adhesive-force-and-strength-of-a-magnet)
  is lower, 0.55 at 1 mm. The shaded band reaches down to that.
- Bolt head 10 across flats, 4 high: [DIN 931/933 table](https://wermac.org/bolts/metricBDC.html). PTFE: [Protolabs sheet](https://www.protolabs.com/media/nrknfrcm/2026-026-cnc-material-data-sheet_ptfe-teflon.pdf).
- Pulls, radii, lane pitch, reserve and the 20 N sheath figure come from the electrical pack and the rack design. Prices and stock were not checked.
