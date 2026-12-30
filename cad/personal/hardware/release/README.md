# Tendon release coupler

A magnetic link in each pull line, on the desk between servo and hand. The design lets a pull separate a magnet from an adjustable steel bolt. With a slack drive line the halves may follow one another. Test for separation in both conditions.

**Checked in CAD, by calculation and in the slicer. Nothing has been printed, assembled or pulled. It is not a safety device
and has no safety rating. Keep this unpowered.**

![Closed module, and sections joined and released](preview.png)

## Why use a mechanical release

[The 6 V motor data](https://files.seeedstudio.com/products/Feetech/108090023_STS3215-C001_Datasheet.pdf) give a stall torque of 16.5 kgf·cm. Taking a 10% allowance and no losses, that works out to **225 N on a 7.9 mm pitch radius and 548 N on 3.25 mm**. These are screening loads only. The intended test window ends at 12 N. The bench has no validated load protection or sensing.

A lightly loaded drive half can follow the tab and reconnect. The optional [manual bar and stop lid](../relief/README.md) introduce a stop and a latch. A jam downstream can still hold a finger. Keep the lines slack and the drive disconnected while handling the couplers.

## Numbers

| | |
|---|---|
| Size | 126 long x 24 wide x 22.2 high, tab up to 28.7. Fits the 28 mm lanes with 4 mm between |
| Line | straight through, 10.7 above the mounting face, x = 0 |
| Travel | 45.25 mm total, 5 spare, **36 useful**, 4.25 spare |
| Middle finger | 26.63 mm of geometric travel, 31.26 mm with [nominal allowances](../layout/budget.json) |
| Initial calculation | 10 N example. Every channel needs its own pull test. Cap at 12 N or half the weakest measured value, whichever is lower |
| Range by calculation | 15.6 N down to 3.0 N; a real one may be 35 % lower or 20 % higher |
| One flat of the bolt | about 0.9 N near 10 N |
| Push on the tab | up to about 19 N with a slack line, less with a tight one |
| Print | 48.5 g PETG, 2 h 38 min, no supports. Shuttles alone take 12.2 g and 53 min |

![Setting chart, and pull left after release](setting.png)

## Parts for one module

| Qty | Part |
|---|---|
| 1 each | `base`, `lid`, `hand_body`, `hand_cap`, `drive_body`, `drive_cap` from `stl/`, already the right way up |
| 2 | [seat.stl](stl/seat.stl), 5.3 mm OD, 3.7 mm ID, 2.24 mm thick PETG. Both included on [one_release.3mf](../layout/plates/one_release.3mf) |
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
5. Lay both shuttles in the base, hand side towards the arrow. Seat the hand sheath, cut square, 8 mm deep. Fit the lid off the shelf. Seat the two M3 lid nuts deep in their underside pockets. Put a printed ring below each nut before placing the module on the shelf. The shelf keeps the rings in place. Check that a slack nut still catches the screw.
6. With each line at its longest path, align the tab to 0. Its working marks run through 36 mm. Adjust the line so neither stop carries load in normal motion.

## Set the force, with the servo line disconnected

1. **Bolt at 12 flats** (head 2.0 mm deep), about 5 N. Always work up from weak.
2. **Bench pull.** Hang the drive shuttle from a hook with the hand shuttle under it, 20 mm above a soft pad. Hang a bottle below and
   add water slowly until it parts. Weigh the hand shuttle and bottle together: 100 g is 0.98 N.
3. Unscrew the bolt one flat at a time until it parts near the target. Never leave the head proud of the face.
4. **In the enclosure,** tie the servo line to a fixed post. Pull the hand line slowly with a peak-hold gauge, 4 times each at tab positions 0, 18 and 36.
5. **Working pull.** Pull the finger through its normal motion from the servo end with the gauge. Write down the highest reading.
6. Use a separate copy of [pulls_template.csv](pulls_template.csv) for each module and setting. Record the bolt flats or head recess in every row and run `python calibrate.py pulls.csv --working 8`, with your own number.

| Rule | Reason |
|---|---|
| Lowest release at least 1.25 x highest working pull | no false releases |
| Highest release at most half the lowest failure you measured on that line | protects the weakest part |
| No release above 12 N | also applies when the weakest part tests above 24 N |
| Spread under 20 % | more means rubbing or a crooked line |

For a measured working pull of 8 N and a weakest part above 24 N, the allowed range is 10 to 12 N. A 5 N **failure** would cap release at 2.5 N. A 5 N **working** reading would require a minimum trip of 6.25 N. Keep these readings separate. At 9.6 N working pull there is no room left for scatter. Reduce friction or load if the window closes.

**Find the weakest part** by pulling spare samples to failure or slip: sheath end in its stop, both knots, fingertip stopper, cord
clamps, wrist fitting. My guess is the sheath end. It has 1.87 mm² of contact here, so 5.4 MPa at 10 N, while plain PTFE
gives 1 % at 4 to 5 MPa. Expect it to creep under long holds.

## Use

- **Before each session** push the tab once with the servo off and feel it part. Repeat the pull test after any change to bolt, magnet, line or lid.
- **Release:** push the tab towards the hand with the drive half restrained. Verify a visible separation and a slack hand line.
- **Re-arm:** find the cause, return the servo to its paid-out position, switch it off. Then slide the drive shuttle to the hand
  shuttle with a 2.5 mm key in its hole until it clicks.

## Fit to the rack

1. Order: servo, **splay spring, coupler**, sheath, hand. A spring on the servo side cannot pull the finger after a release and helps the joint open.
2. Bolt the module and rack to the [shared rigid support](../layout/README.md) with bare line between them, on the same axis. A stalled servo pulls the two together with the
   forces above, which a sheath cannot carry. The plate and its fixings need their own check.
3. Keep the servo's lower end, where its magnetic encoder is, at least 60 mm behind the servo face, so 100 mm from the magnet.
4. Check the full stroke by hand on the [dummy mount](../drum_test/README.md). The 35.32 mm upper estimate leaves 0.68 mm on the release. Do not use either end wall as a travel reference.
5. Software cannot see a release. Treat a sudden loss of load as one, stop, and never retry.
6. The ten 24 mm bodies span 325.08 x 126 mm on the split rack. Leave 10 mm of straight sheath, then bends of 40 mm radius or more. Leave room above the lid for a hand.

Hole positions and all other coordinates are in [release.json](release.json). The assembly is [release_module.step](step/release_module.step).
The coupler adds no spring to the line. Its 0.2 to 0.3 mm of play is taken up by the first pull; knot settling is extra.

## Limits

- **It limits the desk end only.** If someone forces a finger open, sheath friction adds to the release force: 10 N at the desk
  can be 11 to 19 N at the hand (180° of bend, friction 0.04 to 0.21).
- **Stall load on the enclosure is a hand calculation.** The dowel sees 134 MPa on a curl line and 325 MPa on a splay line, the plastic under it
  9.9 and 24 MPa. The line may break first; its strength is not chosen. Do not stall a servo to try it.
- **After a release** some pull remains until the halves are apart: about 2 N at 3 mm, if the servo stops right there.
- **Neighbours:** magnets 28 mm apart push each other along the line by up to 0.5 N. Test the release with both neighbours fitted.
  At 22 mm it would be 1.2 N.
- **The tab** can jam. The rigid calculation places the threshold near 0.73. Dirt and steel filings are drawn to the magnet, so keep the slot clean.
- Not covered: wear, creep, impact, temperature, fast pulls, line strength. Heat above 80 °C weakens the magnet for good.

## Rebuild and check

```sh
PY=/Users/molin/AmazingHand/.venv/bin/python
$PY release.py                       # stl/, step/, release.json
$PY force.py                         # force.json, setting.png
$PY -m pytest -q test_release.py     # 31 checks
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
