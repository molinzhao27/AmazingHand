# Two-tendon desk equalizer

> The [installed release check](../release_check/README.md) supersedes the original load and link targets below. The provisional hand-end limits are **5 N assist, 8 N main and 5 N at any fingertip**. Start at or below 2.1 N at a long drum with the motors disconnected. The high-force examples below exceed the assist limit. Use only isolated component tests for destructive work. The installed hand stays unpowered.

One MG996R pulls two tendons in each long finger: 60 % to the knuckle assist, 40 % to the main bend. Four units, one mirrored for the index.

**Unpowered. Checked in CAD, by calculation and in the slicer. Nothing has been printed, loaded or measured.** The break links are a trial part, not a safety device, and earn no credit in any safety argument. The [original limits](../../START.md) still apply: with a finger attached, stop at 8 N on a line or 5 N at the fingertip.

![Straight finger above, fist below](preview.png)

## How it works

A small tray slides away from the hand, carrying two stepped pulleys.

- **Input pulley:** the drum line pulls a small groove, a fixed line holds a large one. The tray gets 1.5 times the drum pull.
- **Output pulley:** the assist sits on a 7.6 mm groove, the main tendon on 11.4 mm. The pulley turns until the two balance, so the split stays 60/40 however far apart the tendons move. Nothing tilts into a stop.

| Tray pull / drum pull | Drum pull at 7 + 4.7 N | Drum line for the worst fist, 33.8 mm available | |
|---|---:|---:|---|
| 1.0, plain bar | 11.9 N | 20 mm | drum line already at the 12 N cap |
| **1.5, used here** | **8.1 N** | **31 mm** | fits both |
| 2.0, plain moving pulley | 6.1 N | 41 mm | runs out of drum |

## Numbers

| | |
|---|---|
| Size | 34 wide x 154.5 long x 18.8 mm high, plus screw heads |
| Space | Fits the 36 mm lanes with 2 mm between bodies. Uses 154.5 of the 180 mm straight run |
| Drum line needed | 1.5 x (0.6 x assist + 0.4 x main), stretch included in [travel.csv](travel.csv) |
| Bottle, 7 + 4.7 N | 16 mm of drum line |
| Fist at full grip load, middle finger | 31 mm, 2.9 mm left on the 14 mm drum |
| Tray travel | 21.5 mm working, 1.5 mm spare at the front, 1 mm at the rear |
| Parts touching in motion | None. Sliding gap 0.4 mm each side, lines at least 0.3 mm from plastic |
| Parting or slackening one tendon | The pulley spins and the other unloads as well |

Every coordinate for the rack is in [interface.json](interface.json).

![Line pulls through closing, with one side stopped early, and with a seized pulley](motion.png)

The plot comes from a [separate spring model](simulate.py) without friction. It agrees with the force balance.

## Break links

![Lead link and the alternate loop link](links.png)

Each tendon ends in its own link just before the sheath, downstream of all moving parts. If a pulley seizes, a release in the drum line alone would let 18 N reach one tendon. So the links replace that release. There is no room for both.

| | Assist | Main |
|---|---:|---:|
| Aim for | 10.4 N | 8.5 N |
| Lowest allowed, 1.25 x working pull, as drawn | 9.4 N | 6.2 N |
| Same for the worst printed unit | 10.2 N | 6.8 N |
| Highest allowed | 12 N or half the weakest part | same |

**The assist band is narrow: +-12 % as drawn, +-8 % for the worst unit.** A drum-line release would have had +-8 % and +-2 to 6 %.

- **Experimental 0.7 mm cross pin.** [ISO 9177-3:2022, Table 1](https://cdn.standards.iteh.ai/samples/83354/a1747c45d99343469037bc634cd9d2a4/ISO-9177-3-2022.pdf#page=8) gives a minimum bending strength of 160 MPa for 0.7 mm HB polymer leads in a specified test. That is a lower bound for a compliant lead in that test. There is no upper limit here and no prediction of break load in this short, printed clevis. A different lot, harder grade, load direction or bearing fit could make this ineffective. Keep it enclosed. Use only on an isolated, hand-loaded fixture until the particular assembly has been tested. Neither option is a reliable safety cutoff.
- **Tuning:** a wider tongue breaks later. Eleven widths, 1.0 to 3.0 mm, are marked by 0 to 10 side notches. One step is about 8 %. At 160 MPa start with 2.4 mm for the assist and 1.8 mm for the main. At 220 MPa, 1.6 and 1.0 mm. Leads above about 260 MPa do not fit the assist band at any width.
- **Alternate: a tied loop** of light fishing line over two pegs, in the same lane with the same knots. Use it if the lead fails the lot test. It leaves no shards, but it stretches 1 to 2 mm and tires when held near its limit. Replace it every session until cycling tests say otherwise.
- **Fragments:** one turn of clear tape round the drive half keeps the pieces in the clevis. The lanes have floors below the line and lid fingers over both end slots. Treat the 1 mm sheath bore as a possible path for fragments. Inspect and clear the ports after each break outdoors or over a collection tray. Graphite dust conducts, so keep the lid on, empty the lanes over paper and keep electronics away. Wear eye protection for break tests.

## Print and buy

[Parts list](bom.csv) · [Slicer results](slicing.json) · about 370 g PETG with the bracket, 0.16 mm, 4 walls, 40 %, no supports. The slicer again warns that the bed is warmer than the filament preset likes.

1. First: [links.3mf](plates/links.3mf) (43 min) and [moving_standard.3mf](plates/moving_standard.3mf) (58 min).
2. Then one [body_standard.3mf](plates/body_standard.3mf) (2 h 30 min) and the [bracket](plates/bench_bracket.3mf). Go on to four only if one unit passes.
3. The index uses the two `mirrored` plates.

## Assemble one unit

![Order of assembly](exploded.png)

1. Clean the pulley bores until each spins freely on its dowel. A trace of silicone grease is fine. Press the dowels into the tray.
2. Tie knots under 3 mm. On each pulley the small-groove line goes up through its round hole to a pocket. The large-groove line drops into its open slot.
3. Wind the lines before fitting: main 160 degrees, assist 215, drum line 160, fixed line 75. Seen from above, the assist and fixed lines run anticlockwise from their exits, the others clockwise. The index unit is the reverse.
4. Lower the pulleys into the tray, small groove down. One dot is the input pulley, nearest the drum. Fit the cap.
5. Knot the rubber strand into the front of the tray and lay it under the tray to the rear hole. Knot it outside so it pulls 0.4 to 0.6 N with the tray forward.
6. Tie the two pulley tails and the two hand tendons into the link halves. With the finger straight each link should sit 3 mm from the front of its lane.
7. Pass the fixed line out at the rear, round the M3x8 and under its washer. This screw trims the home position: 3 mm of fixed line moves the tray 1 mm. Knot the tail behind it.
8. The mark in the lid window should read 0. Seat the sheaths 8 mm deep and fit the lid.

## Bench test, no hand and no motor

![Unit hanging on the bracket](bench.png)

The unit hangs with its tendons down, so the bottles are the exact loads. Clamp the bracket, put a soft pad under the bottles and keep feet clear. Pull the drum line up with a luggage scale. Write everything on the unit's [setup card](setup_cards.pdf).

1. **Free motion.** Slide the tray by hand and spin both pulleys. Any stickiness stops the test. Repeat this check before every session.
2. **Break the lot first, off the unit.** Hang a drive half from a hook and add water below the other half until it snaps. Ten breaks for each chosen tongue.
3. **Balance.** Hang 714 g on the assist and 479 g on the main tendon. Lift slowly. Expect about 830 g going up and 790 g coming down. Both bottles should stay level with each other or drift slowly. No more than 60 g extra on the main or 90 g on the assist should make that side sink.
4. **Travel.** 30 mm of drum line should move the tray 20 mm.
5. **Mismatch.** Tie the assist bottle down lightly and lift by 15 mm of drum line: the main bottle rises 25 mm. Swap: the assist bottle rises about 17 mm. The scale reading should not change.
6. **One side slack.** Rest one bottle on a stool. The other should come down until the slack is gone, with no line leaving its groove.
7. **Proof.** Hold each fitted link at its floor for 10 s, about 960 g on the assist and 640 g on the main.
8. **Seized pulley.** On a spare set, tape the output pulley still and pull until the links part. Record both. This is the case the links are there for.
9. **Cycle** 200 slow strokes, then repeat steps 1, 3 and 4.

Copy [setup_template.csv](setup_template.csv), fill it in and run `python card.py check my.csv`. Serial numbers are EQ-1-INDEX to EQ-4-LITTLE.

## Open issues

- **Empty fist.** The split also applies in free air. With the assist held to 8.3 N, the main tendon gets at most **5.5 N**. The old single-tendon study needed 5.7 to 7.0 N there. Softer return elastics or a fresh hand-side calculation must close this gap.
- **Lead strength and scatter are unmeasured.** The upper rule needs a standard deviation of about 0.5 N or less at 10.4 N.
- When an assist link breaks at 12 N the drum line carries 13.8 N. That is over 12 N on the desk side only, and the drum mount must take it.
- After one link breaks its drive half can reach the end of its lane and load the other tendon again, up to that tendon's own link. The servo cannot sense any of this.
- 7 + 4.7 N are desk pulls. With high friction, the little finger would need 8.2 N on the assist to deliver 7 N at the wrist. That leaves no margin at a 10.4 N link.
- With high friction, the middle finger's fist at full grip load uses the whole drum with nothing left.
- Not modelled: creep, wear, line settling, fast pulls, print shrinkage beyond 0.15 mm on groove radius, and lifting of the tray if a line runs at an angle.
- Fourteen sheaths stay 1.05 mm apart in the 300 mm fan. That fan has not been built.

## Rebuild and check

```sh
PY=/Users/molin/AmazingHand/.venv/bin/python     # run in this folder
$PY equalizer.py     # stl/, step/, interface.json
$PY check.py         # clearances, tolerances, travel.csv, report.json, two processes
$PY simulate.py      # simulation.csv, motion.png
$PY card.py          # setup cards
$PY slice.py         # plates/, slicing.json, needs Anycubic Slicer Next. Name one plate to do only that
$PY render.py        # pictures
$PY -m pytest -q test_equalizer.py
```
