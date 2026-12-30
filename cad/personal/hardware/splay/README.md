# Spread-line tension module

The long 1.25 m sheath used for the sensitivity study below differs from the installed [short test rig](../layout/README.md). Use its [cut lengths and stroke table](../layout/lines.csv) for the bench. The four modules have the same geometry.

One spring module per long finger, on the desk between the servo and the hand. The servo pulls a little too far on
purpose, the finger lands on its own stop, and the spring takes up the rest. Four identical modules.
**Checked in CAD, by calculation and in the slicer. Nothing has been printed, loaded or cycled.**

![Module at working tension](preview.png)
![Section at rest and pulled](section.png)

## What to know first

1. **The sheath uses most of the travel, not the finger.** By calculation 1.25 m of bare 2 x 1 mm PTFE shortens about 0.9 mm
   per newton, line stretch included. That is 7 to 8 mm in use, against a 0.5 to 1.6 mm finger stroke.
2. **Your spare 10 mm covers all four fingers with the hand level.** Index falls 0.6 N short when the hand is on edge and has to lift the
   finger. Keep its sheath bends to about 90 deg in total and it has 0.7 N to spare.
3. **Put the modules on the rack's own board and run the line bare from drum to module.** A 200 mm sheath there costs about 1.3 mm.
4. **Use a separate overload release.** The static spring model reaches 15.6 N at its stop, up to 17.8 N
   with tolerances. It cannot account for jams, failed parts or dynamic loads. The input also needs protection.

## How it works

- **Below 7.1 N the module is rigid.** The spring is held compressed, so no travel is wasted while the finger moves.
- **Above 7.1 N the gap opens** and pull rises by only 0.37 N per mm of gap (0.27 N per mm of line with the sheath).
- **Scale:** the wheel's spring-side face against the marks reads newtons. *It counts only while the gap is open. Closed means anything from 0 to 7.1 N.*
- **End stop:** the drawbar meets the housing's rear wall 1.1 mm before the spring could go solid, even with the finger line jammed.
- **Service plug:** isolate power, slacken the line and follow the [removal steps](ASSEMBLY.md).

## Force, deflection and travel

Spring: 0.368 N/mm, 50.8 mm free, 7.06 mm solid.

| | spring squeezed, mm | force, N |
|---|---|---|
| gap closed, wheel screwed home | 19.3 | 7.1 (5.9 to 8.4 with tolerances) |
| pull reached with stroke + 10 mm | 21.0 | 7.7 |
| full setting, middle, ring, little | 23.1 | 8.5 |
| full setting, index | 25.8 | 9.5 |
| drawbar on the rear wall | 42.3 | 15.6 (13.5 to 17.8) |

Drum radius 3.25 mm, 180 deg of sheath bend, bare line from drum to module for the "within 10 mm" rows, 200 mm of sheath for the full setting:

| | index | middle | ring | little |
|---|---|---|---|---|
| finger stroke, stop to stop, mm | 1.65 | 0.68 | 0.50 | 1.52 |
| pull at the module to hold the stop, level / on edge, N | 6.8 / 8.3 | 5.0 / 6.8 | 4.7 / 6.2 | 6.6 / 7.4 |
| **within 10 mm:** line motion, mm / drum, deg | 11.5 / 203 | 10.5 / 186 | 10.4 / 183 | 11.4 / 201 |
| spring gap, mm | 1.7 | 1.7 | 1.7 | 1.7 |
| N to spare, level / on edge | 0.9 / **-0.6** | 2.7 / 0.9 | 3.0 / 1.5 | 1.2 / 0.4 |
| **full setting:** reading, N | 9.5 | 8.5 | 8.5 | 8.5 |
| line motion, mm / drum, deg | 19.6 / **345** | 14.8 / 262 | 14.7 / 259 | 15.7 / 277 |
| line error it accepts, mm | -4.4 / +3.8 | -5.6 / +8.5 | -6.2 / +8.7 | -4.3 / +7.7 |

- "10 mm" is read as total drum travel = finger stroke + 10 mm, including 1.5 mm of slack at rest.
- Where index's 11.5 mm goes: 1.5 slack, 1.6 finger, 6.7 sheath and line, 1.7 spring.
- Expected line errors add up to 2.8 mm: SET marks 1.0, sheath 5 C warmer 0.9, knots 0.5, arm moving the sheath by 90 deg 0.4, servo 0.06.
- Index's full setting is almost a whole drum turn. Check that the rack's drum allows it before relying on it.
- 1 mm of line is 18 deg of drum, so servo accuracy does not matter here.
- To come back, the line may still hold 1.1 to 1.6 N at the finger. Slack at rest covers that.

**What breaks the setting.** Reading needed on index, on edge: sheath friction 0.21 needs 11.0 N, 360 deg of bend 12.1 N, a stiff return
cord (3 N at only 20 % stretch) 11.6 N, a soft one (100 % stretch) 7.5 N. Fix the cause: do not go past 10 N.

## Assumed, to be measured

Return cord 2.75 N at rest and stretched 50 %, which makes it rise to 4.3 N at index full spread. Friction 0.12, PTFE 600 MPa, line 8000 N per unit strain,
sheath 1250 mm. Put readings in `bench.json` and run `settings.py`; `ASSEMBLY.md` says how to take them.

## Parts

Per module: five PETG prints, 25 g and 1 h 20 min, no supports; one spring; M2 and M3 screws (`hardware.json`). The spring candidate is [Lee LC 026E 14 M](https://www.leespring.com/product/compression-spring-lc026e14m-music-wire), one for a first test. Check your assortment for M2x16. Size: 117 x 22 x 27 mm, line 10.6 mm above the board, fits the 28 mm lanes.

## Limits

- **No strength claims.** Clamp grip, printed parts, knots and sheath ends are untested. At 10 N the PTFE wall carries 4 MPa and will creep, so re-read the scale after a day.
- **Do not rely on a servo setting to limit tension.** At 3.25 mm an STS3215-C001 pulls about 120 N at rated and 500 N at stall. Past the end stop all of that goes into the
  servo line, its clamp and the rear wall.
- Never seat or lift the plug while the servo moves.
- The rod guides the spring, which is long enough to bow. Rubbing there will make readings differ slightly between pulling and releasing.
- Not modelled: speed, wear, glove stiffness, friction inside the module.

## Rebuild

```sh
PY=python
$PY module.py          # stl/, step/, module.json
$PY settings.py        # settings.json, settings.csv
$PY check.py           # 43 checks, report.json
$PY check_slicing.py   # Kobra X, PETG, slicing.json
$PY render.py          # the two pictures
```

Sources: spring data from the product page above and the [Lee catalogue](https://www.leespring.com/sites/default/files/2023-03/lee-spring-catalog-us.pdf);
PTFE stiffness and expansion from [Smiths Metal](https://www.smithmetal.com/pdf/plastics/ptfe.pdf); friction and servo figures from `../selection/DECISION.md`; finger geometry from `../knuckles`.
