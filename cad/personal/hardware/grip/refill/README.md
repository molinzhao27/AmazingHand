# More break-link tongues, only in the widths you need

Closes items 5 and 6 of the [print list check](../reconcile/README.md): the sample plates make one tongue of each width, but four fingers need four equal assist and four equal main tongues.

**Sliced only. Nothing has been printed, loaded or broken. Not a strength claim and not a safety device.** The shapes are the existing STLs of [equalizer](../equalizer/README.md) and [spread_tune](../spread_tune/README.md).

| Plate | Holds | PETG | Time |
|---|---|---:|---:|
| [splitter_tongues](plates/splitter_tongues.3mf) | 4 × 1.6 mm assist, 4 × 1.0 mm main | 2.3 g | 16 min |
| [spread_tongues](plates/spread_tongues.3mf), optional, elastic lanes only | index 3.80, middle 3.45, ring 3.10, little 3.10 mm | 4.0 g | 21 min |

Kobra X, 0.4 mm nozzle, PETG, 0.16 mm layers, 4 walls, 40 %, 3 mm brim, no supports. The usual bed temperature warning appears.

## Before you print these

- **The saved widths are a guess.** They suit a 220 MPa lead, the middle guess in the CAD. Nobody has measured it. Break your own lead first with the one-of-each [links](../equalizer/plates/links.3mf) and [break test](../spread_tune/plates/break_test_set.3mf) plates.
- **Splitter tongues are for the bench, with no finger attached.** Both aim for 8.5–10.4 N. The caps with a finger attached are 5 N on the assist and 8 N on the main. For those, see the [copper links](../weak_link/README.md), which use other printed halves.
- **The index spread lane still has too little room** for a break link, whatever its tongue.
- The drive halves are not here. The links plate makes the eight that are needed, with no spare.

## Choose widths and print

```sh
PY=/Users/molin/AmazingHand/.venv/bin/python     # run in this folder
$PY refill.py pick --tongue 1.8 --grams 1010 985 1030      # example readings. Prints the make commands to use
$PY refill.py make --assist 2.0 --main 1.4                 # slices that plate, a few seconds
$PY refill.py make --spread 4.15 4.15 3.8 3.8              # index, middle, ring, little
$PY refill.py check                                        # exit 1 if a saved plate is short for four fingers
```

1. Grams are everything hanging on the link when it breaks, including its lower half.
2. `pick` says when no width fits the lot, or when your breaks scatter too much. It only sorts widths. Ten breaks with the chosen width and the [setup card](../equalizer/README.md) decide.
3. For more copies add `--copies 8`. `--copies 3` is enough if you also fit the sample of that width, but `check` will call it short because it ignores sample plates.
4. Mark the bags. Splitter tongues have one side notch per 0.2 mm above 1.0, spread tongues one per 0.35 mm.

`make` replaces the plate of the same name and updates [choice.json](choice.json), which you can also edit by hand before a plain `make`. It needs Anycubic Slicer Next, runs with the network blocked, and stops any slicer call after 240 s. After a change, `projects.csv` needs its hash updated.

## Checked

Every tongue in the saved 3MF is measured, so a wrong width under a right name is caught. Tests also plant wrong widths, missing copies and bad choices. From `cad/personal`: `python -m pytest -q hardware/grip/refill`.
