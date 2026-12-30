# Pose card and pull record for the index trial

A paper card that stands on the real [trial foot](../trials/README.md) behind the finger, a line scale for the desk edge, and a
data sheet. It checks the resting curve, straight and full curl, and measures how much line the finger needs.
**Checked in CAD only. Nothing has been printed or pulled.**

[Print pose_gauge.pdf](pose_gauge.pdf) on Letter paper at 100 %. [pose_card.svg](pose_card.svg) is the same card for laying over a photo.

![The three pages](preview.png)

## Use

1. **Check the scale.** Both bars must measure 100 mm. Glue the card to board, 2 mm at most, and fold the bare tab back.
2. **Place it.** Tab under the little-finger-side clamp, long edge flush with the end of the foot, V on the end of the foot's groove.
3. **Aim.** Phone 1 m away along the desk edge, on the thumb side, lens 37 mm above the desk top. The knuckle pin must sit where the two long black
   lines would cross. That one alignment removes the parallax.
4. **Pull** with a spring scale: up to REST, on to full curl, back to REST, release. Five cycles bare, then five with the glove.
5. **Judge** with the last table on page 3.

Do not pull beyond 8 N on the line or push beyond 5 N at the fingertip. For numbers instead of a visual match:

```sh
python -m hardware.pose_gauge.reduce pulls my_pulls.csv    # copy pulls_template.csv
python -m hardware.pose_gauge.reduce photo my_photo.csv    # copy photo_template.csv, pixel positions from any image viewer
```

## Good to know

- **The outlines are drawn as seen from 1 m**, with an even 2 mm gap. The finger stands about 20 mm in front of the card, so a plain 1:1 outline
  would be 2 mm out at a straight fingertip. The finger stays inside its outline from 0.7 m to any distance.
- **Knuckle angles on the sheet are from straight up.** `postures.json` counts them from the tilted seat, 10° more.
- **Photo accuracy:** 0.4° at most from the method. Picking points to 0.3 mm adds about 1° at the knuckle, 3° at the middle joint and 4° at the tip.
- **Weight matters.** The bare links act like 0.3 N on the line at rest with the finger up and 0.7 N palm down, against 2 N planned.
  That is a knuckle-only estimate, and the glove adds more. Step 6 on page 2 tests it.
- **The pass limits are judgement calls** for a first hand test. They are all in [limits.py](limits.py).
- The measured line is what the finger needs at the foot. Sheath, desk line and motor slack are extra.

## Rebuild

After rebuilding the hand and running `python -m hardware.wear.travel`, from `cad/personal` with the project's Python (about 15 s each):

```sh
python -m hardware.pose_gauge.gauge         # PDF, SVG, gauge.json, preview.png
python -m hardware.pose_gauge.test_gauge    # all checks, report.json
```

The angles come from `assembly/postures.json`. The geometric strokes come from `wear/travel.json` and include the curved rims. If `hand_10.step` changes, regenerate the trial foot with `python -m hardware.trials.trials` first.
