# Firm palm backing for the bottle grip

**A thin PETG saddle with a 2 mm EVA face, in place of the 18 mm foam stack.** The bottle now pushes on the frame, almost all of it on the ring knuckle base, and not on the cords. It has the shape of the fitted palm, so a thin exam glove can lie on it. It is an internal support, not an outer shell, and it comes out without tools.

**Status:** CAD, motion checks and a slicer run. Nothing printed, cut, worn or loaded.

![sections, palm view and core](preview.png)

Green: PETG core, 12.1 g sliced. Yellow: EVA face, about 2 g. Blue: 65 mm bottle at the pose in [`target.json`](../target.json).

## What was measured

103 poses: all four motion routes, plus rest, straight and clear into the bottle grip. The lines include the four real [assist](../../assist) routes.

| | Result | Pass at |
|---|---|---|
| Nearest moving part | 1.65 mm (little finger in a full fist) | 1.2 |
| Nearest of the 14 lines, cord surface to PETG | 1.55 mm (middle bend line); assists 1.57 mm or more | 1.5 |
| Fixed frame | 0.09 mm at the fork, 0.15 mm at the seats, by design | no overlap |
| Glove to backing across the palm, median | 0.3 mm (bare frame 10.4 mm) | |
| Bottle to EVA at the target pose | 0.85 mm, first touch at (28.1, 78.6, -16.4) | 1.0 |
| Sliding straight in, hand still | clears lines and fingers; only the fork snaps | |

**Stiffness estimate, 6 N on the EVA:** the core gives 0.07 mm under the bottle, 0.16 mm in mid palm and 0.29 mm at the hypothenar edge. This is a coarse model with an assumed PETG stiffness. It ignores EVA squash, creep and frame flex.

## Know before integrating

- **The exact target point (32, 81, -16.7) has no pad behind it.** That spot is over the little finger's knuckle, which sweeps through there in a fist. The pad stops 4.6 mm away. The bottle must settle about 0.9 mm deeper than the target pose before the pad carries load. Solve the grip again with these surfaces before trusting the 3 to 6 N split.
- **It replaces the old [liner](../../liner/README.md) palm pad.** Leave out `pads.stl`. The optional back sheet still fits in principle, but was not checked with the thread tie.
- **The core is thinned under the index and little assist lines**, to 1.0 and 0.8 mm, and is open under the index eyelet, where only EVA covers it. Those two corners are the weakest part of the plate and too thin for the stiffness model to resolve. Do not count on them for grip load until a print has been pressed there.
- **The thumb corner is left empty** for the thumb brace. Up to 10 mm of hollow remains under the glove there.
- The front of the core overhangs its seats by about 6 mm. The bottle tips it, so the **thread tie matters**: without it the fork alone holds about 1.7 N per 6 N of bottle load, and the wrist end lifts about 0.5 mm. The fork's real grip is not known.

## Make it

1. **Print** [palm_core.3mf](palm_core.3mf) in PETG, standing on its wrist edge. 1 h 50 min, 12.1 g plus 2.2 g of support, 8 mm brim. It is tall on a narrow foot, so watch the first layers. Clear the support from the fork slot.
2. **Cut** the face from 2 mm firm white EVA (38 to 50 Shore C) with [the 1:1 sheet](pattern/palm_face_letter.pdf) or [DXF](pattern/palm_face.dxf). Both bars must read 100 mm. It is one flat piece and stretches at most 3 % to fit.
3. **Stick** it on with thin double-sided tape, holes lined up. Round the outer edge of the EVA to about 1 mm.
4. **Fit:** lines slack, push straight in from the palm. The fork snaps over the round tie between the middle and ring knuckles. If it needs force, stop and sand the seats. Never pull it down with a cord.
5. **Tie** one loop of thread through both holes and around the middle rail, knot on the palm side. Snip it to remove the pad.

**First test, by hand and unpowered:** chalk all 14 lines, make 20 slow fists and spreads, and look for marks on the core. Then press the palm with 600 g on a scale and pull each line. It should feel the same as unloaded.

## Use the clearance check

```sh
export HAND_CACHE=/path/to/built/cad/personal/out
python check.py                                    # writes report.json
python check.py --changes ../knuckles/changes.json # repeat for each package, prints only
python check.py --lines my_routes.json             # {"index_assist": [[x, y, z], ...]} in rest mm
```

From Python, `check.clearance(points, parts, poses, extra_lines)` takes any point cloud fixed to the palm. If `hardware/assist` is in the checkout or on `PYTHONPATH`, its exact routes are used. Otherwise a copy of its fixed points in `params.json` is used.

**Checked together** with the packages on main at 1504e70 (assist, knuckles, contact pads, glove, distal) and a draft of the thumb seat: all clear. Closest new fixed parts are the assist eyelets, 0.40 mm from the core. The thumb seat was unfinished, so run it again. That check ignores material others remove, which can only make real gaps larger.

[`changes.json`](changes.json) lists `palm_core` and `palm_face` (soft), both on bone 0, in assembled rest mm. `stl/palm_core_print.stl` is the same core turned for printing. Do not integrate that one.

## Rebuild

`params.json` holds every size. `fit.py` fits the contour and outline (needs the cache), `build.py` makes the STEP, STL and patterns (`--palm` takes a changed palm), then `check.py`, `fea.py`, `slice.py`, `render.py` and `pytest test_pad.py`. If the knuckle undersides change, `build.py` finds the new seat heights or stops.
