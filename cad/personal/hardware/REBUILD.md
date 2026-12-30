# Check or rebuild the hand

**[Current 199 mm right hand · 14 cords and ten motions](grip/README.md)** · [First print card](grip/first_card/first_print.pdf) · [Parts and US prices](grip/order/README.md) · [Print sequence](grip/delivery/README.md)

Start with the unpowered finger trial. The white glove fits over the open frame and foam pads. The [powered bottle grip](grip/study/README.md) is still experimental. Keep the earlier parts and wiring below separate.

## Earlier ten-line design

[First physical test](START.md) · [Hand overview](README.md) · [One continuous line](lane/README.md)

The supplied 3MF projects, STEP assemblies and PDFs can be opened without these steps. Scripts run locally. They do not provision a printer or drive a motor.

## Check the supplied parts

From the repository or extracted full package root, use CPython 3.12 and the pinned [requirements](../requirements.txt). On macOS or Linux with `uv` installed, for example

```sh
uv venv --python 3.12 .venv
uv pip install --python .venv/bin/python -r cad/personal/requirements.txt
source .venv/bin/activate
cd cad/personal
python -m hardware.verify
python -m hardware.verify --cad --tests
python hardware/build_guide/check.py
python -m hardware.pose_gauge.test_gauge
python hardware/electrical/electrical.py --check
```

The quick check compares hashes, pose and collision reports, DXF, drill and cut lists, and the contents of 47 slicer projects. `--cad` reopens the right-hand STEP and matches every print object to its source, regenerating test coupons in a scratch directory. `--tests` runs the separate pytest suites with bounded timeouts. Some earlier tools use same-named modules so the runner uses fresh interpreters. No test here can establish that the hardware works under load.

## After a geometry change

Use a working copy. Builders overwrite their own reports and CAD. Retain the current [profile](../profile.json), baseline skin in `models/rest.stl` and the approved hand dimensions unless deliberately refitting. The source photos are unnecessary. Run these commands from `cad/personal` in the environment above. Use a fresh `out` directory for a geometry change. The archived STLs and STEP assemblies do not depend on the cache.

```sh
python surface.py --variant slim
python -m hardware.build
python -m hardware.check --steps 24
python -m hardware.cover
python -m hardware.access.audit
python -m hardware.wear.travel
python -m hardware.trials.trials
(cd hardware/bench && python bench.py && python check_bench.py)
(cd hardware/stiffness && python screen.py)
```

- Follow [wear](wear/README.md), [rail](rail_test/README.md), [returns](return_tuning/README.md), [spring cartridge](synchronizer/README.md), [liner](liner/README.md) and [wrist](bench/README.md) instructions when those parts change. The coupons and press tools must follow any change to a bore.
- The [rack](desk/README.md), [release](release/README.md), [spread modules](splay/README.md), [manual bar](relief/README.md) and [stand](bench/README.md) supply inputs to the bench. Rebuild any changed modules before making the board. `python -m hardware.layout.board` writes the DXFs, hole list, guide STLs and measured cable centrelines. `python -m hardware.lane.riser` writes both trial placements. `python -m hardware.lane.preview` renders the test fixture.
- Use [MuJoCo and the loaded replay](dynamics/README.md#reproduce) after changes to the hand, route or returns. Regenerate the [spring and return trials](elastic/README.md) when their inputs change. The matched estimates in [balanced](elastic/balanced/README.md) use assumed material properties. The full closing sequence must be checked again for any new return setting.

## Re-slice

The slicer scripts expect Anycubic Slicer Next for macOS in `/Applications` with its stock Kobra X 0.4 mm profiles. They slice into temporary folders, remove G-code and retain project files. Run them on a Mac with the app installed. Compare actual temperatures, layer orientation, support locations, bed type and filament before printing.

```sh
python -m hardware.printing.kobra
python -m hardware.trials.check --slice
python -m hardware.passage.check
python -m hardware.passage.draw
python -m hardware.layout.printing
python -m hardware.lane.printing
python hardware/desk/slice_plates.py
python hardware/rail_test/slice.py
python hardware/relief/check_slicing.py
```

These are the PETG projects. Regenerate optional TPU projects per [return documentation](elastic/README.md) and [matched trial](elastic/balanced/README.md). The passage checker reslices the actual hand projects, reconstructs deposited plastic and tests the channels. It cannot detect a physical print defect.

## Assemble reports and viewer

Regenerate the budget after motion and routing data, the drum and desk checks after the budget, and the documents after the parts.

```sh
python -m hardware.layout.budget
(cd hardware/drum_test && python check.py)
python -m hardware.desk_fit.fit
python -m hardware.lane.readings
python -m hardware.pose_gauge.gauge
python -m hardware.pose_gauge.test_gauge
python hardware/build_guide/guide.py
python hardware/build_guide/check.py
python -m hardware.viewer.knit
python -m hardware.viewer.pack
python -m hardware.viewer.validate
```

To install the static hand page into an **existing** Deskworld build, set `WEB` to its web directory. It must contain the existing `look.js` and the Three.js vendor files and license. The full archive includes a portable page for viewing without this step.

```sh
python -m hardware.viewer.pack --reuse --web "$WEB"
node hardware/viewer/test-motion.mjs "$WEB"
python hardware/viewer/portable.py --web "$WEB"
```

From a Git checkout with current files staged or committed, `python -m hardware.verify --package` checks geometry and makes `out/Index-first.zip`, `out/Hand-10.zip` and checksums. It uses an allowlist, excludes personal reference material and includes the current portable viewer. An exported package carries the source for inspection. Repacking requires the repository and the portable build. Files are millimetres except glTF/GLB models, which use metres.
