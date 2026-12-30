# Personal right hand

**[Current 199 mm right hand · 14 cords and ten motions](hardware/grip/README.md)** · [First print card](hardware/grip/first_card/first_print.pdf) · [Parts and US prices](hardware/grip/order/README.md) · [Print sequence](hardware/grip/delivery/README.md)

Start with the unpowered finger trial. The white glove fits over the open frame and foam pads. The [powered bottle grip](hardware/grip/study/README.md) is still experimental. Keep the earlier parts and wiring below separate.

## Earlier ten-line design

**[Current hardware · ten independent pulls](hardware/README.md)** · [Amazon shopping list](shopping/README.md) · [Interactive checklist](shopping/index.html) · [First print](hardware/START.md) · [Guide](hardware/build_guide/hand_assembly.pdf) · [3D bench](hardware/layout/ten_line_bench.glb)

[Lower-cost electronics and desk drive study](shopping/budget/README.md) · [Adjust the parts budget](shopping/budget/index.html)

The current right hand has four spreading knuckles, a swinging thumb, rounded line guides, an open palm frame and a separate desk stand. The design below documents the earlier five-pull assembly and the photo target. Use the new plates, line lengths and fit tests together.

## Photo target and earlier prototype

The fitted hand measures **199 mm from wrist crease to middle fingertip**. The target palm is about 92 mm across the knuckles and 33 mm deep. The open outline spans 156 mm including the thumb. These dimensions come from six iPhone views and the selected scale. Allow several millimetres of uncertainty, especially through the palm and around the thumb.

| White stretch knit | Natural curve | Smooth white film |
|---|---|---|
| [![Three quarter view](renders/knit_hero.png)](renders/knit_hero.png) | [![Thumb side](renders/knit_side.png)](renders/knit_side.png) | [![Smooth comparison](renders/film_side.png)](renders/film_side.png) |

The render shows the **intended shape of the glove**. Fabric will follow the supports underneath. Print the [two-page outline](../../output/pdf/right_hand_fit.pdf) at actual size, check both 100 mm scales and compare the open hand and resting profile.

## First hardware test

1. Start with [the index and pin coupon](digits/bench/) in PETG. The [Kobra X project generator](printing/README.md) arranges all five pieces on one plate. Use the coupon to check both the grip and free-running holes. Start with the coupon alone if the printer's hole compensation is unknown.
2. For a bare bench index, gather three **smooth Ø2 × 12 mm pins**, three M2 × 4 elastic clamp set screws, 0.5 mm braided line, a tip stop no wider than 3.2 mm and a length of return elastic. Trial 1 mm cord for clearance and measure its pull. A screw thread rubbing in a hinge will wear the bore.
3. Follow the [digit assembly notes](digits/README.md). Check the [life-size bench card](../../output/pdf/index_bench.pdf) with the tab level. A loose flexor lets the elastic straighten the finger. The curved pose needs tension on both sides. The tab and installed palm differ by 10° at the first hinge.
4. Repeat with a plain white knit sleeve and the [girth strip](glove/fit/strips.svg). The [pattern](glove/out/glove_letter.pdf) includes test index sleeves on pages 2–3. It was cut for the full outer shape. Check [excess cloth](glove/fit/README.md) before making a whole glove. Keep the fingertip contact faces free of caps. Check bare and covered return, bunching and grip separately.

## Shape and measured reference

[profile.json](profile.json) keeps the photographed proportions and the selected slim version separate. Finger widths are scaled by 0.95 and thumb widths by 0.97. The thumb has a local waist, the back of the palm rises gradually to the knuckles, and the fingertips have a flatter nail side and an upturned pad. The ring is shortened by 3 mm across the three segments with its knuckle fixed. In the open projection the index and ring tips are 186.4 and 186.1 mm above the wrist edge.

- [Open measurements](fit/open/README.md), [side profiles](fit/rest/README.md) and [reprojection results](fit/projection.json) explain what was estimated and which joints were obscured. No photographs are needed to build the hand.
- Inspect [rest](models/rest.glb), [spread](models/spread.glb), [curl](models/curl.glb) or the [open frame](models/mechanism.glb). The outer STL files in `models/` are solid forms for comparing shape. Use the individual parts below for printing.
- The [palm view](renders/knit_palm.png) and [fingertips](renders/knit_closeup.png) show one white yarn. No rigid palm shell or TPU fingertip caps are specified.

## Five-line reference mechanism

This first prototype fixes the spread and thumb base. The 14 hinges are grouped into five independently pulled digits. Its curl is a loose grasp with the thumb inside. [MuJoCo](simulation/README.md) has five controls. The original [Deskworld page](viewer/view.html) shows them together, plus open and relaxed shape studies. The desktop mount is on the right. The page reads a single snapshot and sends no commands.

| Under the glove | On the desk |
|---|---|
| ![Thumb and finger mechanisms mounted on the right](renders/talon_open.png) | ![Covered hand on the arm](renders/talon_right.png) |

- [STEP assembly](assembly/right_hand.step), [20 print parts](assembly/stl/), [two wrist components](wrist/stl/), [hardware and cable travel](assembly/hardware.json) and [slice report](printing/report.json). CAD and STL use mm, GLB uses metres.
- Fit the pins and elastic clamps on the bench. Route each flexor through its socket and heel port, then seat and align each tab before tightening. Check tab movement before fitting the glove. The M2 socket bolts have six 16 mm shanks and four 18 mm shanks, with plain 1.6 mm nuts. Only 0.2 mm of thread projects beyond the nominal nut. Check the actual head dimensions. Insert thumb bolt 0 from the back and the remaining nine from the palm side.
- Fit [wrist B](wrist/README.md) to the heel before sliding it onto A. Protect the glove from all projecting hardware and keep the exposed lines separate from loose fabric. A power-off release can close a back gap down to about 0.1 mm. Check the entire range by hand before attaching a drive.
- [CAD checks](assembly/check.json) sample 11 common poses and 4,410 independent combinations of two moving digits. These measure nominal interference, without a deformed glove or printed tolerances. The wrist plate is outside the glove and the first 0.2 mm of the heel is excluded at the cuff. The [older load study](../../docs/TALON.md) uses different hardware. It gives no payload rating for this hand.

## Rebuild

Tested with Python 3.12. From the project root, create a virtual environment if needed and install the [requirements](requirements.txt).

```sh
uv venv --python 3.12 .venv
uv pip install --python .venv/bin/python -r cad/personal/requirements.txt
source .venv/bin/activate
cd cad/personal
python surface.py --variant slim
python surface.py --variant photo
python mechanism.py
python build_hand.py
python drape.py
python viewer/build.py
python check_assembly.py
python check_palm.py
python digits/build_bench.py
python fit/index_card.py
python fit/print_guide.py
python pattern.py
python glove/make_glove.py
python glove/check_tips.py
python glove/test_glove.py
python glove/fit/measure_fit.py
python simulation/model.py
python simulation/check.py
```

The assembly imports the [wrist STEP](wrist/step/wrist_adapter_hand_frame.step). Rebuild that first if its interface changes. `out/` holds temporary meshes and weights. The optional material renders use Blender 5.2 Cycles and `timeout`, via `./textile/build.sh --samples 96 --scale 80`. With a separate Talon and Deskworld checkout, run `python viewer/build.py /path/to/deskarm/talon /path/to/deskworld/web` and open `/personal.html` on the existing server. Select Bare to inspect the real parts. Use `?mount=left` to compare the other desk edge.
