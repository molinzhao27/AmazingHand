# First print · right index finger

**Keep this test unpowered.** It uses the finger, a real spreading knuckle and a small slice of the palm that clamps to a desk. Buy no motors for this step. The critical result is whether it can repeat the relaxed curve without sticking.

[Illustrated assembly guide](build_guide/hand_assembly.pdf) · [Three-page pose gauge](pose_gauge/pose_gauge.pdf) · [Pull record](pose_gauge/pulls_template.csv) · [Photo points](pose_gauge/photo_template.csv)

![The desk-edge finger trial and the optional thumb trial](trials/preview.png)

## Set aside

- Four smooth steel dowels Ø2 × 12 mm. Four M2 × 4 cup-point set screws and one M2 × 5 cup-point set screw. Keep screw threads out of the pivot holes.
- Two pieces of low-stretch 0.5 mm braided line and two of **1.0 mm round elastic**. Leave long ends for hand pulls. Check that the end stops seat in the 3.2 mm pockets and will not pull through. The elastic diameter is for a first fit. Its stiffness still needs measurement.
- Two small clamps, calipers, hand tools to clean bores, a 1.8 mm flat punch and a spring scale that reads 0–10 N. Use a straight 0.9 mm hex driver with at least 16 mm of narrow reach. The last millimetre must fit within Ø1.5 and the next 12 mm within Ø2.0.
- Letter paper and a backing card at most 2 mm thick. Print the pose gauge at **100%**, with scaling off. Check both 100 mm bars. Make one copy of page 3 for each test. No software is required.

## Only three print projects

Open each as a **project** in Anycubic Slicer Next. Keep the saved orientation and size. Slice and check the toolpath on the printer you intend to use. The files contain no ready-to-run G-code. The estimates use the Kobra X 0.4 mm nozzle, PETG, 0.16 mm layers, four walls, 40% infill and a 3 mm brim.

| Order | Project | Time | PETG including brim |
|---|---|---:|---:|
| 1 | [Pin coupon](printing/plates/coupon.3mf) | 13 min 34 s | 1.88 g |
| 2 | [Knuckle and clamp foot](trials/plates/trial_knuckle.3mf) | 59 min 44 s | 13.81 g |
| 3 | [Three index links](trials/plates/trial_finger.3mf) | 39 min 37 s | 9.95 g |

Total estimate **1 h 52 min 55 s and 25.64 g**. Leave extra filament for startup. The stock profile selected 230 °C at the nozzle and 75 °C on the textured bed. It flagged the bed temperature as high for the filament. Verify your actual spool, bed surface and machine profile before printing. Leave traditional time lapse off.

**Stop after the coupon** until the pin will grip one bore and rotate freely in another. One to five notches mark 1.9–2.3 mm. Use the result to finish press and bearing holes separately. Avoid global scaling. Remove the brim, inspect the joint roofs for droop and pass a scrap of each line through every tunnel before assembly. A clean sliced path can still close up on the printer.

## Build and check

1. Use pages 2–5 of the assembly guide. The small foot takes the place of the whole palm. Fit the three finger pins and bend elastic on the separate finger base. Leave the bend line clear of the pivot and press tool. Check each hinge turns freely.
2. Thread the spread line from the thumb-side lug and the spread elastic from the other lug. Check rotation with a temporary pin. Support the fork close to its hole and press the fourth dowel from the back. The blind floor is only 0.6 mm thick. Stop at contact. Set the M2 × 5 for free travel without rocking.
3. Route the two pull lines and spread-return tail through the three holes in the foot. Put its groove on the desk edge with the holes clear. Clamp on **both** sides. Keep the centre clear for the hex key. Try the least elastic preload that returns the spread pivot reliably. The design trial starts at 2.5–3 N on that return. Avoid cutting the elastic with the screw.
4. Pull the spread line about 1.5 mm by hand. Check for about 13° of outward swing and a free return to the stop. Bend the finger at each end of the spread range. Watch for cross-motion and fraying.
5. Align the card as shown on the pose gauge. Starting straight with slack just removed, pull the bend line **4.95 mm to rest** and **24.13 mm total to full curl**. These are geometric targets at the foot. Elastic stretch, knots and friction may change what you measure. Let the line out slowly. A little tension holds the relaxed curve. Full release should open the finger.
6. Record five cycles bare and five with a white knit glove finger. Watch the narrowing gap under the middle joint. Repeat with the finger turned over. A change of more than 1 mm in full travel with the glove, a return offset over 0.5 mm or strong pose drift is a reason to investigate. For photos the first angle against the palm is 18° at rest. In the joint model it is 28° because the mount starts at 10°.
7. Inspect the pin seating and line wear again after 200 slow spread cycles. Resolve binding before printing the full palm. The three links and the moving base can go into the hand if they pass.

**Stop immediately** on binding, a loose pin, braid damage, stress whitening, cracking or trapped cloth. Also stop at 8 N on the line or 5 N at the fingertip, or sooner if a component requires it. These are conservative trial cutoffs, with no proven safe load. Keep fingers and eyes out of the line of pull. Do not force the motion to match the drawing.

## Optional numerical checks

Copy the CSV templates before entering readings. With Python and NumPy installed, run from the directory containing `hardware`. For images, read pixel positions locally. No photo upload is needed.

```sh
python -m hardware.pose_gauge.reduce pulls my_pulls.csv
python -m hardware.pose_gauge.reduce photo my_photo.csv
```

Enter complete rows in the columns provided. Photo points are pixels measured rightwards and downwards from the upper left in an unmirrored view. The four card references correct perspective. Fill the four joint and dot positions in the same image. A blank template contains **no experimental result**.
