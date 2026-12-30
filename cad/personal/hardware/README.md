# 199 mm right hand · ten motions

**[Current 199 mm right hand · 14 cords and ten motions](grip/README.md)** · [First print card](grip/first_card/first_print.pdf) · [Parts and US prices](grip/order/README.md) · [Print sequence](grip/delivery/README.md)

Start with the unpowered finger trial. The white glove fits over the open frame and foam pads. The [powered bottle grip](grip/study/README.md) is still experimental. Keep the earlier parts and wiring below separate.

## Earlier ten-line design

A slim, cable-driven right hand with a removable white glove. The open PETG frame leaves the palm free of motors. The cable housings terminate in a removable wrist fitting. This revision is independent of the future arm.

**Prototype status.** The parts have been modelled, checked for fit and sliced. There is no printed or powered test result. Build the **one-finger trial** first. The complete system is a design and test package. The load limit, release behaviour, motor controls and electrics still need physical qualification.

[First print](START.md) · [Nine-page assembly guide](build_guide/hand_assembly.pdf) · [Parts list](bom.csv) · [Hand STEP](assembly/hand_10.step) · [Bench GLB](layout/ten_line_bench.glb) · [Rebuild and verify](REBUILD.md)

![Same hand, open mechanism and white knit target](renders/pair.png)

## Inspect the design

Open [the ten-motion viewer](http://127.0.0.1:8777/hardware.html) on the machine serving Deskworld. Try [the full bench](http://127.0.0.1:8777/hardware.html?bench=full), [foam pad](http://127.0.0.1:8777/hardware.html?layer=liner&view=palm) or [the outside-thumb fist](http://127.0.0.1:8777/hardware.html?pose=fist&layer=knit&view=palm). Drag the view and move individual sliders. The page shows intended motion and geometric take-up. It has no motor connection. The [older five-pull prototype](../README.md) uses different parts and controls.

| Natural curve | Fingers folded, thumb outside |
|---|---|
| [![Resting profile](renders/profile.png)](renders/profile.png) | [![Fist](renders/fist.png)](renders/fist.png) |

- The six photos set the right-hand shape. The chosen scale is **199 mm** from the palm-side wrist crease to the middle fingertip. The straight cover model measures 199.21 mm, the relaxed pose projects to 173.37 mm and the design palm is about 92 × 33 mm. Allow several millimetres for perspective and the phone scale.
- The slightly slimmer fingers have tapered, asymmetric pads. The spread pose puts index and ring tips nearly level after the 3 mm ring adjustment. A fuller back softens the knuckle transition. The thumb keeps its narrower waist.
- The mechanical spread including the thumb is **131 mm**. The photographed open outline was about 156 mm. I kept the relaxed profile and the thumb path around the outside of the fist. The [wide-span study](thumb_span/README.md) trades off thumb wrap. Those parts are separate.
- Ten independent pulls operate 19 hinges. Each long finger has its own bend and outward spread. The thumb has bend and opposition. One bend line couples the three long-finger hinges or both thumb hinges. Shape under load depends on the return elastics. Opening the hand means paying out, never pushing the line.
- A light pull holds the photo pose. Full payout lets the fingers open. For a fist, move the thumb clear, fold the long fingers and then bring the thumb across their outside. Reverse in that order to open. See [the pose targets](assembly/postures.json).

## Build order

| Stage | Parts and decision |
|---|---|
| 1 · Bare index | [Coupon and index instructions](START.md), [pose card](pose_gauge/pose_gauge.pdf) and [knuckle fit](knuckles/ASSEMBLY.md). About **26 g PETG and 1 h 53 min**. Check repeatable motion in more than one orientation. |
| 2 · Returns | Start with 1.0 mm round elastic. [Calibrate its force](return_tuning/README.md). If the profile drifts, qualify one [check cord](synchronizer/README.md) and [matched strip](elastic/balanced/README.md) before repeating it. These options change grasp resistance. |
| 3 · Thumb and palm | Try the [thumb corner](trials/README.md#optional-thumb-heel), [sheath test block](bench/README.md) and [rail test](rail_test/README.md). Resolve pin retention, passage and layer stiffness before the main plates. |
| 4 · Hand | Use [links](printing/plates/links.3mf), [carriers](printing/plates/carriers.3mf) and [palm](printing/plates/palm_10.3mf). Together **8 h 09 min and 109.23 g** including supports and brims. Omit any already proven reusable parts in the slicer. Assemble fingers separately using [the guide](build_guide/hand_assembly.pdf) and [driver clearances](access/README.md). |
| 5 · Fit and cover | [Wrist](printing/plates/wrist_fit.3mf), [stand](printing/plates/stand.3mf), [foam pattern](liner/pads_letter.pdf) and [glove fit](liner/README.md). Repeat the pose record bare, with the foam and with the glove. |
| 6 · Remote drive trial | Measure [one line by hand](lane/README.md) before building the [bench](layout/README.md). Separately check the [dummy drum](drum_test/README.md). Confirm stroke, return, wear, tension and release by hand. Stage all ten on the board only if the one-line tests succeed. |

The [21 hand STLs](assembly/stl/) are in print orientation. The [assembly manifest](assembly/hand_10.json) gives the rigid transform of each part in mm. The [bench STEP](bench/step/hand_bench.step) shows the stand and fitting with reference hand surfaces. The GLB uses metres. The metal fasteners, motor bodies and cloth are reference envelopes. No palm shell or printed fingertip caps are needed.

### Mass at the wrist

The [slicer and CAD report](printing/report.json) estimates 102.31 g PETG and 8.43 g steel for **110.74 g dry**. The wrist fitting with both caps adds 25.38 g. That is **136.12 g** before its fasteners and soft parts.

Budget **152–165 g dressed** for the standard version. That adds eight M3 × 10 button screws at an estimated 4.4–7.1 g total, about 4.43 g of foam at 0.10 g/cm³, 6–13.2 g for a 0.05–0.06 m² glove at 120–220 g/m² and 1–4 g for line, returns, knots, glue and thread. A long cuff, optional springs or heavier glove changes this. Weigh the finished assembly. The estimate excludes free cables, stand, remote hardware, anything grasped and any future arm bracket.

The [candidate C001](https://ftservo.github.io/ftservo-wiki/products/models/st-3215-c001/main/) weighs about 55 g each, or **550 g for ten motors** before their mounts. Keeping that mass on the bench is why the fingers use tendons. Cable drag, stretch and friction are the cost.

### Cover

Choose a plain white, seamless fine-knit stretch glove, or sew the [single-colour pattern](../glove/README.md). Use the [current liner](liner/README.md), including the removable foam pad. Leave the fingertip and joint gaps free. A white disposable lab glove is a quick fit experiment. It can snag, tear, wrinkle and pull the fingers toward its own shape. Compare full travel and release with the bare hand. Use the motion of the real glove to decide how close the fit can be. The render is a silhouette target.

## Evidence and open issues

- [Rigid motion](assembly/interference.json) checks 193 sampled poses on the 67 hand solids. [Cover fit](assembly/cover_fit.json) checks eight target poses. [Toolpath analysis](passage/README.md) checks 93 routes in the main hand. A drooping roof or a projecting screw can still catch a line.
- [Loaded pose study](dynamics/README.md) separates ten independently commanded lines from motion actually predicted by the model. The optional return setup reduced worst rest drift in the six-orientation calculation to 3.4 mm. This assumes a 62 MPa linear material response, spread held fixed and no cloth.
- [Frame stiffness](stiffness/README.md) predicts 1.61 mm of palm flex per newton applied normal to the straight index tip. That excludes finger bending and pin play. Test the printed rails before interpreting it as real performance.
- [Rounded guides](wear/README.md), [cable lengths](layout/lines.csv), [drum sweep](drum_test/README.md) and [bench fit](desk_fit/README.md) use the actual short bench route. A full-wrap load case exceeds the release budget for the middle finger. The system is **unpowered** until that and the passive-release tests are resolved.
- The [drive comparison](selection/DECISION.md), [single-drive electrical plan](electrical/README.md) and [ten-branch reference](distribution/README.md) support later evaluation. No production PCB, validated motor command table or powered operation is included. Do not use a drive to push through a failed hand test.
