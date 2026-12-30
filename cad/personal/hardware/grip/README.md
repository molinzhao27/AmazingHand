# 199 mm right hand · ten motions, fourteen lines

[First print card](first_card/first_print.pdf) · [Start with the pin and lip coupon](first_print/README.md) · [Shopping checklist](order/shopping.html) · [Print sequence](delivery/README.md) · [Open assembly in STEP](kit/right_hand_14.step) · [Grip results](study/README.md)

**Build status — unpowered prototype.** The geometry is ready for a small physical trial. The powered bottle grip remains unresolved. Leave the motor rack and electronics off the first order. No parts have been printed, measured under load or powered. The image shows a fitted pose.

![White exam glove over the hand, posed around a clear bottle](render/hero.png)

## What is in this revision

The right hand keeps the photo-derived 199 mm wrist-to-middle-tip length, relaxed curl, tapered tips and slim thumb. Four long fingers each have a bend and a spread. The thumb bends and opposes. Each long finger has one main line to its tip and a second line pulling just the first knuckle. The lines can share one motor through a desk pulley. The intended ten controls use fourteen lines. There are no servos, TPU fingertips or outer hard shell in the palm.

- The [assembled kit](kit/README.md) has 74 rigid pieces and 19 foam pieces. The original insert gives about 122 g of PETG plus 9 g of steel envelopes before the glove, foam, cords, return bands and wrist hardware. The complete carried weight remains unmeasured.
- A [single white textured exam glove](glove/README.md) covers the [foam finger pads](contact_pads/README.md) and [small palm support](pad/README.md). Film alone can bridge an empty space, so the removable pads remain under it. Try the fit with all lines slack. The size S starting point is provisional. Reject a tight thumb web or a glove that prevents return to rest.
- The [MuJoCo studio](sim/README.md) has 19 virtual hinges. The display bottle is a pose reference. The separate [force study](study/README.md) contains a free bottle. No viewer launches at login.
- The [returns](returns/README.md) target the approved rest posture under light line tension. In the empty-fist calculation some fingertips finish 4–8 mm short. With no line pull the return bands tend to open the fingers. The thumb stays outside in the reference fist. Real tension, fit and sequencing still need adjustment.

## What to spend first

The [US list with Amazon and supplier links](order/README.md) prices packs including screws and servos. It excludes filament, taxes and shipping. The web checklist subtracts items you own.

| Cumulative stage or alternative | Planning range |
|---|---:|
| First 5 g test, 2 mm smooth pins and 0.50 mm braided PE | $16.97 |
| Through the unpowered index trial | $36.54–38.93 |
| Through the covered hand with wrist stock | $91.27–130.67 |
| Full desktop design including ten motors and electronics | $266.74–385.92 |
| Desktop with elastic spread trial in place of bought springs | $236.78–353.76 |

The low end assumes some supplies are on hand. Check [screw quantities, refill widths and extra parts](reconcile/README.md) before ordering. Allow for two additional M3×20 screws in particular. [Optional upright fixture costs](station_cost/README.md) belong to a separate bench setup. Neither route is a proven working purchase. The [elastic trial](spread_tune/README.md) saves roughly $30 if it works. Three of four bare horizontal spreads have room for a release link on paper. The index and other orientations remain open.

## Build order and compatibility

1. Open [the 5 g coupon](first_print/plates/1_lip_coupon.3mf) as a project in Anycubic Slicer Next. Use PETG, the 0.4 mm Kobra X nozzle, 0.16 mm layers, four walls and 40% infill. Keep the orientation and follow the spool's temperature limits. Check fit and the cord lip by hand. Stop on whitening, cracking, a moving knot or frayed line. Only then try [the index](first_print/plates/2_index_finger.3mf).
2. Inspect the [destructive test samples](lip_trial/README.md) before scaling up. Follow the [assembly order](kit/README.md). The revised palm excludes internal support from four formerly blocked guides. Both the [fresh hand](channel_check/README.md) and [staged reprint](delivery/finish.json) checked 127 routes in sliced geometry. A clear toolpath cannot guarantee that a printed line slides.
3. For the [horizontal layout](bench_fit/README.md), use [these 14 cut lengths](bench_fit/lines.csv), the slotted upright and combs. The earlier breakout blocks and M4 hardware are unnecessary here. The [rack plates](rack_print/README.md) already include six small drive sets. Use one [mirrored index splitter and three regular units](equalizer/README.md). All four spread stops must be disengaged before independent spread. Never pull a spread line against its stop.
4. For the [upright, motor-free test](station/README.md), use the two-slide drawings and [ten separate routes](upright/routes.csv). Use the green knob to release nine lines while keeping the thumb in position and the red lever to release both groups in order. The test card ends at **empty bottle only**. Use the measured [thumb return procedure](thumb_return/README.md).
5. For wiring review only, use [the revised G2RL layout](power_value/installed/layout.svg), [wiring](power_value/installed/wiring.svg) and [parts list](order/parts.csv). Follow [the current relay and wire changes](power_value/README.md). The [ESP32 controller](control/README.md) stays in dry-run mode. Four large PWM servos drive the long bends and six small ones handle spread and thumb. See the [checked terminal map and timing tests](drive_audit/README.md). Position and temperature feedback are unavailable. Closing time counts toward the 30 s limit away from rest.

## Why the full bottle is still a target

A full 500 mL disposable bottle is modeled at 530 g and 65 mm diameter. All 44 desk tests missed the hold target at the [current pull limits](release_check/README.md). The old reference hold would demand roughly 7.55 N on an assist that is provisionally limited to 5 N. Neither the [candidate links](weak_link/README.md) nor a higher torque number close this gap.

With [one shared pull per digit](paired_check/README.md), travel was 2.95 mm at assumed friction 1.2, over the 2 mm target. With the breakaway allowance, the model dropped the bottle. A marginal result at friction 1.4 disappeared with increased guide friction or glove resistance.

In the [independent hanging-weight model](study/README.md), the thicker insert helped when dry grip friction was high. Lower friction, double load and a 1 mm line error each broke a requirement. These tests start with a bottle already seated in the hand. The station, the motor rack and the future V2 arm are separate projects. No bottle lift is approved here.

The [earlier ten-line reference](../README.md) is retained for comparison. Its printed guide, dimensions and pricing apply only to that version.
