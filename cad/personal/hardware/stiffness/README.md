# How stiff is the open palm?

Calculated screening of the real `palm_10.stl` at commit `6b3e7cf`. **Nothing has been printed or loaded. These are not
strength, load or safety ratings.** Hand only, no arm loads.

## Short answer

- **The palm is springy.** 1 N pushing back on a straight fingertip moves that tip 3.6 to 6.3 mm from palm bending alone,
  with the finger itself treated as rigid. The four long rails cause it, not the heel or its screws.
- **Printing wrist-down points the weak direction along the rails.** Bending pulls the layers apart, and the stiffness
  across the layers sets the deflection almost one for one.
- **The highest stress is in the rails around y = 35 to 45 mm**, near the elbow and the last cross brace. Beyond that brace
  each rail is on its own.
- **The thumb mount is about ten times stiffer** (0.5 to 0.6 mm per N at the tip).

## 1 N at a straight fingertip

| | index | middle | ring | little | thumb |
|---|---|---|---|---|---|
| Tip moves, pushed back, mm | 6.3 | 6.2 | 5.3 | 3.6 | 0.5 |
| Tip moves, pushed sideways, mm | 3.3 | 3.0 | 2.3 | 1.7 | 0.6 |
| Same backward push, relaxed curve, mm | 4.6 | 4.0 | 3.4 | 2.1 | 0.5 |
| Dowel moves, pushed back, mm | 1.7 | 1.6 | 1.4 | 1.0 | 0.04 |
| Stress pulling layers apart, pushed back, MPa | 3.7 | 3.9 | 3.5 | 2.8 | 0.7 |

All of it scales with force. Stress is the ordinary P/A + M/S value on one printed layer.

## Light tendon loads

Each line pulls its knuckle straight toward its heel port. The fingertip is in the relaxed curve.

| Case | Largest palm-caused tip movement | Layer-opening stress |
|---|---|---|
| A. All ten lines at 2 N | 2.0 mm, index | 1.5 MPa |
| B. Five flexors at 10 N, touching nothing | 4.5 mm, index | 3.3 MPa |
| C. As B, with 1 N back on every pad | 4.1 mm, middle | 3.6 MPa |
| D. Index only: 10 N line and 1 N on the pad | 1.4 mm, index | 1.0 MPa |
| E. Thumb opposition line at 20 N | 0.5 mm, thumb | 0.3 MPa |

2 N is the return-tuning bias. 10 N is about what holds 1 N at a pad (`selection/results.json`, sheath friction removed).
The line and the pad push bend the rail in opposite directions, so D is milder than either alone. In D the middle fingertip
also moves 0.5 mm, because the rails share braces.

## Weak sections

| Place | One layer | Comment |
|---|---|---|
| Rails, 8.5 x 6.4 mm | 49 mm², section modulus 44 mm³ | Governs. Weaker front to back than sideways |
| Little rail, y = 19 | 43 mm², 31 mm³ | Notched by a line channel, 29 % weaker. Not the peak today; it matters if the rail is stiffened |
| Cross braces, 6 x 4.7 mm | 25 mm², 16 mm³ | About half the rail stress |
| Thumb fork to heel | sharp corner | Local peak 3 MPa per N and still rising with finer cubes. Needs a fillet, not a number |

The smallest outlines in `results.json` are the thin ends of the clevis plates and thumb fork, which carry little load.

## What wrist-down printing does

- If layers are half as stiff as in-plane instead of 0.8, deflection rises 60 %. If equal, it falls 20 %.
- The same shape with its layers stacked palm-to-back would see about 40 % of the local layer-opening stress for a backward
  push on the index (1.7 against 4.4 MPa per N). That needs far more support, so stiffer rails are the better first move.
- Solid infill helps little: 10 to 15 % less finger deflection. The rails are already mostly wall.

## Suggested CAD changes

Tested by adding plastic to the model. **None of these exist in CAD.**

| Change | Pushed back | Sideways | Added |
|---|---|---|---|
| 5 mm ties between neighbouring rails, 70 % of the way from elbow to clevis | -36 to -47 % | -63 to -74 % | 0.8 g |
| Rails 2 mm deeper, on the back of the hand | -50 % | -21 to -24 % | 2.6 g |
| Both | -66 to -71 % | -69 to -76 % | 3.3 g |

1. **Do both, if the glove has 2 mm to spare on the back.** If not, add the ties first.
2. Tie centres are at least 5.5 mm from every line, so about 3 mm of air. Not checked: return cords, screws, moving bases,
   glove, print supports. A level tie is a bridge when printed wrist-down, so slope it.
3. Fillet the thumb fork where it meets the heel.
4. **The knuckle README's 5 N ceiling leaves out the rails.** At 5 N this model gives about 19 MPa across the rail layers,
   above the 15 MPa it lists for the clevis.
5. **Limit servo pull.** The proposed STS3215 is rated for about 65 N at a 6 mm drum and stalls near 270 N, far above the
   10 N used here. The limit has to come from tests.
6. The middle and ring clevises are 1.6 mm apart. 1 N sideways moves a loaded middle dowel 0.65 mm, so about 2.5 N could
   close the gap.

## How far to trust it

| Check | Result |
|---|---|
| Voxel volume against mesh | +0.4 % |
| Modelled mass against slicer | 37.2 g against 35.9 g |
| Test cantilever against beam formula | within 2 % at 1.05 and 0.7 mm cubes |
| Cubes 1.05, 0.70, 0.525 mm, heel held | finger deflection changes 3 to 6 %, then 1 to 2 %. Section stress falls up to 7 % in the last step |
| Separate beam model of the rails | 7 to 22 % lower pushed back; 8 % higher to 30 % lower sideways. It leaves out the clevises |
| Held by four screws instead of the full face | under 1 % for the fingers, up to 5 % for the thumb |
| Perimeters 1.3 mm instead of 1.7 | 9 to 11 % more deflection |

**The plastic is the biggest unknown.** 1.8 GPa in-plane and 1.44 GPa across layers are assumed, not measured. Across-layer
stiffness of 1 to 2 GPa puts the index at roughly 4.6 to 9.1 mm per N.

Not modelled: creep (PETG sags under steady load), layer defects, fatigue, impact, heat, large deflection, contact, dowel and
stop play, bending of the finger, base or thumb carrier, line friction, bolt preload. Loads enter evenly around each dowel, so
stress there is not resolved. Sharp-corner peaks do not converge and are only for comparison.

## Bench plan

Wear eye protection, keep hands clear, and add weight in small steps. Use hanging weights only, no servos.

1. **Rail coupon, three pieces.** Print an 8.5 x 6.4 mm octagon (1.6 mm corners), 75 mm tall, **standing up**, with the palm's
   settings. Clamp 15 mm and hang 50, 100 and 200 g at 60 mm, bending the 6.4 mm way. Prediction: 0.36 mm per N.
   Across-layer modulus in GPa = 1.44 x 0.355 / measured mm per N.
2. **Break the coupons** with the same setup and record the force. Stress is 1.36 MPa per N. Use the lowest of the three.
3. **Bare palm.** Bolt the heel to the bench adapter, put a dial gauge on the clevis and a second on the heel, and subtract.
   Hang 50, 100 and 200 g on each dowel, palm down. Prediction for index, middle, ring, little: 0.48, 0.42, 0.38, 0.31 mm per N,
   scaled by step 1.
4. **Lever test.** Fix a stiff bar in the index clevis and load it 108 mm beyond the dowel, up to 100 g. Prediction: the dowel moves 1.7 mm per N.
5. **Lines.** Hang 200 g on one flexor, then 200 g on all ten. Compare with case A and watch the neighbouring fingers.
6. **Creep.** Leave 100 g on the index dowel for 24 h. Record the movement at 1 min, 1 h and 24 h, and 1 h after unloading.

Stop at any crack, whitening, noise, or movement that does not return. If step 3 is off by more than 30 % after scaling, fix
the model before using it. Set working loads from the broken coupons, not from this page.

## Run

```sh
cd cad/personal/hardware/stiffness && python screen.py             # about 2.5 min, up to 4 processes; rewrites results.json
python screen.py cube_1.05 whatif_both                             # under 30 s; writes /tmp/stiffness_partial.json
```

`fe.py` is the solver, `network.py` the separate beam check, `screen.py` the loads, cases and report. Root points in `network.py`
are copied from the knuckle and thumb modules, so update them if the palm changes.
