# Five independent bends in MuJoCo

The [model](hand.xml) has 14 hinge joints and five independently commanded, pull-only tendons. Each line flexes one digit. The finger bases and the thumb's metacarpal are fixed. The last two thumb joints bend together. The hand closes into a loose curl with the thumb on the inside. It has no fist or powered spread command.

![Input off, pulled and released, seen from the back, side and palm](preview.png)

Rows show rest, all five tendons pulled, then release. Each colour identifies a simplified collision body. The optional white surface is visual only.

## Run

From this folder, using the Python environment in the [build notes](../README.md#rebuild).

```sh
python model.py
python check.py
python check.py --variant photo --no-write
python view.py --skin --render ../out/simskin.png
mjpython view.py --skin --demo
```

On macOS use `mjpython` for the interactive window. On other systems use `python`. The first keyframe in `hand.xml` is the resting pose. Turn off `--demo` to move individual sliders, or drag a link with Ctrl and the right mouse button. Their values are model reel positions in millimetres, including simulated slack. Never send these values to a motor.

## What the checks establish

- [check.py](check.py) compares the kinematic chain to [rig.py](../rig.py) at rest and in 200 random poses. The joint origins and tips agree to within 0.001 mm, which checks the maths rather than the photo scale.
- A separate sweep tests each pair of digits at 21 × 21 bend combinations. The 4,410 samples use the specified joint angles along the rest-to-curl path. The smallest gap between simplified bodies was 1.78 mm between middle and ring. Contact is enabled between digits. Each individual reel command also ran under gravity with less than 0.01° motion on the other digits in this model.
- The [report](report.json) records drift, dry friction, joint limits and release tests. With ideal springs tuned for palm down, the hand returned within 1° in 0.212 s after all tendons were released. Turning it palm up left up to 9.79 mm fingertip error. With 5 mN·m dry friction at each joint, the palm-down error after release reached 6 mm.
- The [CAD checks](../assembly/check.json) use the individual printable solids, pins and screws. Distances between these narrow cores differ from distances between the rounded MuJoCo bodies. The cap on the distance search is 10 mm. A reported 10 mm means at least that much clearance.

## Where the physical hand differs

MuJoCo uses ideal joint springs preloaded to balance gravity at the target curve. The printed fingers have a dorsal elastic path which pulls each joint toward straight. Reproducing the resting curve requires flexor preload against those elastics, including at power-off if the mechanism should hang relaxed. No preload mechanism or motor pack is included. The estimated cable take-up in [hardware.json](../assembly/hardware.json) uses actual guide positions. It differs from the illustrative reel values above.

The spring constants, moment arms, damping, contact geometry, density and force limits in `ASSUMED` are modeling choices. The model omits the fabric's drag, routing friction, actual motors and Talon loads. It cannot establish grip force, physical timing or safe payload.
