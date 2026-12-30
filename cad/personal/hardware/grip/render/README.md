# Studio render of the bottle grip

![Hero](hero.png)

`hero.png` shows the thumb side, `profile.png` the back of the hand and the wrapped fingers.

- **Hand:** the approved right hand skin from `out/slim.npz`, bent by its own weights to the angles in [target.json](../target.json). `pose.py` prints the gap from each digit to the bottle, zero within 0.02 mm. As in the viewer, the cut edge at the wrist stays on its mounting plane. That moves the skin by up to 3.2 mm within 16 mm of the wrist.
- **Bottle:** 65 mm across, upright under gravity, at the target centre. The neck, cap, ribs and length are illustrative and match the [viewer](../../viewer/bottle.js). The water level follows from the 530 g target, taking 25 g for the bottle.
- **Glove:** one white material. The fine grain, small wrinkles and rolled cuff are drawn on for looks. They do not predict how a real glove drapes.
- **Not shown:** the wrist mount, lines and motors. The dark disc inside the cuff is a stand-in.

Rebuild with `./build.sh`. It runs Blender on the CPU with four threads in total and takes about 8 minutes. For a quick look:

```sh
./build.sh --samples 32 --scale 40 --out out
```
