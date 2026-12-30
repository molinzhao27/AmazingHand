# Motion studio

A static page for the ten-pull right hand. It sends nothing to a controller and models no force, friction or contact.

- **19 joints** turns each hinge on its own, in degrees. **10 pulls** previews the reference geometry, where one line moves all bends of a digit. The distances refer to that reference routing and exclude the experimental splitter.
- The glove is the approved cover. Its 42,502 vertices are bent with the weights in `out/slim.npz`, plus corrections taken from the eight fitted poses. Those poses come back within 0.002 mm. The only added geometry is the 1.5 mm rolled hem.
- The bottle uses the axis, centre, diameter and mass in [`grip/target.json`](../grip/target.json). Its height, ribs and cap are illustrative.

Links: `pose=rest|straight|spread|curl|point|fist|bottle`, `mode=joints|pulls`, `layer=glove|liner|bare`, `view=studio|palm|back|side`, `bench=1|full`. `layer=knit` still opens the glove. The default is the glove without a stand. Bench links open on the mechanism, and `bench=full` on the ten pulls.

From `cad/personal`, after the [rebuild](../REBUILD.md):

```sh
python -m hardware.viewer.pack
python -m hardware.viewer.validate
python -m hardware.viewer.pack --reuse --web "$WEB"
python hardware/viewer/portable.py --web "$WEB"
node hardware/viewer/test-motion.mjs "$WEB"
node hardware/viewer/test-page.mjs "$WEB"
node hardware/viewer/test-page.mjs out/Right-hand.html
```

`test-page.mjs` needs Node 22 and Chrome. It runs headless with an empty profile.
