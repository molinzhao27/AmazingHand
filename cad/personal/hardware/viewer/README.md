# Motion studio

A local preview of the 14-cord hand and earlier 10-cord reference. It sends nothing to a controller and models no force, friction or contact.

- **Hand alone, 19 joints** uses the [bottle kit](../grip/README.md). Switch to the mechanism to see the 74 rigid parts, including the four backed-out load locks, then the foam view for all 19 soft shapes. The four purple lines are driven from the same drums as the corresponding orange lines. The cables use the nominal CAD tangents. Small contact corrections in the physical threading study are omitted. The white glove is the approved fitted surface, with no simulation of wrinkling or foam compression.
- **Stand, Full rig or 10 pulls** switches to the earlier 10-cord reference. Don't use those lengths for the assisted hand. The header tells you which assembly is active.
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
