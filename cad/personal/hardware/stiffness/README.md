# Palm deflection

The open frame now uses deeper dorsal rails and three short ties. The two main rail depths are 9.9 and 8.9 mm. The ties are 5.6 mm deep. The design deliberately leaves the cable lanes and foam cavity open.

This is a **linear elastic screen** of the current [palm STL](../assembly/stl/palm_10.stl). It estimates movement of a rigid finger due only to deformation of the palm. No physical stiffness, strength, fatigue life, layer adhesion or load capacity has been measured.

| Millimetres at tip per 1 N applied | Index | Middle | Ring | Little | Thumb |
|---|---:|---:|---:|---:|---:|
| Previous frame, straight finger pushed toward back | 6.3 | 6.2 | 5.3 | 3.6 | 0.5 |
| Current frame, same load | 1.61 | 1.37 | 1.18 | 0.97 | 0.47 |
| Current frame, straight finger pushed sideways | 0.91 | 0.76 | 0.65 | 0.42 | 0.62 |
| Current frame, resting curve pushed toward back | 1.15 | 0.88 | 0.74 | 0.55 | 0.46 |

See [results.json](results.json) for the mesh digest and solution cases. The earlier values are from the original 6b3e7cf frame. Wrist-down printing puts the most uncertain material direction along the rails. The nominal calculation holds the heel face, assumes 1.8 GPa in-plane and 1.44 GPa across layers, a 1.7 mm skin and a core at 25% stiffness. The as-sliced palm uses 40.16 g of PETG. The voxel model estimates 41.84 g. Voxel mass is used only to check the model.

With relatively weak layer adhesion modelled as half the in-plane stiffness, index deflection reaches **2.44 mm/N**. Holding only four screw locations gives 1.57 mm/N. Switching to a fully solid model gives 1.26 mm/N. These cases explain why the first test should use upright parts and the intended filament. Do not extrapolate stiffness to a breaking load.

## Physical check

Print the [rail comparison](../rail_test/README.md) before the palm. Use its load sheet and calibration tool. Compare the two deeper rails with each other and the earlier rail. Reject a specimen that shifts at the clamp, cracks, separates or keeps a bend. On the real palm support the heel like the wrist fitting and look for hinge play before attributing all observed travel to the rails.

## Reproduce

In `cad/personal/hardware/stiffness` run `python screen.py` for the full set. The mesh hash must match the active palm. [fe.py](fe.py) implements the elasticity calculation and [network.py](network.py) gives a secondary beam estimate.
