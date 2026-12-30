"""preview.png: palm side of the hand, and cuts through the index strut when set and raised.

    cd cad/personal && HAND_OUT=/path/to/out python -m hardware.grip.autolock.render
"""

import numpy as np
import vtk

from hardware.grip.knuckles.render import NEW, PALE, STEEL, TEAL, view

from . import check
from . import design as ds
from . import hand

BLUE = (0.30, 0.50, 0.78)


def main():
    parts = hand.modified()
    items = [(parts["palm_10"][2], TEAL)]
    for n in ds.NAMES:
        items += [(parts[f"{n}_base"][2], PALE), (parts[f"{n}_strut"][2], NEW), (parts[f"{n}_strut_pin"][2], STEEL)]
    f = check.Finger("index")
    x, c = f.F[:3, 0], ds.centre(f.g)
    at = f.world(-1.0, 0.0, c)
    from hardware.knuckles.check import rod

    def cut(q, deg):
        # Everything outward of the strut's own middle is removed.
        half = lambda s: hand.mesh(s.trim_by_plane(tuple(x * -f.g.s), float(-f.g.s * (x @ at))))
        T = f.turn(q)
        spring = rod(f.world(ds.SPRING_V, ds.swing(ds.SPRING_V, ds.Z1, deg)[1], c), f.world(ds.SPRING_V, ds.SPRING_TOP, c), 3.0)
        return [(half(f.palm), TEAL), (half(f.base.transform(T[:3])), PALE), (half(f.at(q, deg)), NEW),
                (half(f.pin.transform(T[:3])), STEEL), (half(spring.transform(T[:3])), BLUE)]

    win = vtk.vtkRenderWindow()
    win.SetOffScreenRendering(1)
    win.SetMultiSamples(8)
    win.SetSize(1800, 1000)
    view(win, (0, 0, 0.5, 1), items, (4, 74, 0), (-0.12, -0.3, -1), (0, 1, 0), 46)
    view(win, (0.5, 0.5, 1, 1), cut(-0.45, 0), at, x * f.g.s, f.F[:3, 2], 8)
    view(win, (0.5, 0, 1, 0.5), cut(8, ds.LIFT), at, x * f.g.s, f.F[:3, 2], 8)
    win.Render()
    grab, out = vtk.vtkWindowToImageFilter(), vtk.vtkPNGWriter()
    grab.SetInput(win)
    grab.ReadFrontBufferOff()
    out.SetInputConnection(grab.GetOutputPort())
    out.SetFileName(str(ds.HERE / "preview.png"))
    out.Write()


if __name__ == "__main__":
    main()
