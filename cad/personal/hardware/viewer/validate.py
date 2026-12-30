"""Generate independent intermediate hand poses for the browser readback test."""
import numpy as np
from ..frames import PORTS, BUILD, Kinematics, write, interpolate
from ..parts import load_interfaces
from ..poses import presets, route, ROUTES
from ..wear import paths
from ..cords import length
from .pack import joint_limits


def main():
    h = Kinematics(load_interfaces())
    ps = presets(h)
    base = {n:length(paths.solve(h,n,h.rest)[1]) for n in PORTS}
    checks = []
    rng = np.random.default_rng(34)
    for k in ROUTES:
        for _, _, t, p in route(ps,k,5):
            if 0<t<1:
                checks.append(p)
    for i in range(24):
        pose = {}
        for n in h.specs:
            end = ps["straight"] if rng.random() < .5 else ps["fist"]
            q = interpolate(h.rest, end, rng.random())[n]
            q[0] = rng.uniform(*h.interfaces[n]["limits"])
            pose[n] = q
        checks.append(pose)
    # Each hinge anywhere in its own range, as the 19 sliders allow.
    for i in range(24):
        checks.append({n: np.array([rng.uniform(*x) for x in joint_limits(h, n)]) for n in h.specs})
    from ..grip.kit.routing import Assist, route as distal, solve
    hand=distal.kin()
    assist=Assist(hand)
    refs = []
    for p in checks:
        pulls = {n:base[n]-length(paths.solve(h,n,p)[1]) for n in PORTS}
        installed=solve(hand,assist,p)[1]
        refs.append(dict(pose=p,pulls=pulls,installed={n:length(path) for n,path in installed.items()}))
    write(BUILD/"viewer"/"readback.json",refs)


if __name__ == "__main__":
    main()
