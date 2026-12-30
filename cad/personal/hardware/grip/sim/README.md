# Explore the 19 joints

Double-click [Open_Hand.command](../../../Open_Hand.command) in Finder on the project Mac. It opens one window, exits when closed and installs no background job. Other machines can use CPython 3.12 and the [pinned environment](../../../requirements.txt).

```sh
cd cad/personal
python -m hardware.grip.sim.studio                  # relaxed white hand
python -m hardware.grip.sim.studio --bare --pose spread
python -m hardware.grip.sim.studio --pose bottle
python -m pytest -q hardware/grip/sim
```

| Control | Effect |
|---|---|
| Left drag, right drag, scroll | Orbit, pan, zoom |
| G, B, R | Switch glove and mechanism, toggle the 65 mm guide, reset camera |
| 1–7 | Rest, open, spread, curl, fist, point, bottle pose |
| Left drag a slider, right-click a row | Set one angle, restore its resting angle |
| Tab or up/down, left/right | Select a row, change 1°. Hold Shift for 0.1°. |
| Esc or close | Quit |

The index through little finger each have spread, knuckle (MCP), middle (PIP) and end (DIP) angles. The thumb has opposition, knuckle and end (IP) angles. The index mount already has 10° of tilt, so the open display reads 10°. Side angles increase towards each finger's own spread limit.

**These controls are virtual.** The hand has ten physical drive commands. Its bend lines couple several joints. To explore arbitrary poses, this viewer replaces tendons, springs and gravity with 19 independent MuJoCo position targets. The sliders display targets in degrees. The moving shell is a weighted approximation of the fitted glove. There is no collision response, no object constraint, no prediction of glove stretch or tearing, and no motor connection. An extreme combination can intersect itself. The translucent bottle is a fixed diameter reference. The [original tendon model](../../dynamics/trimmed.xml) remains separate.

The mechanism view uses 74 rigid parts and 19 soft pieces from the [14-line kit](../kit/) with the spread locks backed out. It uses decimated visual meshes. The glove follows the same 19 bones. It does not solve local contact. The separate [headless loaded model](../study/) has passive joints, coupled pulls and a freely moving bottle.

The [portable model](hand.zip) contains standard MuJoCo XML, STL and SKN assets. Unzip together to load `joints.xml` elsewhere. No CAD cache is needed for playback. To update the package after rebuilding the skin and meshes following [REBUILD.md](../../REBUILD.md), run `python -m hardware.grip.sim.model`. The viewer validates the ranges and preset angles against the package at startup.
