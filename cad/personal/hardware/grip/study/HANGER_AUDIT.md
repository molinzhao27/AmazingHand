# Audit of the free-weight hold

**Historical review.** For the revised paired sweep, firmer friction, thumb pin correction, placement errors, recorded replay and shared-drive control use the [current report](README.md). The reproduction at the end of this review refers to the earlier revision.

Audited `hangers.py` and `retuned.py` at `8482969`, MuJoCo 4.2.0, on 2026-12-30. Calculation only. Nothing was built, loaded or measured.

## Verdict

- **The 1.08 mm result is real output of a sound force model.** It reproduces exactly (1.0804689 mm). Signs and spring units are right, and nothing hidden carries the bottle.
- **It is not a 30 second prediction.** 0.81 mm is slip while the shelf leaves. The other 0.27 mm is solver creep that depends on a numerical setting.
- **It is not a result for the motorised hand.** It uses ten separate weights. Ring and little need about twice the provisional motor-side limits.
- **It rests on an unmeasured skin friction of 1.2.** At 0.9 it fails, and at 1.0 it passes with little room for other errors.

Use it to justify a bench test with a catch under the bottle. Do not use it as evidence that the hand holds a bottle.

## What checks out

| Check | Result |
|---|---|
| Line direction | Tension lifts the weight and closes every bend joint. With the slides at zero, all ten tensions equal `share x weight` |
| Slack | A slack line gives exactly 0 N. It cannot push |
| Spring units | 2.92 to 3.18 N/mm, correctly multiplied by 1000 to N/m. Halving or doubling them moves the result by about 0.01 mm |
| Weights | Each feels its full weight along `axis_down`. Hanger floor clearance is 14.2 mm, so no weight rests on its stop |
| Bottle support | No actuator, equality or mocap body in the free model. Pad forces add up to 5.199 N, exactly the bottle's weight |
| Who carries it | Fingers 3.0 N, thumb 1.2 N, palm 1.0 N. No bend joint sits on a stop in the nominal case |
| Time step, ramp, line damping | Each changes the result by 0.02 mm or less |
| Centre of mass 15 mm up or down, gravity leaning 10 degrees | 1.05 to 1.20 mm |

Supports that are intended, but must exist in the real fixture:

- The palm and wrist are fixed to the world.
- The four finger side joints are held at -0.5 degrees by stiff springs. No line drives them.
- The thumb presses on its 36.25 degree stop with 293 N mm. The side line has only about 1 N mm to spare over its return cord, so **the printed stop does this job, not the 390 g weight**. That is why 350 g gives the same answer.

## Defects, most important first

### 1. The weights are not what the motors can deliver

`run()` gives each main and assist line its own weight. On the hand, one motor feeds both through a fixed 40:60 split with a gain of 1.4375 (`statics.Rig`).

| Finger | Needed at the wrist | Same total at the drum | `stop` limit | `linked` limit |
|---|---|---|---|---|
| Index | 7.27 N | 5.05 N | 4.3 N | 2.6 N |
| Middle | 7.14 N | 4.97 N | 4.2 N | 2.6 N |
| Ring | 10.24 N | 7.12 N | 3.9 N | 2.4 N |
| Little | 10.35 N | 7.20 N | 3.6 N | 2.2 N |

Ring and little also use about 40 % assist, not 60 %, so the motor split cannot copy these weights. `drives.json` agrees: **0 of 44 motor-limited cases pass**. The best is 2.004 mm, at friction 1.4.

**Fix:** store `"scope": "ten independent weights, not the motor drive"` in `hangers.json`. Add a case with one weight per finger through the 40:60 split, capped at the `stop` limits. Make that case the design gate.

### 2. The 30 s figure is mostly a solver setting

| Contact setting `impratio` | Travel in 30 s |
|---|---|
| 500 | 1.84 mm |
| 1000 | 1.33 mm |
| 2000 (used) | 1.08 mm |
| 8000 | 0.90 mm |
| 32000 | 0.85 mm |

The bottle creeps at a steady 9 um/s, and the rate falls as `impratio` rises. At 120 s the same model reads 1.83 mm. Real foam, film and braid creep are not modelled, so the true 30 s value could be better or worse. The hanger sweep has no `impratio` case.

**Fix:** report shelf-transfer slip and creep rate separately. Add `impratio` to `Hangers`, sweep 2000, 8000 and 32000, and quote about 0.8 to 0.9 mm of transfer slip with "creep not predicted".

### 3. Line friction fades away during the hold

`frictionloss` uses MuJoCo's default soft setting. It acts like a slow damper, so tension climbs from 96 % of the weight at release to 99.7 % at 10 s and 100 % at 30 s. Real dry friction can hold it at `share x weight`, 90 to 96 % nominal and 82 to 92 % adverse.

This barely matters at friction 1.2 (1.10 mm instead of 1.08), but it **moves the pass line**: friction 0.95 goes from 1.58 mm, pass, to 2.24 mm, fail.

**Fix:** set `solimpfriction=".9999 .9999 .001"` on the slides. The mean tension then stays at 95 %. Also run every case with tension at `share x weight` and screen on the worse result.

### 4. Skin friction is assumed, and the margin is thin

| Skin friction | Tension as coded | Tension at `share x weight` |
|---|---|---|
| 0.90 | 2.08 mm, fail | 2.81 mm, fail |
| 0.95 | 1.58 mm, pass | 2.24 mm, fail |
| 1.00 | 1.32 mm, pass | 1.44 mm, pass (1.87 mm with adverse lines) |
| 1.20 | 1.08 mm, pass | 1.10 mm, pass |

- Friction 1.0 **plus** a stiffer glove web (22 N mm) fails at 2.59 mm.
- `target.json` asks for a static margin of 2. The hold passes at 0.80 kg (1.94 mm) and fails at 0.90 kg (2.42 mm), so the load margin is about **1.5**.
- `vertical.py` itself notes that 1.2 has not been measured. Condensation, a label or a worn film could all lower it.

**Fix:** measure the chosen film on a real PET bottle, dry and damp, at the modelled pad loads. Do not load the hand unless the lowest reading is at least 1.0. Make friction 1.0 with low tension the baseline, and keep 1.2 as the optimistic case.

### 5. Pre-seating is assumed, not shown

The run starts in the fitted pose with the bottle in place and lines already at 60 % of their settled pull. Closing the hand is never simulated. Travel is counted only from the start of shelf removal, so seating movement is excluded (0.02 mm nominal).

Placement matters: starting the bottle **1 mm further from the palm fails at 2.03 mm**, and the grip does not pull it back in. The same offset toward the palm shifts the bottle 1.8 mm during seating, then passes at 1.15 mm. The 1.6 mm thicker palm core is also required. Without it the recorded result is 2.16 mm, fail.

**Fix:** add bottle offsets of 1 and 2 mm in both horizontal directions, and record seating movement. On the bench, push the bottle against the palm before adding weights.

### 6. Smaller items

- **Fixed lever arms:** the little fingertip joint moves 12.2 degrees from the fitted pose, and up to 19 degrees in the recorded sweep, but arms stay constant. Recompute them at the settled pose and rerun until the change is under about 2 degrees.
- **Thumb pin friction:** `side_law()` subtracts it from the line's arm. `branch()` does not. The thumb gets about 0.9 N mm too much. Use `tune.ARM[-1] - pin * tune.PIN_R`.
- **Line length:** one assist line 1 mm short peaks at 5.64 N, over its 5 N limit. Set lengths with the weights supported, then lower them slowly.
- **Weak regression:** the hanger test runs only 0.05 s and never reads `hangers.json`. Assert the 21 rows and the expected failures (friction 0.8, 1.06 kg, no palm backing).
- **No clearance record:** `--replay` writes `hanger_replay.json`, which is not in the repository. Collisions are therefore unproven for this run.
- **Rigid bottle:** wall flex, ribs and label are absent. A thin PET bottle can dent under finger loads, so test a full, capped one.

## Reproduce

Save as `out/audit/repro.py` in `cad/personal`, then run `PYTHONPATH=. timeout 200 /Users/molin/AmazingHand/.venv/bin/python out/audit/repro.py`. It takes about 40 s with six workers and changes no project files.

```python
import sys, numpy as np
from concurrent.futures import ProcessPoolExecutor
from hardware.grip.study import hangers as H
real = H.setup

def go(job):
    name, kw, o = job
    def setup(h):
        s, m, c, down, K, W, off = real(h)
        dof = m.jnt_dofadr[[m.joint("drop_" + n).id for n in H.NAMES]]
        body = m.dof_bodyid[dof]
        share = np.array([float(H.ROUTES[n]["share_" + h.friction]) for n in H.NAMES])
        for x in (s, m):
            if o.get("low"): x.body_mass[body] *= share; x.dof_frictionloss[dof] = 0
            if o.get("firm"): x.dof_solimp[dof, :2] = 0.9999
            x.opt.impratio = o.get("imp", x.opt.impratio)
        ob = s.jnt_qposadr[s.joint("free_object").id]
        s.key_qpos[0, ob + 2] += o.get("palm_gap", 0) * -1e-3   # hand -Z is away from the palm
        return s, m, c, down, K, W, off
    H.setup = setup
    r = H.run(H.Hangers(**kw), seconds=o.get("s", 30.0))
    return f"{name:28s} {r['max_travel_mm']:.2f} mm  table {r['transfer_end_support_n']:.2f} N  pass {r['within_limits']}"

JOBS = [("nominal", {}, {}), ("120 s", {}, dict(s=120.0))]
JOBS += [(f"impratio {i}", {}, dict(imp=float(i))) for i in (500, 1000, 8000, 32000)]
JOBS += [("firm line friction", {}, dict(firm=1)), ("lines at share x weight", {}, dict(low=1))]
JOBS += [(f"mu {u} low {l}", dict(mu=u), dict(low=l)) for u in (0.9, 0.95, 1.0) for l in (0, 1)]
JOBS += [("mu 1 low adverse", dict(mu=1.0, friction="adverse"), dict(low=1))]
JOBS += [("web 22, mu 1", dict(mu=1.0, web_nmm=22.0), {}), ("1 mm off the palm", {}, dict(palm_gap=1.0))]
JOBS += [(f"mass {m}", dict(mass=m), {}) for m in (0.8, 0.9)]
if __name__ == "__main__":
    with ProcessPoolExecutor(6) as p:
        for line in p.map(go, JOBS): print(line, flush=True)
```

Output:

```text
nominal                      1.08 mm  table 0.00 N  pass True
120 s                        1.83 mm  table 0.00 N  pass True
impratio 500                 1.84 mm  table 0.00 N  pass True
impratio 1000                1.33 mm  table 0.00 N  pass True
impratio 8000                0.90 mm  table 0.00 N  pass True
impratio 32000               0.85 mm  table 0.00 N  pass True
firm line friction           1.08 mm  table 0.00 N  pass True
lines at share x weight      1.10 mm  table 0.00 N  pass True
mu 0.9 low 0                 2.08 mm  table 0.00 N  pass False
mu 0.9 low 1                 2.81 mm  table 2.00 N  pass False
mu 0.95 low 0                1.58 mm  table 0.00 N  pass True
mu 0.95 low 1                2.24 mm  table 0.00 N  pass False
mu 1.0 low 0                 1.32 mm  table 0.00 N  pass True
mu 1.0 low 1                 1.44 mm  table 0.00 N  pass True
mu 1 low adverse             1.87 mm  table 0.00 N  pass True
web 22, mu 1                 2.59 mm  table 0.00 N  pass False
1 mm off the palm            2.03 mm  table 0.00 N  pass False
mass 0.8                     1.94 mm  table 0.00 N  pass True
mass 0.9                     2.42 mm  table 0.00 N  pass False
```

The script does not cover the tension history, force split, centre of mass, lean and toward-palm figures. Those came from extra probes on the same model during this audit. The motor table is `weight_n x share_nominal` summed per finger, divided by 1.4375. The two existing tests for these files pass.
