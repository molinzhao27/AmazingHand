# Thumb swing: a softer return so 4 N is enough

**Set the thumb's return cord to 1.2 N per strand instead of 2 N. Then the bare thumb should swing fully out with about 2.7 N at the desk, below the 4 N stop.** Same cord, same holes, no new part. Only a hand test can confirm it.

**Calculated only. Nothing has been built, pulled or measured. No load rating, and no permission to connect power.**

![Desk pull against cord setting](window.png)

## Answer

| Bare hand on the bench, palm down | Likely friction | Every bad guess at once |
|---|---:|---:|
| Desk pull for the full 36°, 2 N per strand (build guide) | 4.8 N | 6.9 N |
| **Desk pull for the full 36°, 1.2 N per strand** | **2.7 N** | **3.8 N** |
| Comes home by itself | yes | **no, 0.8 N mm short** |

- **The 6.9 N in the [release check](../release_check/README.md) is not this cord.** It comes from a placeholder spring of 30 N mm plus 0.3 per degree, used for all five side joints in the [hand model](../../dynamics/model.py).
- **No single setting covers every bad guess.** Coming home would then need 1.47 N per strand, and 4 N allows 1.24. Any *one* bad value is fine.
- **Palm up is harder:** 3.7 N likely, 5.2 N bad. Fingers pointing down needs just over 4 N. Work palm down or upright.
- **With the size S glove, do not expect it to work.** See below.
- The rest pose does not move. The hard stop sets it, and the cord only has to reach it.

## Motion

Replayed in the project's MuJoCo hand with the pull capped at 3.95 N, likely friction:

| | Full swing | Outside fist (31.6° wanted) | Let go |
|---|---:|---:|---|
| Placeholder spring | 0°, never leaves rest | – | – |
| 2 N per strand | 30° | 31.6° | home |
| **1.2 N per strand** | **36°** | **31.5°** | **home in 0.2 s** |
| 1.2 N, damping 10 times higher / lower | 36° | 31.6 / 31.5° | home in 1.4 / 0.1 s |
| 1.2 N, every bad guess | 36° | 31.6° | **stays out** |

Damping changes only the speed. Friction decides whether the thumb comes home.

## Forces and travel

| | Rest | Full swing |
|---|---:|---:|
| Each strand, going out, before friction | 1.2 N | 1.6 N at most |
| Return torque, both strands at 5.3 mm | 12.7 N mm | 17.2 N mm |
| Thumb weight pulling outward, palm down / upright | 6.5 / 2.8 N mm | 3.5 / 4.9 N mm |
| Leverage of the side line | 7.7 mm | 8.6 mm |
| Turns the line rubs through, tube and hand | 102° | 122° |
| Torque that 4 N at the desk leaves, likely / bad | | 26.6 / 21.9 N mm |

- The line still moves 5.3 mm. It stretches less, so a 120° servo would keep 4.3 mm spare, or 2.7 mm with bad friction (it was 1.5 mm short).
- A 1.0 mm cord passes the current palm and seat carrier without touching over the full swing. So does 1.2 mm, but it is stiffer.
- **Let the bend line go slack too when the thumb goes home.** Near 36° it pulls the thumb outward.

## Which cord

It must stretch 15 % further without pulling more than 35 % harder.

| 1 mm cord | Pull rises by | |
|---|---:|---|
| White elastic already on the [order list](../order/README.md), H6 | unknown | **Try first, $0 extra.** Uses about 0.1 m of the 4.5 m roll |
| Soft silicone, 50–60 Shore A | 20–27 % | Fallback |
| Silicone, 70 Shore A | 41 % | Slightly too stiff on paper |
| TPU, 85A to 95A | 90 % to 4 times | **No** |

**Fallback cost is not confirmed.** The shop pages blocked reading. A search result showed 1 mm 70A silicone at $7.99 for 50 ft ([Zoro](https://www.zoro.com/zoro-select-silicone-round-cord-1-mm-d-50-l-70a-zusa-rc-1525/i/G602586886/)). I found no price for 1 mm in 50–60A. Silicone stiffness is a textbook estimate, good to about 30 %.

## Glove

Swinging the thumb out widens the hand, so a tight glove pulls it back. That was not in any earlier estimate.

- **Room left below 4 N:** 8.6 N mm with likely friction, 0.8 with bad.
- **Estimated need, size S:** 22 to 470 N mm with soft to middling rubber. Size M: 7 to 330. Size L: 0 to 200.
- The estimate treats the film as a tight tape that cannot slide or sag, so it runs high. Its spread is huge because nobody knows where the film sits at the thumb.

If the glove fails the test, use the cheapest way out: **swing the thumb to its seat by hand, every time.** That is what the release check already says.

## Upright weight

| Weight on the thumb side line to reach the seat, bare | Likely | Bad |
|---|---:|---:|
| Placeholder spring | 530 g | 632 g |
| 2 N per strand | 446 g | 635 g |
| **1.2 N per strand** | **238 g** | **344 g** |

- **650 g is enough for the bare thumb, and stays under the 665 g limit.** With the 2 N cord and bad friction it has only 15 g to spare. With 1.2 N it leaves 16 to 27 N mm on the seat.
- **With 1.2 N cord, 400 g would do** and stays under the 4 N hand stop (408 g). In the [upright study](../study/vertical.py) the bottle then moves exactly as before: 1.76 mm likely, 2.02 mm bad. The bad case already missed the 2 mm screen.
- When the weights drop, the thumb comes home with likely friction. With bad friction it may stay out, so **move it by hand before lifting the bottle.**
- I changed nothing at that station. The weight is its owner's decision.

## Hand test

Needs a 10 g scale, small weights, a US cent, tape and a ruler. J0 and all servo plugs disconnected. Wear eye protection. No bottle.

1. `python judge.py blank` makes the sheet. Copy it.
2. **Cord alone.** Hang 122 g on one strand and make two marks 100 mm apart. Add weight to 165 g: the marks must be **115 mm apart or more**. Leave 122 g on for a day, then take weight off until the marks are 100 mm apart again. **At least 104 g** must still hang.
3. **Set it.** Thread the cord as in the [hinge guide](../../thumb/README.md). Hold the hand with the thumb pointing down and against its rest stop. Hang **245 g on both tails together**, tighten the clamp screw gently, then knot the tails behind it.
4. **Pull.** Bare hand on the bench, palm down, fingers open. Pull the thumb side line slowly with the scale until the thumb touches its seat, five times. **390 g or less each time. Stop at 400 g.**
5. **Let go.** Slacken the side line and the bend line. The thumb must come fully home 10 times out of 10, also with a cent taped on its end joint, and again after a day.
6. **Fist.** Swing out, fold the fingers by hand, wrap the thumb outside, then reverse.
7. **Glove.** Repeat 4 and 5 with the glove on, same limits.
8. `python judge.py my_readings.csv` says pass or fail and what to change.

| Result | Do |
|---|---|
| Pull fine, does not come home | Tighten 10 %, up to 300 g on both tails |
| Comes home, pull too high | Loosen 10 %, down to 200 g |
| Neither | Free the dowel, tube and cord path. If that fails, swing the thumb by hand |

## Not checked

- The real cord, dowel, tube and glove. Every friction value is a guess.
- Clamp grip on a stretched cord, wear at the holes, and creep beyond a day.
- Collisions were not run again. The replay reaches the same poses as the [checked motion](../../dynamics/trajectory.json) to within 1.5°.
- Shock from a falling weight or a snagged line.

## For the other owners

Not edited here, but out of date if the test passes: "about 2 N" per strand in [thumb](../../thumb/README.md) and the printed build guide, the 6.9 N thumb row in the release check, and the placeholder spring in `dynamics/model.py`.

## Files

```sh
PY=/Users/molin/AmazingHand/.venv/bin/python
$PY tune.py          # report.json, window.png, 2 s
$PY replay.py        # replay.json, 5 s
$PY grip_check.py    # grip_check.json, 10 s
$PY geometry.py      # geometry.json, 20 s. Only after a CAD change, needs the part cache
$PY -m pytest -q test_thumb_return.py     # 30 checks, 2 s
```
