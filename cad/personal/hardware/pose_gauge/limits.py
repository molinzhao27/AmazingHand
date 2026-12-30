"""Where a reading counts as an obvious problem. Judgement calls for a first hand test, not measured limits."""

STOP_N = 8.0  # on the bend line; the plan needs 4.8 at full curl
TRAVEL_MM = 1.5  # all three joints 6 deg off
ZERO_MM = 0.5  # all of it at the knuckle would be about 6 deg
EASE_SHARE = 0.5  # easing pull / pulling pull at the same flag position
REST_DEG = (5.0, 5.0, 8.0)  # knuckle, middle, tip; the short tip link reads less exactly
LAG_DEG = 10.0
TURN_DEG = 15.0
GLOVE_MM = 1.0
AIM_MM = 1.0  # knuckle pin to the crossing in a photo
