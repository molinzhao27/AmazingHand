// CALIBRATION TABLE. Nothing here has been measured, so every row is empty and every motor is refused.
//
// Fill a row only from a bench test of that one servo on that one lane, then set `checked`.
// Order is min, rest, max in microseconds, then speed in microseconds per second.
//   rest   the line is slack here. This is the servo's first and full-speed move when enabled.
//   min/max  no line, stop or break link is loaded beyond the approved force anywhere between them.
//   lock_removed  the four *_side rows only. True once the M3 spread lock screw is out AND the finger
//                 has been moved through min..max by hand. Leave it false whenever a lock may be fitted.
#pragma once
#include "channels.h"

struct Limit {
  uint16_t min_us, rest_us, max_us, us_per_s;
  bool checked, lock_removed;
};

constexpr Limit UNSET = {0, 0, 0, 0, false, false};

constexpr Limit LIMITS[N] = {
    /* index_flex  */ UNSET,
    /* middle_flex */ UNSET,
    /* ring_flex   */ UNSET,
    /* little_flex */ UNSET,
    /* thumb_flex  */ UNSET,
    /* thumb_side  */ UNSET,
    /* index_side  */ UNSET,
    /* middle_side */ UNSET,
    /* ring_side   */ UNSET,
    /* little_side */ UNSET,
};

// Optional thermistors. 0 = not fitted. Otherwise the pin voltage in mV, measured with that sensor at 55 C.
constexpr uint16_t NTC_TRIP_MV[2] = {0, 0};

// ---- checks, not calibration. 500 to 2500 us only catches typing errors. It is not a safe range.
constexpr bool usable(const Limit& l) {
  return l.checked && l.min_us >= 500 && l.min_us <= l.rest_us && l.rest_us <= l.max_us && l.max_us <= 2500 &&
         l.us_per_s > 0;
}
constexpr bool empty(const Limit& l) {
  return !l.checked && !l.lock_removed && !l.min_us && !l.rest_us && !l.max_us && !l.us_per_s;
}
constexpr bool table_ok(const Limit (&t)[N]) {
  int ready = 0;
  for (int i = 0; i < N; i++) {
    if (!usable(t[i]) && !empty(t[i])) return false;
    if (t[i].lock_removed && CH[i].role != Role::Spread) return false;
    ready += usable(t[i]);
  }
  return ready > 0;
}
