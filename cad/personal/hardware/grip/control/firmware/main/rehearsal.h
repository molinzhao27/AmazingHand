// Made-up numbers for DRY-RUN and the desktop simulator only. Not a calibration. Never copy into calibration.h.
#pragma once
#include "calibration.h"
#if HAND_BENCH
#error "rehearsal numbers must not be in a live build"
#endif
constexpr Limit PRETEND = {1400, 1500, 1600, 200, true, false};
// lock_removed stays false, so the four spread motors are refused here too.
constexpr Limit REHEARSAL[N] = {PRETEND, PRETEND, PRETEND, PRETEND, PRETEND,
                                PRETEND, PRETEND, PRETEND, PRETEND, PRETEND};
