// Fixed wiring from ../../../power/pins.csv. tests/test_control.py compares the two.
#pragma once
#include <cstdint>

enum class Role : uint8_t { Flex, Thumb, Spread };

struct Channel {
  const char* name;
  uint8_t gpio;
  uint8_t bank;  // 0 = A, 1 = B
  Role role;     // Spread = the four side supports that can hold an M3 lock screw
};

constexpr int N = 10;
constexpr Channel CH[N] = {
    {"index_flex", 32, 0, Role::Flex},    // two tendons through its equalizer
    {"middle_flex", 33, 1, Role::Flex},   // two tendons
    {"ring_flex", 25, 0, Role::Flex},     // two tendons
    {"little_flex", 26, 1, Role::Flex},   // two tendons
    {"thumb_flex", 27, 0, Role::Thumb},
    {"thumb_side", 18, 1, Role::Thumb},
    {"index_side", 23, 0, Role::Spread},
    {"middle_side", 22, 1, Role::Spread},
    {"ring_side", 21, 0, Role::Spread},
    {"little_side", 19, 1, Role::Spread},
};
constexpr int PIN_RUN_PERMIT = 16, PIN_RAIL_A = 34, PIN_RAIL_B = 35, PIN_NTC_1 = 36, PIN_NTC_2 = 39;
