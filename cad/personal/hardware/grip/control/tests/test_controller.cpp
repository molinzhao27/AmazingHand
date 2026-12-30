// Runs the firmware's controller.cpp with a made-up clock, voltages and limits. No hardware.
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>

#include "controller.h"

static long long checks = 0;
#define CHECK(x)                                                        \
  do {                                                                  \
    checks++;                                                           \
    if (!(x)) printf("FAILED %s:%d  %s\n", __func__, __LINE__, #x), exit(1); \
  } while (0)

enum { INDEX, MIDDLE, RING, LITTLE, THUMB, THUMB_SIDE, INDEX_SIDE, MIDDLE_SIDE, RING_SIDE, LITTLE_SIDE };
constexpr Limit L = {1400, 1500, 1600, 200, true, false}, FREE = {1400, 1500, 1600, 200, true, true};
constexpr Limit LOCKED[N] = {L, L, L, L, L, L, L, L, L, L};
constexpr Limit OPEN[N] = {L, L, L, L, L, L, FREE, FREE, FREE, FREE};
constexpr uint16_t NO_NTC[2] = {0, 0}, NTC[2] = {900, 0};

struct Rig {
  const Limit (&lim)[N];
  Controller c;
  Inputs in = {};
  unsigned seq = 0;
  uint16_t session = 0;
  bool beat = true, relay_model = true;
  int max_moving = 0;
  uint32_t dt = 2;  // loop time in run()
  Rig(const Limit (&l)[N] = LOCKED, const uint16_t (&n)[2] = NO_NTC, uint32_t t0 = 0, bool clean = true)
      : lim(l), c(l, n, false) {
    in.ms = t0;
    in.ntc_mv[0] = 1600;
    c.begin(t0, clean, 77);
  }
  std::string raw(const std::string& body) {
    char tail[8];
    snprintf(tail, sizeof tail, "*%02X\n", unsigned(crc8(body.c_str(), unsigned(body.size()))));
    return bytes(body + tail);
  }
  std::string bytes(const std::string& s) {
    std::string out;
    for (char ch : s)
      if (const char* r = c.feed(ch)) out = r;
    return out;
  }
  std::string say(const std::string& cmd) {
    if (session != c.session()) session = c.session(), seq = 0;
    const std::string r = raw(std::to_string(session) + " " + std::to_string(++seq) + " " + cmd);
    return r.substr(r.find(' ', 2) + 1);  // "ok" or "no reason"
  }
  void step(uint32_t dt = 2) {
    uint16_t before[N];
    const bool was = c.state() == State::Ready;
    for (int i = 0; i < N; i++) before[i] = c.pulse_us(i);
    in.ms += dt;
    if (relay_model && !c.permit()) in.rail_mv[0] = in.rail_mv[1] = 0;
    c.tick(in);
    // Invariants on every single step of every test.
    int moved[2] = {};
    for (int i = 0; i < N; i++) {
      const uint16_t us = c.pulse_us(i);
      CHECK(us == 0 || (c.permit() && c.state() == State::Ready && us >= 1400 && us <= 1600));
      if (was && before[i] && us && us != before[i]) moved[CH[i].bank]++;
    }
    CHECK(moved[0] <= 1 && moved[1] <= 1);
    bool spread_moved = false, loaded = false;
    for (int i = 0; i < N; i++) {
      const uint16_t us = c.pulse_us(i);
      if (CH[i].role != Role::Spread) {
        loaded |= us && us != 1500;
      } else {
        spread_moved |= was && before[i] && us && us != before[i];
        CHECK(!us || lim[i].lock_removed);
      }
    }
    CHECK(!(spread_moved && loaded));
    CHECK(moved[0] + moved[1] <= 1);
    if (moved[0] + moved[1] > max_moving) max_moving = moved[0] + moved[1];
  }
  void run(uint32_t ms) {
    for (uint32_t t = 0; t < ms; t += dt) {
      if (beat && t % 100 == 0) say("hb");
      step(dt);
    }
  }
  void volts(int a, int b) { in.rail_mv[0] = a, in.rail_mv[1] = b; }
  void ready(uint32_t rest = 91000) {
    run(rest);
    CHECK(c.state() == State::Disarmed);
    CHECK(say("arm") == "ok");
    run(1100);
    CHECK(c.state() == State::WaitStart);
    volts(5500, 5500);
    run(700);
    CHECK(c.state() == State::Ready);
  }
  std::string on(int i) {
    const std::string r = say(std::string("enable ") + CH[i].name + (CH[i].role == Role::Spread ? " unlocked" : " slack"));
    run(1510);
    return r;
  }
  std::string move(int i, const char* to) { return say(std::string("move ") + CH[i].name + " " + to); }
  bool dead(Fault f) {
    for (int i = 0; i < N; i++)
      if (c.pulse_us(i)) return false;
    return !c.permit() && c.state() == State::Fault && c.why() == f;
  }
};

static void boot_is_silent() {
  Rig r;
  CHECK(!r.c.permit() && r.c.state() == State::CheckOff);
  CHECK(r.say("arm") == "no wrong-state");  // still proving the banks are off
  r.run(60000);
  CHECK(r.c.state() == State::Disarmed && !r.c.permit());
  CHECK(r.say("enable index_flex slack") == "no not-ready");
  CHECK(r.say("move index_flex 1500") == "no not-ready");
}
static void shipped_table_refuses_everything() {
  static_assert(!table_ok(LIMITS), "the shipped table must not build for the bench");
  for (const Limit& l : LIMITS) CHECK(empty(l));
  CHECK(!NTC_TRIP_MV[0] && !NTC_TRIP_MV[1]);
  Rig r(LIMITS);
  r.run(200);
  CHECK(r.say("arm") == "no not-calibrated" && !r.c.permit());
}
static void table_rules() {
  static_assert(table_ok(LOCKED) && table_ok(OPEN), "");
  constexpr Limit one[N] = {L};
  static_assert(table_ok(one), "one calibrated motor is enough");
  constexpr Limit unchecked[N] = {{1400, 1500, 1600, 200, false, false}};
  constexpr Limit swapped[N] = {{1600, 1500, 1400, 200, true, false}};
  constexpr Limit outside[N] = {{1400, 1500, 2600, 200, true, false}};
  constexpr Limit no_speed[N] = {{1400, 1500, 1600, 0, true, false}};
  constexpr Limit wrong_row[N] = {{1400, 1500, 1600, 200, true, true}};
  static_assert(!table_ok(unchecked) && !table_ok(swapped) && !table_ok(outside), "");
  static_assert(!table_ok(no_speed) && !table_ok(wrong_row), "");
  Rig r(one);
  r.ready();
  CHECK(r.on(MIDDLE) == "no not-calibrated" && r.c.pulse_us(MIDDLE) == 0);
  CHECK(r.on(INDEX) == "ok");
}
static void welded_relay() {
  Rig r;
  r.relay_model = false;
  r.volts(5500, 0);  // one bank is enough
  r.run(3010);
  CHECK(r.dead(Fault::RailsLive));
  CHECK(r.say("arm") == "no wrong-state");
  CHECK(r.say("reset") == "ok");
  r.run(3010);
  CHECK(r.dead(Fault::RailsLive));  // reset cannot hide it
  Rig later;
  later.relay_model = false;
  later.run(500);
  later.volts(0, 1200);
  later.run(30);
  CHECK(later.dead(Fault::RailsLive));  // comes on while disarmed
  Rig running;
  running.ready();
  running.relay_model = false;
  running.bytes("!");
  running.run(2900);
  CHECK(running.dead(Fault::Emergency));
  running.run(200);
  CHECK(running.dead(Fault::RailsLive));  // the relay did not open after a stop
}
static void start_stuck_and_start_timeout() {
  Rig r;
  r.run(200);
  r.say("arm");
  r.run(400);
  CHECK(r.c.permit() && r.c.state() == State::Arming);
  r.volts(5500, 0);
  r.run(30);
  CHECK(r.dead(Fault::StartStuck));
  Rig t;
  t.run(200);
  t.say("arm");
  t.run(30900);
  CHECK(t.c.state() == State::WaitStart);
  t.run(200);
  CHECK(t.dead(Fault::StartTimeout));
}
static void settling() {
  Rig r;
  r.run(200);
  r.say("arm");
  r.run(1100);
  r.volts(5500, 4000);  // B sags
  r.run(1000);
  CHECK(r.c.state() == State::Settling);
  CHECK(r.say("enable index_flex slack") == "no not-ready");
  r.volts(5500, 5500);
  r.run(480);
  CHECK(r.c.state() == State::Settling);
  r.run(40);
  CHECK(r.c.state() == State::Ready);
  Rig slow;
  slow.run(200);
  slow.say("arm");
  slow.run(1100);
  slow.volts(5500, 4000);
  slow.run(2100);
  CHECK(slow.dead(Fault::RailLow));
  Rig high;
  high.run(200);
  high.say("arm");
  high.run(1100);
  high.volts(12000, 5500);
  high.run(50);
  CHECK(high.dead(Fault::RailHigh));
}
static void rail_trips() {
  for (int bank = 0; bank < 2; bank++)
    for (int bad : {0, 4599, 6001, 12360}) {
      Rig r;
      r.ready();
      r.on(INDEX);
      r.in.rail_mv[bank] = bad;
      r.run(18);
      CHECK(r.c.state() == State::Ready);  // shorter than 20 ms
      r.in.rail_mv[bank] = 5500;
      r.run(10);
      r.in.rail_mv[bank] = bad;
      r.run(18);
      CHECK(r.c.state() == State::Ready);  // the count started again
      r.run(6);
      CHECK(r.dead(bad < 5000 ? Fault::RailLow : Fault::RailHigh));
    }
  Rig edge;
  edge.ready();
  edge.volts(4600, 6000);
  edge.run(1000);
  CHECK(edge.c.state() == State::Ready);
}
static void quiet_host() {
  for (int phase = 0; phase < 3; phase++) {
    Rig r;
    if (phase == 2) r.ready();
    else r.run(200), r.say("arm"), r.run(phase ? 1100 : 0);
    CHECK(r.c.permit());
    r.say("hb");
    r.beat = false;
    r.run(498);
    CHECK(r.c.permit());
    r.raw("1 1 hb");  // wrong session does not count as contact
    r.bytes("garbage\n");
    r.run(4);
    CHECK(r.dead(Fault::HostQuiet));
  }
}
static void old_commands_die_with_the_session() {
  Rig r;
  r.ready();
  const std::string s = std::to_string(r.c.session());
  CHECK(r.on(INDEX) == "ok");
  CHECK(r.raw(s + " 100000 move index_flex 1510") == "A 100000 ok");
  CHECK(r.raw(s + " 100000 move index_flex 1510") == "A 100000 no stale");  // replay
  CHECK(r.raw(s + " 5 hb") == "A 5 no stale");
  r.bytes("!");
  CHECK(r.raw(s + " 100001 reset") == "A 100001 no stale");
  CHECK(r.dead(Fault::Emergency));
}
static void emergency_everywhere() {
  Rig r;
  r.bytes("77 3 mov!");
  CHECK(r.dead(Fault::Emergency));  // before boot checks end, and in the middle of a line
  r.run(60000);
  CHECK(r.dead(Fault::Emergency));  // never clears itself
  CHECK(r.say("arm") == "no wrong-state");
  CHECK(r.say("reset") == "ok");
  r.run(200);
  CHECK(r.c.state() == State::Disarmed && !r.c.permit());  // reset alone gives no power
  Rig m;
  m.ready();
  m.on(INDEX);
  m.move(INDEX, "1600");
  m.run(100);
  m.bytes("!");
  CHECK(m.dead(Fault::Emergency));  // before the next tick
  CHECK(m.say("reset") == "ok");
  m.run(200);
  CHECK(m.say("arm") == "ok");
  m.run(1100);
  m.volts(5500, 5500);
  m.run(600);
  CHECK(m.c.state() == State::Ready && m.c.pulse_us(INDEX) == 0);  // enables are forgotten
  CHECK(m.move(INDEX, "1500") == "no not-enabled");
}
static void first_fault_is_kept() {
  Rig r;
  r.ready();
  r.volts(0, 0);
  r.run(30);
  CHECK(r.dead(Fault::RailLow));
  r.bytes("!");
  CHECK(r.dead(Fault::RailLow));
}
static void bad_reset_latches() {
  Rig r(LOCKED, NO_NTC, 0, false);
  r.run(5000);
  CHECK(r.dead(Fault::BadReset));
}
static void loop_stall() {
  Rig r;
  r.ready();
  r.step(50);
  CHECK(r.c.state() == State::Ready);
  r.step(51);
  CHECK(r.dead(Fault::LoopStall));
}
static void starts_one_at_a_time() {
  Rig r;
  r.ready();
  CHECK(r.say("enable index_flex") == "no unknown-command");
  CHECK(r.say("enable index_flex yes") == "no say-slack");
  CHECK(r.say("enable index_flex slack") == "ok");
  CHECK(r.c.pulse_us(INDEX) == 1500);
  CHECK(r.say("enable middle_flex slack") == "no busy");  // even on the other bank
  CHECK(r.move(INDEX, "1520") == "no busy");
  r.run(1480);
  CHECK(r.say("enable middle_flex slack") == "no busy");
  r.run(30);
  CHECK(r.say("enable index_flex slack") == "no already-on");
  CHECK(r.on(MIDDLE) == "ok");
  CHECK(r.move(INDEX, "1520") == "ok");
  r.run(700);
  CHECK(r.on(RING) == "no hand-not-at-rest");
}
static void one_move_across_both_banks() {
  Rig r;
  r.ready();
  for (int i : {INDEX, MIDDLE, RING}) CHECK(r.on(i) == "ok");
  CHECK(r.move(INDEX, "1600") == "ok");   // bank A, 500 ms at 200 us/s
  CHECK(r.move(RING, "1600") == "no busy");  // bank A
  CHECK(r.move(MIDDLE, "1600") == "no busy");  // bank B shares the same source
  CHECK(r.move(INDEX, "rest") == "no busy");
  r.run(100);
  CHECK(r.c.pulse_us(INDEX) == 1520);  // speed is limited
  CHECK(r.max_moving == 1);
  CHECK(r.c.pulse_us(MIDDLE) == 1500);
  r.run(410);
  CHECK(r.c.pulse_us(INDEX) == 1600 && r.move(RING, "1600") == "no busy");  // dwell
  r.run(480);
  CHECK(r.move(MIDDLE, "1600") == "no busy");  // dwell applies on B as well
  CHECK(r.move(RING, "1600") == "no busy");
  r.run(20);
  CHECK(r.c.pulse_us(RING) == 1500);  // refused commands were not queued
  CHECK(r.c.pulse_us(MIDDLE) == 1500);
  CHECK(r.move(MIDDLE, "1600") == "ok");
  CHECK(r.move(RING, "1600") == "no busy");
  r.run(1020);
  CHECK(r.move(RING, "1600") == "ok");
}
static void limits_and_numbers() {
  Rig r;
  r.ready();
  CHECK(r.move(INDEX, "1500") == "no not-enabled");
  r.on(INDEX);
  CHECK(r.move(INDEX, "1399") == "no outside-limits" && r.move(INDEX, "1601") == "no outside-limits");
  for (const char* bad : {"-1500", "+1500", "1500.0", "0x5DC", "99999", "4294968796", "nan", "15a"})
    CHECK(r.move(INDEX, bad) == "no bad-number");
  CHECK(r.move(INDEX, "1500") == "no already-there");
  CHECK(r.say("move bottle 1500") == "no unknown-motor");
  for (const char* v : {"grip", "bottle", "lift", "sim 5500 5500", "arm now", "HB"})
    CHECK(r.say(v).compare(0, 3, "no ") == 0);
  CHECK(r.c.pulse_us(INDEX) == 1500);
}
static void damaged_lines() {
  Rig r;
  r.ready();
  r.on(INDEX);
  const std::string s = std::to_string(r.c.session());
  CHECK(r.bytes(s + " 900000 move index_flex 1550*00\n") == "A 0 no checksum");
  CHECK(r.bytes(s + " 900000 move index_flex 1550\n") == "A 0 no checksum");
  CHECK(r.bytes(std::string(500, 'x') + "\n") == "A 0 no too-long");
  CHECK(r.raw("hb") == "A 0 no format" && r.raw("") == "A 0 no format" && r.raw("a b c d e f g") == "A 0 no format");
  r.run(200);
  CHECK(r.c.pulse_us(INDEX) == 1500 && r.c.state() == State::Ready);
}
static void hold_limit_and_rest() {
  Rig fresh;
  fresh.ready(200);  // no 90 s wait after a reset
  CHECK(fresh.on(INDEX) == "ok" && fresh.move(INDEX, "1510") == "no cooling");
  Rig r;
  r.ready();
  r.on(INDEX);
  CHECK(r.move(INDEX, "1600") == "ok");
  r.run(29900);
  CHECK(r.c.state() == State::Ready);
  r.run(200);
  CHECK(r.dead(Fault::HoldTimeout));
  r.say("reset");
  r.ready(200);
  r.on(INDEX);
  r.run(80000);
  CHECK(r.move(INDEX, "1600") == "no cooling");  // a new arm does not skip the rest
  r.run(8000);
  CHECK(r.move(INDEX, "1600") == "ok");
}
constexpr Limit SLOW = {1400, 1500, 1600, 20, true, false};  // 5 s from rest to either end
constexpr Limit SLOWS[N] = {SLOW, SLOW, SLOW, SLOW, SLOW, SLOW, SLOW, SLOW, SLOW, SLOW};
static void loading_leaves_time_to_open() {
  for (bool last_first : {false, true}) {  // open in either order
    Rig r(SLOWS);
    r.ready();
    for (int i = INDEX; i <= THUMB_SIDE; i++) CHECK(r.on(i) == "ok");
    CHECK(r.move(INDEX, "1600") == "ok");
    r.run(5510);
    CHECK(r.move(MIDDLE, "1600") == "ok");
    r.run(5510);
    // 11 s used. A third would need 4 more steps of about 5.65 s.
    CHECK(r.move(RING, "1600") == "no return-time");
    r.run(100);
    CHECK(r.c.pulse_us(RING) == 1500);  // refused before any motion, and not queued
    CHECK(r.move(INDEX, "1400") == "no return-time");
    CHECK(r.move(last_first ? MIDDLE : INDEX, "rest") == "ok");
    r.run(5600);
    CHECK(r.move(last_first ? INDEX : MIDDLE, "1500") == "ok");  // the rest pulse as a number is a return too
    r.run(5600);
    CHECK(r.c.state() == State::Ready && r.c.pulse_us(INDEX) == 1500 && r.c.pulse_us(MIDDLE) == 1500);
  }
  Rig late(SLOWS);  // held too long: the return is still accepted, and the 30 s cutoff still acts
  late.ready();
  late.on(INDEX);
  CHECK(late.move(INDEX, "1600") == "ok");
  late.run(26000);
  CHECK(late.move(INDEX, "1599") == "no return-time");
  CHECK(late.move(INDEX, "rest") == "ok");
  late.run(4200);
  CHECK(late.dead(Fault::HoldTimeout));
}
static void any_accepted_load_can_open_in_any_order() {
  // Worst allowed loop (50 ms), random speeds, random opening order. Only the promptness of the operator is assumed.
  std::mt19937 rng(30);
  const auto pick = [&](int n) { return int(rng() % unsigned(n)); };
  int opened = 0, refused = 0;
  size_t most = 0;
  for (int round = 0; round < 3000; round++) {
    Limit lim[N];
    for (int i = 0; i < N; i++) lim[i] = {1400, 1500, 1600, uint16_t(15 + pick(60)), true, CH[i].role == Role::Spread};
    Rig r(lim);
    r.dt = LOOP_GAP_MS;
    const auto wait = [&](int steps) { r.run(uint32_t(steps) * LOOP_GAP_MS); };
    const auto send = [&](int i, const std::string& to, const char* until = "no busy") {  // as a script does
      std::string s;
      for (int k = 0; k < 400 && ((s = r.move(i, to.c_str())) == "no busy" || s == until); k++) wait(1);
      return s;
    };
    r.ready();
    for (int i = 0; i < N; i++) CHECK(r.on(i) == "ok");
    bool prompt = true;
    for (int k = 0; k < 12; k++) {
      const int to = 1400 + pick(201);
      const std::string s = send(pick(N), std::to_string(to));
      if (s == "ok" && to != 1500) prompt = true;  // 1500 is a return, accepted without a time check
      if (s == "no return-time") { refused++; break; }
      if (pick(5) == 0) wait(20 + pick(80)), prompt = false;  // a hold may use up the time, so the promise lapses
      if (r.c.state() != State::Ready) break;
    }
    if (!prompt) continue;
    std::string order = "012345";
    std::shuffle(order.begin(), order.end(), rng);
    std::string side = "6789";
    std::shuffle(side.begin(), side.end(), rng);
    size_t away = 0;
    for (char ch : order + side) {  // spreads cannot move until the grip is open
      const std::string s = send(ch - '0', "rest", "no grip-loaded");
      CHECK(s == "ok" || s == "no already-there");
      away += s == "ok";
    }
    wait(200);
    CHECK(r.c.state() == State::Ready);
    for (int i = 0; i < N; i++) CHECK(r.c.pulse_us(i) == 1500);
    opened++;
    if (away > most) most = away;
  }
  printf("    %d hands opened in time, %d loads refused, up to %zu motors away\n", opened, refused, most);
  CHECK(opened > 1000 && refused > 1000 && most >= 5);
}
static void spread_locked_by_default() {
  Rig r;  // calibrated, but no lock_removed
  r.ready();
  for (int i : {INDEX_SIDE, MIDDLE_SIDE, RING_SIDE, LITTLE_SIDE}) {
    CHECK(r.on(i) == "no spread-lock" && r.c.pulse_us(i) == 0);
    CHECK(r.move(i, "1500") == "no not-enabled");
  }
  CHECK(r.on(THUMB_SIDE) == "ok");  // not one of the four
}
static void spread_needs_words_and_an_unloaded_hand() {
  Rig r(OPEN);
  r.ready();
  CHECK(r.say("enable index_side slack") == "no say-unlocked");
  CHECK(r.on(INDEX_SIDE) == "ok" && r.on(INDEX) == "ok" && r.on(MIDDLE) == "ok" && r.on(THUMB_SIDE) == "ok");
  for (int g : {INDEX, MIDDLE, THUMB_SIDE}) {
    CHECK(r.move(g, "1520") == "ok");
    CHECK(r.move(INDEX_SIDE, "1520") == "no grip-loaded");  // while closing
    r.run(700);
    CHECK(r.move(INDEX_SIDE, "1520") == "no grip-loaded");  // while holding, dwell over
    CHECK(r.on(MIDDLE_SIDE) == "no hand-not-at-rest");
    CHECK(r.move(g, "rest") == "ok");
    r.run(50);
    CHECK(r.move(INDEX_SIDE, "1520") == "no grip-loaded");  // while opening
    r.run(700);
  }
  CHECK(r.move(INDEX_SIDE, "1520") == "ok");
  CHECK(r.move(INDEX, "1520") == "no busy" && r.move(MIDDLE, "1520") == "no busy");  // both banks wait
  r.run(700);
  CHECK(r.move(MIDDLE, "1520") == "ok");
  r.bytes("!");
  r.say("reset");
  r.ready(200);
  CHECK(r.move(INDEX_SIDE, "1500") == "no not-enabled");  // must be confirmed again
}
static void temperature() {
  for (int mv : {900, 0, 2450, 3300}) {  // hot, shorted, unplugged
    Rig r(LOCKED, NTC);
    r.ready();
    r.in.ntc_mv[0] = uint16_t(mv);
    r.run(30);
    CHECK(r.dead(Fault::OverTemp));
    r.say("reset");
    r.run(200);
    CHECK(r.dead(Fault::OverTemp));
  }
  Rig none;  // not fitted: readings are ignored
  none.ready();
  none.in.ntc_mv[0] = 0;
  none.run(100);
  CHECK(none.c.state() == State::Ready);
}
static void disarm() {
  Rig r;
  r.ready();
  r.on(INDEX);
  CHECK(r.say("disarm") == "ok" && !r.c.permit() && r.c.pulse_us(INDEX) == 0);
  r.run(200);
  CHECK(r.c.state() == State::Disarmed);
}
static void clock_wrap() {
  Rig r(LOCKED, NO_NTC, 0xFFFFFFFF - 93500);  // wraps during the run
  r.ready();
  CHECK(r.on(INDEX) == "ok" && r.move(INDEX, "1600") == "ok");
  r.run(5000);
  CHECK(r.c.state() == State::Ready && r.c.pulse_us(INDEX) == 1600 && r.in.ms < 0x7FFFFFFF);
}
static void longest_status_fits() {
  Rig r;
  r.ready();
  char full[400], s[240];
  for (int i : {INDEX, MIDDLE}) r.on(i);
  r.volts(20000, 20000);
  r.c.status(full, sizeof full);
  r.c.status(s, sizeof s);
  CHECK(!strcmp(full, s) && strlen(s) < 200);
}
static void random_abuse() {  // the invariants in step() are the test
  std::mt19937 rng(20261229);
  const auto pick = [&](int n) { return int(rng() % unsigned(n)); };
  int readies = 0, moves = 0;
  for (int round = 0; round < 120; round++) {
    Rig r(round % 2 ? OPEN : LOCKED);
    r.run(91000);
    for (int k = 0; k < 400; k++) {
      const int i = pick(N);
      if (pick(3)) {  // mostly make progress, otherwise few steps would reach READY
        if (r.c.state() == State::Fault) r.say("reset");
        if (r.c.state() == State::Disarmed) r.say("arm");
        if (r.c.state() == State::WaitStart) r.volts(5500, 5500);
      }
      switch (pick(12)) {
        case 0: r.say("arm"); break;
        case 1: r.say("reset"); break;
        case 2: if (!pick(20)) r.bytes("!"); break;
        case 3: if (r.c.state() == State::WaitStart) r.volts(5500, 5500); break;
        case 4: if (!pick(15)) r.volts(pick(14000), pick(14000)); break;
        case 5: if (!pick(20)) r.say("disarm"); break;
        case 6: if (!pick(8)) r.bytes(std::string(size_t(pick(90)), char(32 + pick(90)))); break;
        case 7: case 8: r.say(std::string("enable ") + CH[i].name + (CH[i].role == Role::Spread ? " unlocked" : " slack")); break;
        case 9: r.move(i, "rest"); break;
        default: moves += r.move(i, std::to_string(1390 + pick(220)).c_str()) == "ok";
      }
      readies += r.c.state() == State::Ready;
      r.run(uint32_t(2 + pick(900)));
    }
  }
  printf("    %d of 48000 random steps in READY, %d moves accepted\n", readies, moves);
  CHECK(readies > 5000 && moves > 500);
}

int main() {
#define RUN(f) f(), printf("ok  %s\n", #f)
  RUN(boot_is_silent); RUN(shipped_table_refuses_everything); RUN(table_rules); RUN(welded_relay);
  RUN(start_stuck_and_start_timeout); RUN(settling); RUN(rail_trips); RUN(quiet_host);
  RUN(old_commands_die_with_the_session); RUN(emergency_everywhere); RUN(first_fault_is_kept);
  RUN(bad_reset_latches); RUN(loop_stall); RUN(starts_one_at_a_time); RUN(one_move_across_both_banks);
  RUN(limits_and_numbers); RUN(damaged_lines); RUN(hold_limit_and_rest); RUN(loading_leaves_time_to_open);
  RUN(any_accepted_load_can_open_in_any_order); RUN(spread_locked_by_default);
  RUN(spread_needs_words_and_an_unloaded_hand); RUN(temperature); RUN(disarm); RUN(clock_wrap);
  RUN(longest_status_fits); RUN(random_abuse);
  printf("%lld checks passed\n", checks);
}
