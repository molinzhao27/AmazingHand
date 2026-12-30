#include "controller.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>

const char* name(State s) {
  static const char* const t[] = {"CHECK_OFF", "DISARMED", "ARMING", "WAIT_START", "SETTLING", "READY", "FAULT"};
  return t[int(s)];
}
const char* name(Fault f) {
  static const char* const t[] = {"NONE",        "EMERGENCY",  "RAIL_LOW",     "RAIL_HIGH", "RAILS_LIVE",
                                  "START_STUCK", "START_TIMEOUT", "HOST_QUIET", "HOLD_TIMEOUT", "OVER_TEMP",
                                  "LOOP_STALL",  "BAD_RESET",  "HARDWARE"};
  return t[int(f)];
}

uint8_t crc8(const char* s, unsigned n) {  // polynomial 0x07, start 0
  uint8_t c = 0;
  while (n--) {
    c ^= uint8_t(*s++);
    for (int k = 0; k < 8; k++) c = c & 0x80 ? uint8_t(c << 1) ^ 0x07 : uint8_t(c << 1);
  }
  return c;
}

static bool number(const char* s, uint32_t max, uint32_t& out) {
  uint64_t v = 0;
  if (!s || !*s || strlen(s) > 10) return false;
  for (; *s; s++) {
    if (*s < '0' || *s > '9') return false;
    v = v * 10 + unsigned(*s - '0');
  }
  out = uint32_t(v);
  return v <= max;
}

// ---- state changes
void Controller::begin(uint32_t ms, bool clean_reset, uint16_t session) {
  now_ = ms;
  session_ = session;
  enter(State::CheckOff);
  if (!clean_reset) fault(Fault::BadReset);
}

void Controller::enter(State s) {
  state_ = s;
  entered_ = now_;
  live_ = off_ = low_ = high_ = good_ = Since{};
  if (permit()) return;
  // Power is going off. Forget every enable, and refuse commands written before this moment.
  for (Drive& d : ch_) d.on = d.moving = false;
  dwell_[0] = dwell_[1] = 0;
  sim_[0] = sim_[1] = 0;  // dry run: the relay has opened
  session_++;
  seq_ = 0;
}

void Controller::fault(Fault f) {
  if (state_ == State::Fault && f != Fault::RailsLive) return;  // keep the first cause
  fault_ = f;
  enter(State::Fault);
}

void Controller::tick(const Inputs& in) {
  const uint32_t dt = in.ms - now_;
  now_ = in.ms;
  for (int b = 0; b < 2; b++) {
    rail_[b] = dry_ ? sim_[b] : in.rail_mv[b];
    ntc_[b] = in.ntc_mv[b];
  }
  if (permit() && dt > LOOP_GAP_MS) return fault(Fault::LoopStall);

  // Time away from rest is time under load, because the tension is not measured.
  for (int i = 0; i < N; i++) {
    Drive& d = ch_[i];
    const int64_t full = int64_t(HOLD_MS) * REST_RATIO;
    int64_t load = d.load + (d.on && !at_rest(i) ? int64_t(dt) * REST_RATIO : -int64_t(dt));
    d.load = int32_t(load < 0 ? 0 : load > full ? full : load);
    if (d.load == full) d.resting = true;
    if (d.load == 0) d.resting = false;
    if (d.on && d.resting && !at_rest(i)) return fault(Fault::HoldTimeout);
  }

  bool hot = false;
  for (int k = 0; k < 2; k++) hot |= trip_[k] && (ntc_[k] <= trip_[k] || ntc_[k] >= NTC_OPEN_MV);
  if (hot_.held(hot, now_, RAIL_TRIP_MS) && state_ != State::Fault) return fault(Fault::OverTemp);

  if (permit() && now_ - heard_ >= HOST_QUIET_MS) return fault(Fault::HostQuiet);

  const uint32_t age = now_ - entered_;
  const bool any_on = rail_[0] >= RAIL_OFF_MV || rail_[1] >= RAIL_OFF_MV;
  const bool any_low = rail_[0] < RAIL_LOW_MV || rail_[1] < RAIL_LOW_MV;
  const bool any_high = rail_[0] > RAIL_HIGH_MV || rail_[1] > RAIL_HIGH_MV;
  const bool live = live_.held(any_on, now_, RAIL_TRIP_MS);

  switch (state_) {
    case State::CheckOff:
      if (off_.held(!any_on, now_, OFF_CONFIRM_MS)) return enter(State::Disarmed);
      if (age >= OFF_LIMIT_MS) return fault(Fault::RailsLive);
      break;
    case State::Disarmed:
      if (live) return fault(Fault::RailsLive);
      break;
    case State::Arming:
      if (live) return fault(Fault::StartStuck);
      if (age >= START_STUCK_MS && !any_on) enter(State::WaitStart);
      break;
    case State::WaitStart:
      if (live) return enter(State::Settling);
      if (age >= START_LIMIT_MS) return fault(Fault::StartTimeout);
      break;
    case State::Settling:
      if (high_.held(any_high, now_, RAIL_TRIP_MS)) return fault(Fault::RailHigh);
      if (good_.held(!any_low && !any_high, now_, RAIL_SETTLE_MS)) return enter(State::Ready);
      if (age >= SETTLE_LIMIT_MS) return fault(Fault::RailLow);
      break;
    case State::Ready:
      if (high_.held(any_high, now_, RAIL_TRIP_MS)) return fault(Fault::RailHigh);
      if (low_.held(any_low, now_, RAIL_TRIP_MS)) return fault(Fault::RailLow);  // also the STOP button
      ramp(dt);
      break;
    case State::Fault:
      if (live && age >= OFF_LIMIT_MS && fault_ != Fault::RailsLive) fault(Fault::RailsLive);
      break;
  }
}

// ---- motion. No queue: a refused command is gone.
void Controller::occupy(uint8_t banks, uint32_t dwell) {
  for (int b = 0; b < 2; b++)
    if (banks >> b & 1) dwell_at_[b] = now_, dwell_[b] = dwell;
}

bool Controller::idle(uint8_t banks) const {
  for (int b = 0; b < 2; b++)
    if ((banks >> b & 1) && dwell_[b]) return false;
  for (const Drive& d : ch_)
    if (d.moving && (d.banks & banks)) return false;
  return true;
}

void Controller::ramp(uint32_t dt) {
  for (int b = 0; b < 2; b++)
    if (dwell_[b] && now_ - dwell_at_[b] >= dwell_[b]) dwell_[b] = 0;
  for (int i = 0; i < N; i++) {
    Drive& d = ch_[i];
    if (!d.moving) continue;
    const int32_t step = int32_t(lim_[i].us_per_s) * int32_t(dt), gap = d.target - d.pos;
    if (abs(gap) > step) {
      d.pos += gap > 0 ? step : -step;
    } else {
      d.pos = d.target;
      d.moving = false;
      occupy(d.banks, MOVE_DWELL_MS);
    }
  }
}

const char* Controller::enable(int i, const char* confirm) {
  const bool spread = CH[i].role == Role::Spread;
  if (!usable(lim_[i])) return "no not-calibrated";
  if (spread && !lim_[i].lock_removed) return "no spread-lock";
  if (strcmp(confirm, spread ? "unlocked" : "slack")) return spread ? "no say-unlocked" : "no say-slack";
  if (ch_[i].on) return "no already-on";
  if (!idle(3)) return "no busy";
  for (int k = 0; k < N; k++)
    if (ch_[k].on && !at_rest(k)) return "no hand-not-at-rest";
  ch_[i].on = true;
  ch_[i].pos = ch_[i].target = lim_[i].rest_us * 1000;
  occupy(3, ENABLE_DWELL_MS);  // one start at a time, both banks
  return "ok";
}

// Would every motor still get back to rest if motor `i` first went to `target`? Call only while idle.
// Returns run one at a time, each with its dwell, and all must end before the first motor's time runs out.
// That makes the answer hold for any order of opening, so the operator can free the thumb first if it is trapped.
bool Controller::can_return(int i, int32_t target) const {
  const auto step_ms = [&](int k, int32_t from, int32_t to) {
    const int32_t speed = lim_[k].us_per_s;  // also thousandths of a microsecond per ms
    return int64_t((abs(to - from) + speed - 1) / speed) + MOVE_DWELL_MS + RETURN_STEP_MS;
  };
  int64_t need = step_ms(i, ch_[i].pos, target) + RETURN_GUARD_MS, left = HOLD_MS;
  for (int k = 0; k < N; k++) {
    if (!ch_[k].on || (k != i && at_rest(k))) continue;
    need += step_ms(k, k == i ? target : ch_[k].pos, lim_[k].rest_us * 1000);
    const int64_t mine = HOLD_MS - (int64_t(ch_[k].load) + REST_RATIO - 1) / REST_RATIO;
    if (mine < left) left = mine;
  }
  return need <= left;
}

const char* Controller::move(int i, const char* to) {
  Drive& d = ch_[i];
  const Limit& l = lim_[i];
  const bool spread = CH[i].role == Role::Spread;
  uint32_t us = l.rest_us;
  if (strcmp(to, "rest") && !number(to, 20000, us)) return "no bad-number";
  if (!d.on) return "no not-enabled";
  if (us < l.min_us || us > l.max_us) return "no outside-limits";
  if (int32_t(us) * 1000 == d.pos && !d.moving) return "no already-there";
  if (spread)
    for (int k = 0; k < N; k++)
      if (CH[k].role != Role::Spread && ch_[k].on && !at_rest(k)) return "no grip-loaded";
  // Both regulators share one 5 A brick. At full hold two large starts
  // can require 5.4 A (estimate, G2RL relay). No current feedback can identify a light load.
  constexpr uint8_t banks = 3;  // reserve both through the post-move dwell
  if (!idle(banks)) return "no busy";
  if (d.resting && us != l.rest_us) return "no cooling";
  // A return to rest is never refused for time. Anything else must leave enough to open the whole hand.
  if (us != l.rest_us && !can_return(i, int32_t(us) * 1000)) return "no return-time";
  d.target = int32_t(us) * 1000;
  d.banks = banks;
  d.moving = true;
  return "ok";
}

// ---- text link: "<session> <seq> <verb> [a] [b]*<crc8 hex>"
const char* Controller::feed(char c) {
  if (c == '!') {
    len_ = 0;
    fault(Fault::Emergency);
    return "A 0 stopped";
  }
  if (c != '\n') {
    if (c != '\r' && len_ < sizeof buf_) buf_[len_++] = c;
    return nullptr;
  }
  const unsigned n = len_;
  len_ = 0;
  if (!n) return nullptr;
  if (n >= sizeof buf_) return "A 0 no too-long";
  buf_[n] = 0;
  return line();
}

const char* Controller::line() {
  char* star = strrchr(buf_, '*');
  char want[3];
  if (star) snprintf(want, sizeof want, "%02X", unsigned(crc8(buf_, unsigned(star - buf_))));
  if (!star || strcmp(star + 1, want)) return "A 0 no checksum";
  *star = 0;
  char* word[6] = {};
  int n = 0;
  char* save = nullptr;
  for (char* w = strtok_r(buf_, " ", &save); w && n < 6; w = strtok_r(nullptr, " ", &save)) word[n++] = w;
  uint32_t session, seq;
  if (n < 3 || n > 5 || !number(word[0], 0xFFFF, session) || !number(word[1], 0xFFFFFFFF, seq))
    return "A 0 no format";
  const char* result;
  if (session != session_ || seq <= seq_) {
    result = "no stale";
  } else {
    seq_ = seq;
    heard_ = now_;
    result = command(word[2], word[3], word[4]);
  }
  snprintf(reply_, sizeof reply_, "A %lu %s", static_cast<unsigned long>(seq), result);
  return reply_;
}

const char* Controller::command(char* verb, char* a, char* b) {
  const auto is = [&](const char* v, int args) { return !strcmp(verb, v) && (a != nullptr) + (b != nullptr) == args; };
  if (is("hb", 0)) return "ok";
  if (is("arm", 0)) {
    if (state_ != State::Disarmed) return "no wrong-state";
    bool any = false;
    for (const Limit& l : lim_) any |= usable(l);
    if (!any) return "no not-calibrated";
    fault_ = Fault::None;
    enter(State::Arming);
    return "ok";
  }
  if (is("disarm", 0)) {
    if (!permit()) return "no wrong-state";
    enter(State::CheckOff);
    return "ok";
  }
  if (is("reset", 0)) {
    if (state_ != State::Fault) return "no wrong-state";
    fault_ = Fault::None;
    enter(State::CheckOff);  // faults again if the cause is still there
    return "ok";
  }
  if (is("sim", 2)) {
    uint32_t mv[2];
    if (!dry_) return "no bench-build";
    if (state_ < State::WaitStart || state_ > State::Ready) return "no wrong-state";
    if (!number(a, 20000, mv[0]) || !number(b, 20000, mv[1])) return "no bad-number";
    sim_[0] = int32_t(mv[0]);
    sim_[1] = int32_t(mv[1]);
    return "ok";
  }
  if (is("enable", 2) || is("move", 2)) {
    if (state_ != State::Ready) return "no not-ready";
    for (int i = 0; i < N; i++)
      if (!strcmp(a, CH[i].name)) return *verb == 'e' ? enable(i, b) : move(i, b);
    return "no unknown-motor";
  }
  return "no unknown-command";
}

void Controller::status(char* out, unsigned size) const {
  int n = snprintf(out, size, "S %u %s %s MODE=%s PERMIT=%d A=%ld B=%ld NTC=%u,%u IDLE=%d%d US=", session_,
                   name(state_), name(fault_), dry_ ? "DRY" : "BENCH", permit(), long(rail_[0]), long(rail_[1]),
                   ntc_[0], ntc_[1], idle(1), idle(2));
  for (int i = 0; i < N && n > 0 && unsigned(n) < size; i++)
    n += snprintf(out + n, size - unsigned(n), i ? ",%u" : "%u", pulse_us(i));
  if (n > 0 && unsigned(n) < size) n += snprintf(out + n, size - unsigned(n), " HOLD_LEFT_S=");
  for (int i = 0; i < N && n > 0 && unsigned(n) < size; i++) {
    const long left = ch_[i].resting ? 0 : (HOLD_MS - ch_[i].load / REST_RATIO) / 1000;
    n += snprintf(out + n, size - unsigned(n), i ? ",%ld" : "%ld", left);
  }
}
