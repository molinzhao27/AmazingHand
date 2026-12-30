// The whole decision logic. No hardware calls and no clock, so the host tests run this exact code.
#pragma once
#include "calibration.h"

// Values marked * come from ../../../power/README.md. The rest are first guesses to confirm on the bench.
constexpr int32_t RAIL_LOW_MV = 4600, RAIL_HIGH_MV = 6000;  // *
constexpr int32_t RAIL_OFF_MV = 1000;        // "near zero". 233 mV at the pin, inside the ADC's usable range
constexpr uint32_t RAIL_TRIP_MS = 20;        // *
constexpr uint32_t RAIL_SETTLE_MS = 500;     // *
constexpr uint32_t SETTLE_LIMIT_MS = 2000;
constexpr uint32_t OFF_CONFIRM_MS = 100, OFF_LIMIT_MS = 3000;
constexpr uint32_t START_STUCK_MS = 1000;    // *
constexpr uint32_t START_LIMIT_MS = 30000;
constexpr uint32_t HOST_QUIET_MS = 500;      // *
constexpr uint32_t LOOP_GAP_MS = 50;
constexpr uint32_t MOVE_DWELL_MS = 500, ENABLE_DWELL_MS = 1500;
constexpr int32_t HOLD_MS = 30000;           // * then 90 s of rest, so rest recovers at a third of the rate
constexpr int32_t REST_RATIO = 3;
// Used only to refuse a loading move that leaves too little of HOLD_MS to open again. They never lengthen anything.
constexpr uint32_t RETURN_STEP_MS = 150;     // per move: two late loops of LOOP_GAP_MS, plus the next command's trip
constexpr uint32_t RETURN_GUARD_MS = 1000;   // once, on top
constexpr uint16_t NTC_OPEN_MV = 2450;       // unplugged sensor, or outside the ADC range

enum class State : uint8_t { CheckOff, Disarmed, Arming, WaitStart, Settling, Ready, Fault };
enum class Fault : uint8_t {
  None, Emergency, RailLow, RailHigh, RailsLive, StartStuck, StartTimeout, HostQuiet, HoldTimeout, OverTemp,
  LoopStall, BadReset, Hardware
};
const char* name(State);
const char* name(Fault);

struct Inputs {
  uint32_t ms;
  int32_t rail_mv[2];
  uint16_t ntc_mv[2];
};

class Controller {
 public:
  // dry: rails come from the `sim` command and no real input is used.
  Controller(const Limit (&limits)[N], const uint16_t (&ntc_trip_mv)[2], bool dry)
      : lim_(limits), trip_(ntc_trip_mv), dry_(dry) {}

  void begin(uint32_t ms, bool clean_reset, uint16_t session);  // a random session number
  void tick(const Inputs&);
  const char* feed(char c);  // a reply line, or nullptr. '!' anywhere is an emergency stop
  void fault(Fault);

  // The only two outputs. Both are derived from the state, so no path can leave one on by itself.
  bool permit() const { return state_ >= State::Arming && state_ <= State::Ready; }
  uint16_t pulse_us(int i) const { return state_ == State::Ready && ch_[i].on ? ch_[i].pos / 1000 : 0; }

  State state() const { return state_; }
  Fault why() const { return fault_; }
  uint16_t session() const { return session_; }
  void status(char* out, unsigned size) const;

 private:
  struct Drive {
    bool on = false, moving = false, resting = true;
    uint8_t banks = 0;              // banks this move occupies
    int32_t pos = 0, target = 0;    // thousandths of a microsecond. Commanded, never measured
    int32_t load = HOLD_MS * REST_RATIO;  // a reset forgets history, so assume a full rest is owed
  };
  struct Since {  // true once `cond` has held without a break for `ms`
    bool on = false;
    uint32_t t = 0;
    bool held(bool cond, uint32_t now, uint32_t ms) {
      if (!cond) return on = false;
      if (!on) on = true, t = now;
      return now - t >= ms;
    }
  };

  void enter(State);
  void occupy(uint8_t banks, uint32_t dwell);
  void ramp(uint32_t dt);
  bool idle(uint8_t banks) const;
  bool at_rest(int i) const { return ch_[i].pos == lim_[i].rest_us * 1000 && !ch_[i].moving; }
  bool can_return(int i, int32_t target) const;
  const char* line();
  const char* command(char* verb, char* a, char* b);
  const char* enable(int i, const char* confirm);
  const char* move(int i, const char* to);

  const Limit (&lim_)[N];
  const uint16_t (&trip_)[2];
  const bool dry_;
  uint16_t session_ = 0;
  State state_ = State::CheckOff;
  Fault fault_ = Fault::None;
  uint32_t now_ = 0, entered_ = 0, heard_ = 0, seq_ = 0;
  Drive ch_[N];
  uint32_t dwell_at_[2] = {}, dwell_[2] = {};
  int32_t rail_[2] = {}, sim_[2] = {};
  uint16_t ntc_[2] = {};
  Since live_, off_, low_, high_, good_, hot_;
  char buf_[64], reply_[64];
  unsigned len_ = 0;
};

uint8_t crc8(const char* s, unsigned n);
