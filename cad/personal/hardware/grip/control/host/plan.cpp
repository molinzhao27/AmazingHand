// Times a sequence on the real controller.cpp with a made-up clock. Moves nothing. Used by ../plan.py.
//   plan SPEED GAP_MS < sequence     lines are "motor pulse", "motor rest", or one "hold"
// SPEED is us/s for every motor, GAP_MS the operator's delay before each command (0 = script).
// The limits are invented and wide open. Never copy them into calibration.h.
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <string>
#include <utility>
#include <vector>

#include "controller.h"

static Limit wide[N];
static constexpr uint16_t NO_NTC[2] = {0, 0};
using Sequence = std::vector<std::pair<std::string, std::string>>;

struct Run {
  Controller c{wide, NO_NTC, true};
  Inputs in = {};
  unsigned seq = 0;
  uint16_t session = 0;
  std::string say(const std::string& cmd) {
    if (session != c.session()) session = c.session(), seq = 0;
    const std::string body = std::to_string(session) + " " + std::to_string(++seq) + " " + cmd;
    char tail[8];
    snprintf(tail, sizeof tail, "*%02X\n", unsigned(crc8(body.c_str(), unsigned(body.size()))));
    std::string out;
    for (char ch : body + tail)
      if (const char* r = c.feed(ch)) out = r;
    return out.substr(out.find(' ', 2) + 1);
  }
  void run(uint32_t ms) {
    for (uint32_t t = 0; t < ms; t += 2) {
      if (t % 100 == 0) say("hb");
      in.ms += 2;
      c.tick(in);
    }
  }
  std::string move(const std::string& motor, const std::string& to) {
    std::string s;
    while ((s = say("move " + motor + " " + to)) == "no busy") run(2);
    return s;
  }
  bool ready() const { return c.state() == State::Ready; }
};

static void need(bool ok, const std::string& what) {
  if (!ok) printf("ERROR %s\n", what.c_str()), exit(2);
}

// "ok SECONDS" from first load to all at rest, "refused STEP", or "cut STEP FAULT"
static std::string attempt(const Sequence& todo, uint32_t gap, uint32_t hold, bool& ok) {
  ok = false;
  Run r;
  r.c.begin(0, true, 77);
  r.run(91000);
  r.say("arm");
  r.run(1100);
  r.say("sim 5500 5500");
  r.run(600);
  need(r.ready(), "setup");
  for (const Channel& c : CH) {
    bool used = false;
    for (const auto& m : todo) used |= m.first == c.name;
    if (!used) continue;
    const std::string s = r.say(std::string("enable ") + c.name + (c.role == Role::Spread ? " unlocked" : " slack"));
    need(s == "ok", std::string(c.name) + ": " + s);
    r.run(1510);
  }
  int step = 0;
  uint32_t first = 0;
  for (const auto& [motor, to] : todo) {
    if (motor == "hold") {
      r.run(hold);
      continue;
    }
    step++;
    r.run(gap);
    const std::string s = r.move(motor, to);
    if (!r.ready()) return "cut " + std::to_string(step) + " " + name(r.c.why());
    if (s == "no return-time") {
      // What the operator does next: every motor to rest, one at a time, at the same pace.
      for (int i = 0; i < N; i++) {
        if (!r.c.pulse_us(i) || r.c.pulse_us(i) == wide[i].rest_us) continue;
        r.run(gap);
        r.move(CH[i].name, "rest");
      }
      r.run(31000);
      return "refused " + std::to_string(step) + (r.ready() ? " opened" : std::string(" cut-while-opening ") + name(r.c.why()));
    }
    need(s == "ok", "step " + std::to_string(step) + ": " + s);
    if (!first) first = r.in.ms;
  }
  while (r.ready() && r.say("move " + todo.back().first + " " + todo.back().second) == "no busy") r.run(2);
  const uint32_t took = r.in.ms - first;
  r.run(31000);  // anything left away from rest shows up as a cutoff
  if (!r.ready()) return "cut " + std::to_string(step) + " " + name(r.c.why());
  ok = true;
  char s[32];
  snprintf(s, sizeof s, "ok %.1f", took / 1000.0);
  return s;
}

int main(int n, char** a) {
  if (n != 3 || atoi(a[1]) < 1 || atoi(a[1]) > 65535 || atoi(a[2]) < 0 || atoi(a[2]) > 60000) return 2;
  for (int i = 0; i < N; i++) wide[i] = {500, 1500, 2500, uint16_t(atoi(a[1])), true, CH[i].role == Role::Spread};
  Sequence todo;
  std::string motor, to;
  while (std::cin >> motor) {
    if (motor != "hold") need(bool(std::cin >> to), "missing pulse after " + motor);
    todo.push_back({motor, to});
  }
  need(!todo.empty() && todo.back().first != "hold", "the sequence must end with a move");
  const uint32_t gap = uint32_t(atoi(a[2]));
  bool ok;
  const std::string base = attempt(todo, gap, 0, ok);
  uint32_t lo = 0, hi = uint32_t(HOLD_MS);
  while (ok && hi - lo > 100) {
    const uint32_t mid = (lo + hi) / 2;
    bool fits;
    attempt(todo, gap, mid, fits);
    (fits ? lo : hi) = mid;
  }
  if (ok) printf("%s hold %.1f\n", base.c_str(), lo / 1000.0);
  else printf("%s\n", base.c_str());
}
