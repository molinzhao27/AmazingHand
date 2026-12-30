// Runs the real controller.cpp on a made-up clock. No hardware. The limits here are invented and must never reach calibration.h.
//   probe empty                          can the shipped, empty table arm?
//   probe drain TAU_S                    bank voltage decays with this time constant after `disarm`
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>

#include "controller.h"

static Limit wide[N];
static constexpr uint16_t NO_NTC[2] = {0, 0};

struct Run {
  Controller c;
  Inputs in = {};
  unsigned seq = 0;
  uint16_t session = 0;
  double tau = 0;  // seconds, 0 = the bank is gone at once
  explicit Run(const Limit (&l)[N]) : c(l, NO_NTC, false) { c.begin(0, true, 77); }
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
      if (!c.permit())
        for (int32_t& v : in.rail_mv) v = tau > 0 && in.ms > off ? int32_t(5500 * std::exp(-double(in.ms - off) / 1000 / tau)) : 0;
      c.tick(in);
    }
  }
  uint32_t off = 0xFFFFFFFF;
  void ready() {
    run(91000);
    say("arm");
    run(1100);
    in.rail_mv[0] = in.rail_mv[1] = 5500;
    run(600);
    if (c.state() != State::Ready) printf("SETUP %s\n", name(c.why())), exit(2);
  }
};

int main(int n, char** a) {
  const std::string job = n > 1 ? a[1] : "";
  if (job == "empty") {
    Run r(LIMITS);
    r.run(200);
    printf("%s\n", r.say("arm").c_str());
    return 0;
  }
  for (Limit& l : wide) l = {500, 1500, 2500, 200, true, false};
  Run r(wide);
  r.ready();
  if (job == "drain" && n == 3) {
    r.tau = atof(a[2]);
    r.off = r.in.ms;
    r.say("disarm");
    r.run(4000);
    printf("%s %s\n", name(r.c.state()), name(r.c.why()));
    return 0;
  }
  return 2;
}
