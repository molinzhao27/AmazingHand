// Desktop stand-in for the DRY-RUN firmware: same controller, same text link, on stdin and stdout.
#include <fcntl.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstring>
#include <random>

#include "controller.h"
#include "rehearsal.h"

static constexpr uint16_t NO_NTC[2] = {0, 0};
static Controller hand(REHEARSAL, NO_NTC, true);

static void say(const char* s) {
  printf("%s*%02X\n", s, unsigned(crc8(s, unsigned(strlen(s)))));
  fflush(stdout);
}

int main() {
  const auto t0 = std::chrono::steady_clock::now();
  const auto now = [&] {
    return uint32_t(std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count());
  };
  fcntl(0, F_SETFL, fcntl(0, F_GETFL) | O_NONBLOCK);
  hand.begin(now(), true, uint16_t(std::random_device{}()));
  for (uint32_t told = 0;;) {
    Inputs in = {};
    in.ms = now();
    hand.tick(in);
    char buf[64];
    const ssize_t n = read(0, buf, sizeof buf);
    if (n == 0) return 0;
    for (ssize_t i = 0; i < n; i++)
      if (const char* reply = hand.feed(buf[i])) say(reply);
    if (in.ms - told >= 100) {
      told = in.ms;
      char s[240];
      hand.status(s, sizeof s);
      say(s);
    }
    usleep(2000);
  }
}
