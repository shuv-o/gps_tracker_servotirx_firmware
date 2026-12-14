// runtime::Accum: powered / active / parked / modem-asleep seconds, no drift, wrap-safe.
#include <cstdio>
#include "core/runtime_logic.h"

static int pass = 0, fail = 0;
#define CHECK(c)                                                                \
  do {                                                                          \
    if (c) pass++;                                                              \
    else { fail++; std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); }   \
  } while (0)

int main() {
  using runtime::Accum;
  using runtime::Totals;
  {  // 1 h active, then 2 h parked of which 90 min modem asleep; 1 s ticks with jitter
    Totals t;
    Accum a;
    uint32_t now = 1000;
    a.start(now);
    for (int i = 0; i < 3600; i++) { now += (i % 2) ? 997 : 1003; a.step(now, false, false, t); }
    CHECK(t.life_s == 3600 && t.act_s == 3600 && t.park_s == 0 && t.msl_s == 0);
    for (int i = 0; i < 7200; i++) { now += 1000; a.step(now, true, i < 5400, t); }
    CHECK(t.life_s == 10800);
    CHECK(t.act_s == 3600 && t.park_s == 7200);
    CHECK(t.msl_s == 5400);
    CHECK(t.act_s + t.park_s == t.life_s);  // every second is either active or parked
  }
  {  // sub-second steps add up exactly (remainders carried)
    Totals t;
    Accum a;
    a.start(0);
    for (uint32_t ms = 250; ms <= 10000; ms += 250) a.step(ms, false, false, t);
    CHECK(t.life_s == 10 && t.act_s == 10);
  }
  {  // a long gap (loop blocked) is still powered time
    Totals t;
    Accum a;
    a.start(0);
    a.step(125500, true, false, t);
    CHECK(t.life_s == 125 && t.park_s == 125);
    a.step(126000, true, false, t);
    CHECK(t.life_s == 126);
  }
  {  // millis() wraps after 49.7 days
    Totals t;
    t.life_s = 4000000000u;  // continues from stored totals
    Accum a;
    a.start(0xFFFFFC18u);  // 1 s before the wrap
    a.step(0x000003E8u, false, false, t);  // 1 s after
    CHECK(t.life_s == 4000000002u && t.act_s == 2);
  }
  std::printf("runtime: %d passed, %d failed\n", pass, fail);
  return fail ? 1 : 0;
}
