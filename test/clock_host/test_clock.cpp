// clockx::staleBackStep: a same-source time far behind the running clock is refused.
#include <cstdio>
#include "core/clock_logic.h"

static int pass = 0, fail = 0;
#define CHECK(c)                                                  \
  do {                                                            \
    if (c) pass++;                                                \
    else { fail++; std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); } \
  } while (0)

int main() {
  using clockx::staleBackStep;
  const uint8_t NONE = 0, NET = 1, GNSS = 2;
  const uint32_t T = 1797200000;  // 2026-12 epoch
  // seen on hardware: set from GNSS at T, 2 h 10 min later the modem repeats the old fix
  CHECK(staleBackStep(GNSS, GNSS, T, 1000, 1000 + 7800000, T));
  CHECK(staleBackStep(GNSS, GNSS, T, 1000, 1000 + 7800000, T + 120));
  // normal: the new time is about where the clock is, slightly behind or ahead
  CHECK(!staleBackStep(GNSS, GNSS, T, 1000, 1000 + 600000, T + 600));
  CHECK(!staleBackStep(GNSS, GNSS, T, 1000, 1000 + 600000, T + 545));  // 55 s back: correction
  CHECK(staleBackStep(GNSS, GNSS, T, 1000, 1000 + 600000, T + 539));   // 61 s back: stale
  CHECK(!staleBackStep(GNSS, GNSS, T, 1000, 1000 + 600000, T + 3600)); // forward is always fine
  // another source may correct anything (GNSS fixing a wrong network time)
  CHECK(!staleBackStep(NET, GNSS, T, 1000, 1000 + 7800000, T));
  CHECK(!staleBackStep(NONE, GNSS, 0, 0, 5000, T));
  // nothing accepted yet
  CHECK(!staleBackStep(GNSS, GNSS, 0, 0, 5000, T));
  // millis() wrapped since the last set (49.7 days): elapsed is still 120 s
  CHECK(!staleBackStep(GNSS, GNSS, T, 0xFFFFFF00u, 0xFFFFFF00u + 120000u, T + 120));
  CHECK(staleBackStep(GNSS, GNSS, T, 0xFFFFFF00u, 0xFFFFFF00u + 120000u, T));
  std::printf("clock: %d passed, %d failed\n", pass, fail);
  return fail ? 1 : 0;
}
