// clockx::staleBackStep (stale same-source time refused) and gnss::FixTime (a GNSS record
// is live only if its time advances with real time) - both from the 2026-12-13 frozen engine.
#include <cstdio>
#include "core/clock_logic.h"
#include "services/gnss_fresh.h"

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
  // ---- GNSS record freshness (gnss_fresh.h)
  {
    gnss::FixTime ft;
    CHECK(!ft.observe(T, 0));               // first record: nothing to compare yet
    CHECK(ft.observe(T + 2, 2000));         // advanced with real time: live
    CHECK(ft.observe(T + 2, 2600));         // same second, polled fast: keeps live
    CHECK(ft.observe(T + 32, 32000));       // parked poll 30 s later: live
    CHECK(ft.frozenMs(32000) == 0);
    // the hardware case: engine frozen, same record (time) for every poll
    CHECK(!ft.observe(T + 32, 62000));
    CHECK(!ft.observe(T + 32, 92000));
    CHECK(!ft.observe(T + 32, 153000));
    CHECK(ft.frozenMs(153000) > 120000);    // gnss.cpp restarts the engine
    // engine back: time jumped by the real elapsed time -> live again, not frozen
    CHECK(ft.observe(T + 32 + 150, 182000));
    CHECK(ft.frozenMs(182000) == 0);
    // a time that moves but not with real time (old record replayed) is not live
    CHECK(!ft.observe(T - 7200, 212000));
    CHECK(ft.observe(T - 7200 + 30, 242000));  // ...until it advances consistently
    // no time in the record
    CHECK(!ft.observe(0, 250000));
    // millis wrap between polls
    gnss::FixTime w;
    CHECK(!w.observe(T, 0xFFFFF000u));
    CHECK(w.observe(T + 30, 0xFFFFF000u + 30000u));
    // reset forgets everything
    w.reset();
    CHECK(!w.observe(T + 60, 5000) && w.frozenMs(5000) == 0);
  }
  std::printf("clock: %d passed, %d failed\n", pass, fail);
  return fail ? 1 : 0;
}
