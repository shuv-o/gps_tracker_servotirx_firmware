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
  // ---- one bad record is not a lost fix (FixHold, 1.5.2)
  {
    gnss::FixHold h;
    CHECK(!h.held() && !h.recheck());
    CHECK(!h.miss(999999) && !h.held());    // no fix yet: nothing to lose
    h.live();
    CHECK(h.held() && !h.recheck());
    // parked: last live record 30 s ago, one bad record, the next one good
    CHECK(!h.miss(30000) && h.held() && h.recheck());
    h.live();
    CHECK(h.held() && !h.recheck());
    // really lost: 4 rechecks fail as well -> lost, reported once
    CHECK(!h.miss(30000) && !h.miss(32000) && !h.miss(34000) && !h.miss(36000));
    CHECK(h.recheck());
    CHECK(h.miss(38000) && !h.held() && !h.recheck());
    CHECK(!h.miss(40000));
    // driving, 1 s polls: not before 10 s without a live record
    h.live();
    int lostAt = 0;
    for (int s = 1; s <= 20 && !lostAt; s++)
      if (h.miss(s * 1000u)) lostAt = s;
    CHECK(lostAt == 11);
    h.live();
    h.reset();                              // engine restarted
    CHECK(!h.held() && !h.miss(60000));
  }
  // ---- parked tracker whose first record after a modem sleep is the old one again: with
  // the freshness check and the hold together, no loss in an hour of 30 s polls
  for (int kind = 0; kind < 3; kind++) {
    gnss::FixTime ft;
    gnss::FixHold h;
    uint32_t now = 0, liveMs = 0, losses = 0, polls = 0, lastRec = 0;
    ft.observe(T, now);
    while (now < 3600000u) {
      bool slept = polls++ > 1 && !h.recheck();
      now += h.held() && !h.recheck() ? 30000 : 2000;
      uint32_t rec = T + now / 1000;
      if (slept && kind == 0) rec = lastRec;          // same record repeated
      if (slept && kind == 1) rec = lastRec + 2;      // one from just after falling asleep
      if (slept && kind == 2) rec = 0;                // empty
      lastRec = rec ? rec : lastRec;
      if (ft.observe(rec, now)) { h.live(); liveMs = now; }
      else if (h.miss(now - liveMs)) losses++;
    }
    CHECK(losses == 0);
    CHECK(now - liveMs < 40000);
  }
  std::printf("clock: %d passed, %d failed\n", pass, fail);
  return fail ? 1 : 0;
}
