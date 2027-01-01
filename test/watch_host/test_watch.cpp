// Host test of core/watch_logic.h (heartbeat stall decision).
#include <cstdio>
#include "core/night_logic.h"
#include "core/watch_logic.h"
#include "core/last_moments.h"
#include <cstring>
static int fails = 0, n = 0;
static void check(bool c, const char* what) { n++; if (!c) { fails++; std::printf("FAIL %s\n", what); } }
int main() {
  check(!watch::stalled(1000, 0, 30000), "fresh beat");
  check(!watch::stalled(30000, 0, 30000), "exactly at the limit is not a stall");
  check(watch::stalled(30001, 0, 30000), "past the limit");
  check(!watch::stalled(5000, 4294960000u, 30000), "millis() wrap, recent beat");
  check(watch::stalled(40000, 4294960000u, 30000), "millis() wrap, old beat");
  check(!watch::stalled(4000000000u, 0, 0), "limit 0 = hardware watchdog only");
  check(!watch::stalled(1000, 1001, 30000), "beat 1 ms after our millis() read is fresh, not a stall");
  check(!watch::stalled(5, 4294967295u + 7u, 30000), "beat after read across the wrap is fresh");
  check(watch::beatAge(1000, 1002) == 0, "age of a newer beat shows 0");
  check(watch::beatAge(1000, 400) == 600, "age of an older beat");
  // heap guard
  check(!watch::heapLow(150000, 60000), "normal heap");
  check(watch::heapLow(19000, 10000), "free below 20 KB");
  check(watch::heapLow(80000, 3000), "fragmented: no 4 KB block");
  // watchdog event rate limit
  check(watch::reportDue(5, 0, true), "first report goes out at once");
  check(!watch::reportDue(60000, 1000, false), "within 10 min: held back");
  check(watch::reportDue(601000, 1000, false), "after 10 min: sent");
  check(watch::reportDue(5000, 4294960000u, false) == false, "wrap: 12 s later held back");
  // offline last resort
  const uint32_t MIN = 60000u;
  check(!watch::offlineTooLong(30 * MIN - 1, 0, 30), "default 30 min: just before");
  check(watch::offlineTooLong(30 * MIN, 0, 30), "default 30 min: reboot");
  check(!watch::offlineTooLong(5 * 60 * MIN, 0, 360), "360 min: 5 h offline waits");
  check(watch::offlineTooLong(6 * 60 * MIN, 0, 360), "360 min: 6 h offline reboots");
  check(!watch::offlineTooLong(14 * MIN, 0, 1), "never sooner than 15 min");
  check(watch::offlineTooLong(15 * MIN, 0, 1), "1 counts as 15 min");
  check(!watch::offlineTooLong(2 * 60 * MIN, 0, 30, true), "driving: the trip is not cut");
  check(watch::offlineTooLong(2 * 60 * MIN, 0, 30, false), "stopped after 2 h offline: reboot");
  check(watch::offlineTooLong(6 * 60 * MIN, 0, 30, true), "driving: 6 h at the latest");
  check(!watch::offlineTooLong(6 * 60 * MIN, 0, 720, true), "driving: a longer setting stays");
  check(!watch::offlineTooLong(4000000000u, 0, 0, true), "driving: 0 = off");
  check(!watch::offlineTooLong(4000000000u, 0, 0), "0 = off");
  check(watch::offlineTooLong(3600000u, 4294000000u, 30), "wrap-safe: reboot");
  check(!watch::offlineTooLong(600000u, 4294000000u, 30), "wrap-safe: wait");
  // the server is away, the internet works: restarts cannot help
  check(watch::offlineLimitMin(30, 0, true) == 30, "first restart after the normal time");
  check(watch::offlineLimitMin(30, 1, true) == 120 && watch::offlineLimitMin(30, 2, true) == 360 &&
            watch::offlineLimitMin(30, 999, true) == 360, "then 2 h, then 6 h");
  check(watch::offlineLimitMin(30, 5, false) == 30, "no internet: normal time");
  check(watch::offlineLimitMin(720, 2, true) == 720 && watch::offlineLimitMin(0, 2, true) == 0, "longer setting and off stay");
  // stack margin
  check(watch::stackLow(800), "800 B free: low");
  check(!watch::stackLow(4096), "4 KB free: fine");
  // last moments (RTC record of the previous boot)
  {
    using namespace moments;
    Slot slots[2];
    std::memset(slots, 0xA5, sizeof slots);  // random RAM after a real power loss
    check(newest(slots) == nullptr, "random RAM: no record");
    Moments m = {};
    m.boot = 7; m.upS = 100; m.vbatCv = 475; m.mhz = 80; m.wifiAgoS = 81; m.heapKb = 108;
    m.pwr = PWR_PARKED; m.vsup = VSUP_PRESENT; m.wifi = WIFI_OFF; m.modemAsleep = 1;
    std::strcpy(m.modem, "online");
    store(slots, m);
    check(newest(slots) && newest(slots)->upS == 100, "first record readable");
    m.upS = 101; store(slots, m);
    m.upS = 102; store(slots, m);
    check(newest(slots)->upS == 102, "newest of two slots wins");
    // reset in the middle of a write: the slot being written is invalid, the other is kept
    Slot torn[2]; std::memcpy(torn, slots, sizeof torn);
    int older = torn[0].seq < torn[1].seq ? 0 : 1;
    torn[older].magic = 0; torn[older].m.upS = 999;
    check(newest(torn) && newest(torn)->upS == 102, "torn write: previous slot used");
    std::memcpy(torn, slots, sizeof torn);
    int newer = 1 - older;
    torn[newer].m.vbatCv = 1;  // bit rot without CRC update
    check(newest(torn) && newest(torn)->upS == 101, "corrupt newest: CRC rejects it, older used");
    char j[256];
    check(toJson(*newest(slots), j, sizeof j) > 0, "json fits");
    check(std::strcmp(j, "{\"boot\":7,\"up\":102,\"vbat\":4.75,\"vsup\":\"present\",\"pwr\":\"parked\",\"mhz\":80,"
                         "\"modem\":\"online\",\"msleep\":true,\"wifi\":\"off\",\"wifi_ago\":81,\"heap_kb\":108}") == 0,
          "json content");
    Moments bad = m; bad.vbatCv = 0; bad.wifiAgoS = NO_AGE; std::memcpy(bad.modem, "on\"l}ine\x01xx", 12);
    check(toJson(bad, j, sizeof j) > 0 && std::strstr(j, "\"modem\":\"onlinexx\"") && std::strstr(j, "\"vbat\":null")
          && std::strstr(j, "\"wifi_ago\":null"), "json: unknown values null, modem name sanitised");
    check(toJson(m, j, 20) == 0, "json: too small buffer -> 0");
    invalidate(slots);
    check(newest(slots) == nullptr, "invalidated after reporting");
  }
  // planned restart once a night
  {
    using namespace night;
    const uint32_t midnight = 1798740000u - 1798740000u % 86400u;  // UTC
    auto at = [&](int h, int m) { return midnight + 86400u + (uint32_t)(h * 3600 + m * 60) - 360 * 60; };  // Dhaka
    State q;
    q.epoch = at(3, 50); q.upS = 23 * 3600; q.parkedS = 4 * 3600; q.online = true;
    check(due(3, 360, 44, q), "3:50, parked, all sent: restart");
    check(!due(-1, 360, 0, q), "switched off");
    State s = q; s.epoch = 0; check(!due(3, 360, 0, s), "clock unknown");
    s = q; s.epoch = at(2, 59); check(!due(3, 360, 0, s), "before the hour");
    s = q; s.epoch = at(4, 0); check(!due(3, 360, 0, s), "after the hour: next night");
    s = q; s.epoch = at(3, 20); check(!due(3, 360, 21, s) && due(3, 360, 20, s), "its own minute");
    s = q; s.epoch = at(16, 30); check(!due(3, 360, 0, s) && due(16, 360, 0, s), "another hour");
    s = q; s.epoch = midnight + 86400u + 1800; check(due(23, -60, 0, s), "west of Greenwich: the day before");
    s = q; s.upS = MIN_UP_S - 1; check(!due(3, 360, 0, s), "restarted this evening: not again");
    s = q; s.upS = 60; check(!due(3, 360, 0, s), "just restarted: no second time");
    s = q; s.parkedS = PARKED_S - 1; check(!due(3, 360, 0, s), "parked for less than 30 min");
    s = q; s.parkedS = 0; check(!due(3, 360, 0, s), "driving or watched");
    s = q; s.online = false; check(!due(3, 360, 0, s), "offline");
    s = q; s.queued = 1; check(!due(3, 360, 0, s), "a message is waiting");
    s = q; s.busy = true; check(!due(3, 360, 0, s), "busy");
    bool spread[SLOTS] = {};
    int used = 0;
    for (int i = 0; i < 1000; i++) {
      char id[20];
      std::snprintf(id, sizeof id, "8607100%08d", 56000000 + i * 7);
      const uint32_t m = slotMin(id);
      check(m < SLOTS, "slot in range");
      if (m < SLOTS && !spread[m]) { spread[m] = true; used++; }
    }
    check(used == (int)SLOTS, "trackers spread over all minutes");
    check(slotMin(nullptr) < SLOTS && slotMin("") < SLOTS, "no id yet");
  }
  // restart by command: after its answer, never lost, never too late
  {
    watch::Restart r;
    check(!r.ready(5000, 0), "nobody asked: no restart");
    r.ask(1000);
    check(!r.ready(1000, 1) && !r.ready(3900, 0), "not before 3 s");
    check(r.ready(4000, 0), "answer sent: after 3 s");
    watch::Restart slow;
    slow.ask(1000);
    check(!slow.ready(5000, 2), "answer still queued: waits");
    slow.ask(5000);  // pressed again: does not start over
    check(!slow.ready(6500, 0) && slow.ready(7000, 0), "2 s after the queue is empty");
    watch::Restart off;
    off.ask(1000);
    check(!off.ready(10900, 9) && off.ready(11000, 9), "offline: after 10 s all the same");
    watch::Restart wrap;
    wrap.ask(0xFFFFFF00u);
    check(!wrap.ready(0xFFFFFFF0u, 0) && wrap.ready(3000, 0), "clock wraps");
  }
  std::printf("%d passed, %d failed\n", n - fails, fails);
  return fails ? 1 : 0;
}
