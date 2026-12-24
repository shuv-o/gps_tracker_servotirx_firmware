// Host test of core/watch_logic.h (heartbeat stall decision).
#include <cstdio>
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
  check(!watch::offlineTooLong(5u * 3600000u, 0, 6), "5 h offline: wait");
  check(watch::offlineTooLong(6u * 3600000u, 0, 6), "6 h offline: reboot");
  check(!watch::offlineTooLong(3599999u, 0, 1), "default 1 h: just before");
  check(watch::offlineTooLong(3600000u, 0, 1), "default 1 h: reboot");
  check(!watch::offlineTooLong(2u * 3600000u, 0, 1, true), "driving: the trip is not cut");
  check(watch::offlineTooLong(2u * 3600000u, 0, 1, false), "stopped after 2 h offline: reboot");
  check(watch::offlineTooLong(6u * 3600000u, 0, 1, true), "driving: 6 h at the latest");
  check(!watch::offlineTooLong(6u * 3600000u, 0, 12, true), "driving: a longer setting stays");
  check(!watch::offlineTooLong(4000000000u, 0, 0, true), "driving: 0 = off");
  check(!watch::offlineTooLong(4000000000u, 0, 0), "0 = off");
  check(watch::offlineTooLong(3600000u, 4294000000u, 1), "wrap-safe");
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
  std::printf("%d passed, %d failed\n", n - fails, fails);
  return fails ? 1 : 0;
}
