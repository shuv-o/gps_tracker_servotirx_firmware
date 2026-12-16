// Host test of core/watch_logic.h (heartbeat stall decision).
#include <cstdio>
#include "core/watch_logic.h"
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
  check(!watch::offlineTooLong(4000000000u, 0, 0), "0 = off");
  check(watch::offlineTooLong(3600000u, 4294000000u, 1), "wrap-safe");
  // stack margin
  check(watch::stackLow(800), "800 B free: low");
  check(!watch::stackLow(4096), "4 KB free: fine");
  std::printf("%d passed, %d failed\n", n - fails, fails);
  return fails ? 1 : 0;
}
