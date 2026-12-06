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
  std::printf("%d passed, %d failed\n", n - fails, fails);
  return fails ? 1 : 0;
}
