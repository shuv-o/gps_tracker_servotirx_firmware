// Start of a drive: when positions go out every second (services/start_logic.h).
#include <cstdio>
#include <initializer_list>
#include "services/start_logic.h"
static int bad = 0, n = 0;
static void check(bool ok, const char* what) { n++; if (!ok) { bad++; std::printf("FAIL %s\n", what); } }
using report::StartWatch;
static const uint32_t S = 1000, LEN = 180 * S;

int main() {
  for (uint32_t t0 : {1000u, 0xFFFFFFFFu - 60 * S}) {  // also over the millis() wrap
    StartWatch w;
    auto at = [&](uint32_t s, bool ign, bool mv) { return w.feed(t0 + s * S, true, ign, mv, LEN); };
    check(!at(0, false, false), "parked");
    for (uint32_t s = 1; s < 120; s++) check(!at(s, true, false), "engine on, standing: nothing yet");
    check(at(120, true, true), "first movement: at once");
    bool all = true;
    for (uint32_t s = 121; s < 300; s++) all &= at(s, true, s % 40 > 15);  // traffic lights
    check(all, "3 minutes on end");
    check(!at(300, true, true), "then the normal interval");
    bool again = false;
    for (uint32_t s = 301; s < 1500; s++) again |= at(s, true, s > 1200);
    check(!again, "a long stop with the engine on is not a new start");
    at(1500, false, false);
    check(!at(1501, true, false) && at(1502, true, true), "ignition off and on: a new start");
    check(!at(1503, false, true), "ignition off ends it");
  }
  {  // towed: moves with the ignition off
    StartWatch w; bool on = false;
    for (uint32_t s = 0; s < 1000; s++) on |= w.feed(s * S, true, false, s > 500, LEN);
    check(!on, "towing is not a start");
  }
  {  // ignition not readable
    StartWatch w; bool on = false;
    for (uint32_t s = 0; s < 400; s++) on |= w.feed(s * S, false, false, s == 350, LEN);
    check(!on, "one wandering GNSS speed is not a start");
    check(!w.feed(700 * S, false, false, false, LEN), "standing");
    check(!w.feed(701 * S, false, false, true, LEN) && !w.feed(702 * S, false, false, true, LEN), "not sure yet");
    check(w.feed(703 * S, false, false, true, LEN), "moves for 2 s: started");
    on = false;
    for (uint32_t s = 900; s < 1400; s++) on |= w.feed(s * S, false, false, s % 200 > 100, LEN);
    check(!on, "traffic jams are not a start");
  }
  {  // restarted in the middle of a drive: the viewer is waiting then too
    StartWatch w;
    check(w.feed(5 * S, true, true, true, LEN), "ignition on at boot and moving");
    StartWatch off;
    check(!off.feed(5 * S, true, true, true, 0) && !off.feed(6 * S, true, true, true, 0), "rpt_start_s 0 = off");
  }
  std::printf("%s: %d checks, %d failed\n", bad ? "FAILED" : "ok", n, bad);
  return bad != 0;
}
