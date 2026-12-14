#pragma once
// Pure runtime accounting (no Arduino), host-tested in test/runtime_host.
//
// Totals in whole seconds; the sub-second remainder of each counter is carried so a 1 s
// loop with jitter never drifts. millis() wrap (49.7 days) is harmless: unsigned deltas.
#include <stdint.h>

namespace runtime {

struct Totals {
  uint32_t life_s = 0;   // powered on (ESP32 running), all time
  uint32_t act_s = 0;    // of that: active (ignition on / recently driven / not yet parked)
  uint32_t park_s = 0;   // of that: parked standby (power::parked)
  uint32_t msl_s = 0;    // modem allowed to sleep (DTR released while parked + idle)
};

class Accum {
 public:
  void start(uint32_t nowMs) { last_ = nowMs; }
  // Credit the time since the previous call to the current state.
  void step(uint32_t nowMs, bool parked, bool modemSleep, Totals& t) {
    uint32_t dt = nowMs - last_;
    last_ = nowMs;
    credit(lifeMs_, dt, t.life_s);
    if (parked) credit(parkMs_, dt, t.park_s);
    else credit(actMs_, dt, t.act_s);
    if (modemSleep) credit(mslMs_, dt, t.msl_s);
  }

 private:
  static void credit(uint32_t& remMs, uint32_t dt, uint32_t& sec) {
    uint64_t ms = (uint64_t)remMs + dt;
    sec += (uint32_t)(ms / 1000);
    remMs = (uint32_t)(ms % 1000);
  }
  uint32_t last_ = 0, lifeMs_ = 0, actMs_ = 0, parkMs_ = 0, mslMs_ = 0;
};

}  // namespace runtime
