#pragma once
// Watchdog decisions - pure logic, no Arduino (host test: test/watch_host).
#include <stdint.h>

namespace watch {

// Heartbeat older than its limit? Unsigned arithmetic stays correct when millis() wraps
// (every 49.7 days). maxSilenceMs 0 = no heartbeat check (hardware watchdog only).
inline bool stalled(uint32_t now, uint32_t lastBeat, uint32_t maxSilenceMs) {
  return maxSilenceMs != 0 && (uint32_t)(now - lastBeat) > maxSilenceMs;
}

}  // namespace watch
