#pragma once
// Pure clock decisions (no Arduino), host-tested in test/clock_host.
#include <stdint.h>

namespace clockx {

// Max backward step accepted from the source that set the clock last.
static constexpr uint32_t MAX_SAME_SOURCE_BACK_S = 60;

// A time from the SAME source as the last accepted one that lies more than 60 s behind
// what the clock should read now (last accepted epoch + elapsed ms) is stale, e.g. the
// A7672 woken for a slow parked GNSS poll answering with its last fix and that fix's old
// UTC (fw 1.1.8, 2026-12-13: every poll pulled the clock back ~2 h). A different source
// (GNSS correcting a network time) is never refused here. Unsigned ms math: wrap-safe.
inline bool staleBackStep(uint8_t lastSrc, uint8_t src, uint32_t lastEpoch, uint32_t lastSetMs, uint32_t nowMs,
                          uint32_t epoch) {
  if (lastSrc != src || lastEpoch == 0) return false;
  uint32_t expected = lastEpoch + (nowMs - lastSetMs) / 1000;
  return epoch + MAX_SAME_SOURCE_BACK_S < expected;
}

}  // namespace clockx
