#pragma once
// Watchdog decisions - pure logic, no Arduino (host test: test/watch_host).
#include <stdint.h>

namespace watch {

// Heartbeat older than its limit? Unsigned arithmetic stays correct when millis() wraps
// (every 49.7 days). maxSilenceMs 0 = no heartbeat check (hardware watchdog only).
inline bool stalled(uint32_t now, uint32_t lastBeat, uint32_t maxSilenceMs) {
  return maxSilenceMs != 0 && (uint32_t)(now - lastBeat) > maxSilenceMs;
}

// Internal heap too low or too fragmented for normal operation (TLS records, JSON
// documents, task stacks): free < 20 KB or no 4 KB block left.
constexpr uint32_t HEAP_MIN_FREE = 20 * 1024;
constexpr uint32_t HEAP_MIN_BLOCK = 4 * 1024;
inline bool heapLow(uint32_t freeBytes, uint32_t largestBlock) {
  return freeBytes < HEAP_MIN_FREE || largestBlock < HEAP_MIN_BLOCK;
}

// Task stack nearly exhausted (high-water mark = fewest free bytes ever): report early,
// before the canary panics. 1 KB covers one more nested call with a small buffer.
constexpr uint32_t STACK_MIN_FREE = 1024;
inline bool stackLow(uint32_t freeBytesEver) { return freeBytesEver < STACK_MIN_FREE; }

// "watchdog" events: at most one per (src, act) per REPORT_EVERY_MS; the first one ever
// goes out at once.
constexpr uint32_t REPORT_EVERY_MS = 10 * 60 * 1000;
inline bool reportDue(uint32_t now, uint32_t lastSentMs, bool first) {
  return first || (uint32_t)(now - lastSentMs) >= REPORT_EVERY_MS;
}

// Last resort for connectivity: no server connection for this long (hours, 0 = off)
// despite the whole modem recovery ladder -> power the modem off and reboot the tracker.
inline bool offlineTooLong(uint32_t now, uint32_t lastOnlineMs, uint32_t hours) {
  return hours != 0 && (uint32_t)(now - lastOnlineMs) >= hours * 3600000UL;
}

}  // namespace watch
