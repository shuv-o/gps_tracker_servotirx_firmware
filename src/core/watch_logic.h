#pragma once
// Watchdog decisions - pure logic, no Arduino (host test: test/watch_host).
#include <stddef.h>
#include <stdint.h>

namespace watch {

// Heartbeat older than its limit? The signed difference stays correct when millis() wraps
// (every 49.7 days) and when another task beats between our millis() read and the check
// (other core or a higher-priority task): that beat is "in the future" (now - lastBeat
// = -1 ms) and must count as fresh, not as a 49-day silence that reboots the tracker.
// maxSilenceMs 0 = no heartbeat check (hardware watchdog only).
inline bool stalled(uint32_t now, uint32_t lastBeat, uint32_t maxSilenceMs) {
  return maxSilenceMs != 0 && (int32_t)(now - lastBeat) > (int32_t)maxSilenceMs;
}

// Age of a heartbeat for display; a beat newer than `now` (see above) shows as 0.
inline uint32_t beatAge(uint32_t now, uint32_t lastBeat) {
  int32_t d = (int32_t)(now - lastBeat);
  return d > 0 ? (uint32_t)d : 0;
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

// Last resort for connectivity: no server connection for this long (minutes, 0 = off)
// despite the whole modem recovery ladder -> power the modem off and reboot the tracker.
// A drive is not cut in two: the running trip lives in RAM only, and a road without coverage
// is not a stuck tracker. While `driving` the reboot waits for the stop, but never longer
// than OFFLINE_DRIVE_MAX_MIN (or `minutes`, when that is set higher).
// Never sooner than OFFLINE_MIN_MIN: the ladder needs ~15 min to reach its last step, and a
// tracker that restarts faster than a slow 2G connect would never come online.
// (offlineLimitMin: how long to wait, below)
constexpr uint32_t OFFLINE_DRIVE_MAX_MIN = 6 * 60;
constexpr uint32_t OFFLINE_MIN_MIN = 15;
inline bool offlineTooLong(uint32_t now, uint32_t lastOnlineMs, uint32_t minutes, bool driving = false) {
  if (minutes == 0) return false;
  if (minutes < OFFLINE_MIN_MIN) minutes = OFFLINE_MIN_MIN;
  if (driving && minutes < OFFLINE_DRIVE_MAX_MIN) minutes = OFFLINE_DRIVE_MAX_MIN;
  return (uint32_t)(now - lastOnlineMs) >= minutes * 60000UL;
}

// The internet works and only our server does not answer (outage of 2026-12-29): a restart
// cannot bring the server back. One is still made after the normal time, it clears a stuck modem
// client; then 2 h, then every 6 h. `reboots` = restarts of this kind since the server was last
// reached (RTC memory). Without internet the normal time stays.
inline uint32_t offlineLimitMin(uint32_t minutes, uint32_t reboots, bool internetWorks) {
  if (minutes == 0 || reboots == 0 || !internetWorks) return minutes;
  const uint32_t wait = reboots == 1 ? 120 : 360;
  return minutes > wait ? minutes : wait;
}

// A restart asked for by command waits until its answer has left (since 1.8.9: before, the
// tracker went down inside the command, its answer never arrived and the app reported a
// failure). Ready = at least MIN_MS and the send queue empty for QUIET_MS; offline or with a
// queue that never empties the restart comes after MAX_MS all the same.
class Restart {
 public:
  static constexpr uint32_t MIN_MS = 3000, QUIET_MS = 2000, MAX_MS = 10000;
  void ask(uint32_t now) {
    if (_asked) return;  // asked twice: the first time counts
    _start = _busy = now;
    _asked = true;
  }
  bool ready(uint32_t now, size_t queued) {
    if (!_asked) return false;
    if (queued) _busy = now;
    const uint32_t since = now - _start;
    return since >= MAX_MS || (since >= MIN_MS && (uint32_t)(now - _busy) >= QUIET_MS);
  }

 private:
  uint32_t _start = 0, _busy = 0;
  bool _asked = false;
};

}  // namespace watch
