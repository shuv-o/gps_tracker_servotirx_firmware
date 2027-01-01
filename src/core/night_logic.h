#pragma once
// Nightly planned restart (since 1.8.10) - pure logic, no Arduino (host test: test/watch_host).
//
// Once a night, in one hour of local time, the cellular task restarts the modem and then
// the tracker, so memory, modem and GPS receiver start fresh. It is care, not repair: whenever
// it could disturb something it is left out, and the next night is another chance.
//
// - Every tracker has its own minute (from the IMEI): thousands must not reconnect together.
//   From that minute to the end of the hour it waits for a quiet moment.
// - MIN_UP_S: a tracker that restarted this evening does not need it again, and one restart can
//   never lead to a second one in the same night.
#include <stddef.h>
#include <stdint.h>

namespace night {

constexpr uint32_t MIN_UP_S = 6 * 3600;
constexpr uint32_t PARKED_S = 30 * 60;
constexpr uint32_t SLOTS = 45;  // minutes 0..44: the last one still has 15 min to find a moment

struct State {
  uint32_t epoch = 0;    // UTC, 0 = clock not set: never
  uint32_t upS = 0;      // since the last start
  uint32_t parkedS = 0;  // engine off and standing; 0 = not parked, or the live map is open
  bool online = false;   // connected to the server: proof that the empty queue was delivered
  size_t queued = 0;     // messages waiting, memory and flash
  bool busy = false;     // update, direct connection, immobilizer, battery mode ...
};

inline uint32_t slotMin(const char* id) {
  uint32_t h = 2166136261u;  // FNV-1a
  for (; id && *id; id++) h = (h ^ (uint8_t)*id) * 16777619u;
  return h % SLOTS;
}

// hour: local hour 0..23, below 0 = switched off. tzMin: local time minus UTC.
inline bool due(int32_t hour, int32_t tzMin, uint32_t slot, const State& s) {
  if (hour < 0 || !s.epoch) return false;
  const uint32_t day = (uint32_t)(((int64_t)s.epoch + (int64_t)tzMin * 60) % 86400);
  if (day / 3600 != (uint32_t)hour || day % 3600 / 60 < slot) return false;
  return s.upS >= MIN_UP_S && s.parkedS >= PARKED_S && s.online && !s.queued && !s.busy;
}

}  // namespace night
