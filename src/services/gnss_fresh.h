#pragma once
// GNSS record freshness (pure, host-tested in test/clock_host).
//
// Seen 2026-12-13 (A7672SA, fw 1.1.8/1.1.9, parked): the GNSS engine froze and
// AT+CGNSSINFO kept answering the same record - same UTC (20:47:18), same position - for
// over two hours, even across ESP32 reboots (the modem kept running). The firmware took it
// as a live 3D fix and set the clock from it, so every event and health report was
// stamped two hours in the past and the "current" position was two hours old.
//
// A record is live only if its fix time advanced about as much as real time did since the
// previous record (±5 s + 2 %). The first record after start needs a second one to compare
// (one poll more TTFF). A record whose time stands still for 2 min = frozen engine
// (gnss.cpp restarts it, counter gnss_stale).
#include <stdint.h>

namespace gnss {

class FixTime {
 public:
  // Feed every parsed record (epoch = its UTC, 0 = none). Returns true if it is live.
  bool observe(uint32_t epoch, uint32_t nowMs) {
    if (!epoch) { live_ = false; return false; }
    if (!lastEpoch_) { remember(epoch, nowMs); live_ = false; return false; }
    uint32_t dMs = nowMs - lastMs_;
    if (epoch == lastEpoch_) {
      // polls faster than the 1 Hz record: same second again, keep the previous verdict
      if (dMs < 2500) return live_;
      if (!frozenSinceMs_) frozenSinceMs_ = lastMs_ | 1;
      live_ = false;
      return false;
    }
    int64_t dEpoch = (int64_t)epoch - (int64_t)lastEpoch_;
    int64_t dSec = dMs / 1000;
    int64_t tol = 5 + dSec / 50;
    bool consistent = dEpoch > 0 && dEpoch - dSec <= tol && dSec - dEpoch <= tol;
    remember(epoch, nowMs);
    live_ = consistent;
    if (consistent) frozenSinceMs_ = 0;
    return consistent;
  }
  // how long the record time has stood still (0 = not frozen)
  uint32_t frozenMs(uint32_t nowMs) const { return frozenSinceMs_ ? nowMs - frozenSinceMs_ : 0; }
  void reset() { lastEpoch_ = 0; lastMs_ = 0; frozenSinceMs_ = 0; live_ = false; }

 private:
  void remember(uint32_t epoch, uint32_t nowMs) { lastEpoch_ = epoch; lastMs_ = nowMs; }
  uint32_t lastEpoch_ = 0, lastMs_ = 0, frozenSinceMs_ = 0;
  bool live_ = false;
};

// Is a fix really lost, or was one record bad? (since 1.5.2)
//
// Seen 2026-12-24 (fw 1.5.0, parked, good sky): over 1,000 "fix lost" events in 15 h on one
// tracker. Parked, GNSS is polled every 30 s, but a fix counted as lost 10 s after the last
// live record - so a single bad record (stale after modem sleep, HDOP peak) was a loss.
// Now a bad record is looked at again every 2 s, and the fix is lost only when none of
// these is live and the last live one is more than 10 s old. Until then the last position
// stays (its age stays honest: consumers that need a fresh one check it).
class FixHold {
 public:
  static constexpr uint8_t RECHECKS = 4;
  static constexpr uint32_t RECHECK_MS = 2000;
  static constexpr uint32_t MIN_AGE_MS = 10000;
  void live() { held_ = true; misses_ = 0; }
  // Feed a poll without a live record. True exactly once: the fix is lost now.
  bool miss(uint32_t sinceLiveMs) {
    if (!held_) return false;
    if (misses_ < 255) misses_++;
    if (misses_ <= RECHECKS || sinceLiveMs <= MIN_AGE_MS) return false;
    reset();
    return true;
  }
  bool held() const { return held_; }                         // has a fix (maybe under recheck)
  bool recheck() const { return held_ && misses_ > 0; }  // look again soon
  void reset() { held_ = false; misses_ = 0; }

 private:
  bool held_ = false;
  uint8_t misses_ = 0;
};

}  // namespace gnss
