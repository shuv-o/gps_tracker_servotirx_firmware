#pragma once
// When to download assistance data (AGPS) and when to cold start the GNSS engine (pure,
// host-tested in test/sky_host). Since 1.8.1.
//
// Seen 2026-12-25 (fw 1.8.0): parked indoors, the tracker cold started the engine after 30 min
// without a fix. That erases the ephemeris, and the next AGPS download was blocked for 2 h
// because one had been made after the boot. The car then set off with an empty receiver:
// minutes without a fix, the map stayed at the old place. So now:
//  - cold start only against a STUCK engine: good satellite signals for STUCK_MS on end and still
//    no fix. No sky (garage, indoors) is never a reason;
//  - assistance again at once after a cold start, and when the ignition goes on without a fix
//    and the data is older than DRIVE_MS (ephemeris ages; the drive is when a fix matters);
//  - since 1.8.5 the data is renewed every hour while parked without a fix (garage), so that it is
//    ready when the car sets off: the download holds up the search for up to 30 s, at the worst
//    moment;
//  - since 1.8.8 one weaker sample no longer starts the 10 min again, and the signal may be a little
//    weaker (fixes are normal at C/N0 25-28): on 2027-01-01 a stuck receiver was restarted after
//    28 min only. And a vehicle that drives for DRIVE_STUCK_MS without a fix, hours after the last
//    one, gets a cold start whatever the signal: a whole drive passed without a position;
//  - a failed download is tried again after 5, 10, 20 ... 120 min instead of 2 h.
#include <stdint.h>

#include "services/gnss_sky.h"

namespace gnss {

class Aid {
 public:
  static constexpr uint32_t EVERY_MS = 2 * 3600000UL;    // no fix for long: refreshed
  static constexpr uint32_t PARKED_MS = 60 * 60000UL;    // the same with the ignition off (1.8.5)
  static constexpr uint32_t DRIVE_MS = 75 * 60000UL;     // setting off without a fix (only if parked did not work)
  static constexpr uint32_t RETRY_MS = 5 * 60000UL;      // after a failure, doubled up to EVERY_MS
  static constexpr uint32_t STUCK_MS = 10 * 60000UL;     // good signals and no fix
  static constexpr uint32_t COLD_EVERY_MS = 6 * 3600000UL;
  static constexpr uint32_t SKY_GAP_MS = 120000;         // samples further apart are not "on end"
  static constexpr uint8_t GOOD_SATS = 5, GOOD_CN0 = 28;
  static constexpr uint8_t KEEP_SATS = 4, KEEP_CN0 = 25;       // enough to go on once it began
  static constexpr uint32_t DRIVE_STUCK_MS = 5 * 60000UL;      // moving time without a fix
  static constexpr uint32_t DRIVE_NOFIX_S = 15 * 60;           // and no fix for this long (no tunnel)
  static constexpr uint32_t DRIVE_COLD_MS = 2 * 3600000UL;     // between two cold starts while driving

  // Every poll. True: download now (the caller reports back with downloaded()).
  bool wantAgps(uint32_t now, bool fix, uint32_t noFixS, uint32_t afterS, bool online, bool ignition) {
    if (ignition && !ign_) drive_ = true;
    if (!ignition || fix) drive_ = false;
    ign_ = ignition;
    if (fix || !afterS || !online) return false;
    if (fails_) return now - at_ >= retryMs();
    if (!have_) return noFixS >= afterS;
    return (drive_ && now - at_ >= DRIVE_MS) || (noFixS >= afterS && now - at_ >= (ignition ? EVERY_MS : PARKED_MS));
  }
  void downloaded(uint32_t now, bool ok) {
    at_ = now;
    have_ = ok;
    fails_ = ok ? 0 : fails_ < 10 ? fails_ + 1 : fails_;
  }

  // Estimates from towers and Wi-Fi while there is no fix: a car that drives is somewhere
  // else every minute, a standing one is not.
  static constexpr uint32_t EST_DRIVE_S = 60, EST_STAND_S = 300;
  static uint32_t estimateEveryS(bool driving) { return driving ? EST_DRIVE_S : EST_STAND_S; }
  // Is the last satellite position still better than a tower estimate? Standing: for
  // KEEP_S. Driving: only while the estimate's circle contains it.
  static constexpr uint32_t KEEP_S = 600;
  static bool keepLast(uint32_t fixAgeS, bool driving, double distM, double accM) {
    return fixAgeS < KEEP_S && (!driving || distM <= accM);
  }

  // A sky sample while there is no fix.
  void sky(uint32_t now, const sky::Summary& s) {
    const bool good = s.valid && s.withSignal >= (good_ ? KEEP_SATS : GOOD_SATS) &&
                      s.cn0Top4 >= (good_ ? KEEP_CN0 : GOOD_CN0);
    if (!good) {  // one bad sample is forgiven, two are not
      if (good_ && ++bad_ >= 2) good_ = false;
      return;
    }
    bad_ = 0;
    if (!good_ || now - goodLast_ > SKY_GAP_MS) goodSince_ = now;
    good_ = true;
    goodLast_ = now;
  }
  // Every poll without a fix: how long the vehicle has been moving (stops do not count).
  void drive(uint32_t now, bool driving, uint32_t noFixS) {
    if (driving && drove_ && now - droveAt_ <= SKY_GAP_MS) droveMs_ += now - droveAt_;
    drove_ = driving;
    droveAt_ = now;
    noFixS_ = noFixS;
  }
  void gotFix() { good_ = drove_ = false; droveMs_ = noFixS_ = 0; }
  bool wantCold(uint32_t now) const {
    if (droveMs_ >= DRIVE_STUCK_MS && noFixS_ >= DRIVE_NOFIX_S && (!colds_ || now - coldAt_ >= DRIVE_COLD_MS))
      return true;
    return good_ && now - goodLast_ <= SKY_GAP_MS && goodLast_ - goodSince_ >= STUCK_MS &&
           (!colds_ || now - coldAt_ >= COLD_EVERY_MS);
  }
  // Cold started (also by a command): what was downloaded is gone.
  void coldStarted(uint32_t now) {
    coldAt_ = now;
    colds_ = true;
    good_ = false;
    droveMs_ = 0;
    have_ = false;
    fails_ = 0;
  }

 private:
  uint32_t retryMs() const {
    const uint32_t ms = RETRY_MS << (fails_ < 6 ? fails_ - 1 : 5);
    return ms < EVERY_MS ? ms : EVERY_MS;
  }
  uint32_t at_ = 0, coldAt_ = 0, goodSince_ = 0, goodLast_ = 0;
  uint32_t droveAt_ = 0, droveMs_ = 0, noFixS_ = 0;
  uint8_t bad_ = 0;
  uint8_t fails_ = 0;
  bool have_ = false, colds_ = false, good_ = false, ign_ = false, drive_ = false, drove_ = false;
};

}  // namespace gnss
