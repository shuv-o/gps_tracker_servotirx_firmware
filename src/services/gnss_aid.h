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
//  - since 1.8.9 (drive of 2027-01-01 without a position although up to 19 satellites were heard; a
//    cold start brought the fix in 3 min, but after the drive): with the engine on, satellites heard
//    for HEARD_MS and no fix for HEARD_NOFIX_S is enough, moving or not. Fixes are normal at C/N0
//    22-26 on that antenna, so a healthy receiver has one by then. Parked, 5 min of good signals
//    are enough instead of 10. And a restart of the tracker no longer starts the waiting again
//    (the receiver runs on in the modem): kept() / restore();
//  - since 1.8.12 (drive of 2027-01-02: 12 min without a position after a night in a garage, with 3-4
//    satellites at C/N0 18-24, so no rule above applied): when the engine goes on and there was no
//    fix for START_NOFIX_S, the receiver is cold started at once, if the tracker is online to download
//    fresh assistance data right after it. What it knew is too old to help, so little is lost. And
//    while the engine is on, fewer and weaker satellites count as heard;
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
  static constexpr uint32_t STUCK_MS = 5 * 60000UL;      // good signals and no fix
  static constexpr uint32_t COLD_EVERY_MS = 6 * 3600000UL;
  static constexpr uint32_t SKY_GAP_MS = 120000;         // samples further apart are not "on end"
  static constexpr uint8_t GOOD_SATS = 5, GOOD_CN0 = 28;
  static constexpr uint8_t KEEP_SATS = 4, KEEP_CN0 = 25;       // enough to go on once it began
  static constexpr uint32_t DRIVE_STUCK_MS = 5 * 60000UL;      // moving time without a fix
  static constexpr uint32_t DRIVE_NOFIX_S = 15 * 60;           // and no fix for this long (no tunnel)
  static constexpr uint8_t HEARD_SATS = 4, HEARD_CN0 = 18;  // until 1.8.11: 5, 22
  static constexpr uint32_t HEARD_MS = 2 * 60000UL;            // heard this long with the engine on
  static constexpr uint32_t HEARD_NOFIX_S = 10 * 60;           // and no fix for this long
  static constexpr uint32_t DRIVE_COLD_MS = 3600000UL;         // between two cold starts with the engine on
  static constexpr uint32_t START_NOFIX_S = 2 * 3600;          // engine on after this long without a fix
  static constexpr uint32_t START_AGAIN_MS = 15 * 60000UL;     // that one did not help (still inside)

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
    good_.feed(now, s.valid && s.withSignal >= (good_.on ? KEEP_SATS : GOOD_SATS) &&
                        s.cn0Top4 >= (good_.on ? KEEP_CN0 : GOOD_CN0));
    heard_.feed(now, s.valid && s.withSignal >= HEARD_SATS && s.cn0Top4 >= HEARD_CN0);
  }
  // Every poll without a fix: how long the vehicle has been moving (stops do not count), and
  // since when its engine is on.
  void drive(uint32_t now, bool driving, uint32_t noFixS, bool ignition) {
    if (ignition && !engine_) { engineAt_ = now; start_ = true; }
    if (!ignition) start_ = false;
    engine_ = ignition;
    if (driving && drove_ && now - droveAt_ <= SKY_GAP_MS) droveMs_ += now - droveAt_;
    drove_ = driving;
    droveAt_ = now;
    noFixS_ = noFixS;
  }
  void gotFix() { good_.on = heard_.on = drove_ = engine_ = start_ = false; droveMs_ = noFixS_ = 0; }
  // online: assistance data can be downloaded right after it.
  bool wantCold(uint32_t now, bool online) const {
    if (wantStart(now, online)) return true;
    if (!colds_ || now - coldAt_ >= (startCold_ ? START_AGAIN_MS : DRIVE_COLD_MS)) {
      if (droveMs_ >= DRIVE_STUCK_MS && noFixS_ >= DRIVE_NOFIX_S) return true;
      if (engine_ && now - engineAt_ >= HEARD_MS && heard_.ms(now) >= HEARD_MS && noFixS_ >= HEARD_NOFIX_S) return true;
    }
    return good_.ms(now) >= STUCK_MS && (!colds_ || now - coldAt_ >= COLD_EVERY_MS);
  }

  // What a restart of the tracker must not forget while the receiver runs on (RTC memory).
  struct Kept {
    uint32_t noFixS, droveMs, coldAgoS;  // coldAgoS: 0 = none yet
  };
  Kept kept(uint32_t now, uint32_t noFixS) const {
    return {noFixS, droveMs_, colds_ ? (now - coldAt_) / 1000 + 1 : 0};
  }
  void restore(uint32_t now, const Kept& k) {
    droveMs_ = k.droveMs < DRIVE_STUCK_MS ? k.droveMs : DRIVE_STUCK_MS;
    if (k.coldAgoS && k.coldAgoS < COLD_EVERY_MS / 1000) {
      coldAt_ = now - k.coldAgoS * 1000;
      colds_ = true;
    }
  }
  // Cold started (also by a command): what was downloaded is gone.
  void coldStarted(uint32_t now) {
    startCold_ = wantStart(now, true);
    start_ = false;
    coldAt_ = now;
    colds_ = true;
    good_.on = heard_.on = false;
    droveMs_ = 0;
    have_ = false;
    fails_ = 0;
  }

 private:
  // The first cold start of a drive. Not after one in the last hour (engine on and off again).
  bool wantStart(uint32_t now, bool online) const {
    return start_ && online && noFixS_ >= START_NOFIX_S && (!colds_ || now - coldAt_ >= DRIVE_COLD_MS);
  }
  // How long samples have been good on end. One bad sample is forgiven, two are not.
  struct Streak {
    uint32_t since = 0, last = 0;
    uint8_t bad = 0;
    bool on = false;
    void feed(uint32_t now, bool ok) {
      if (!ok) {
        if (on && ++bad >= 2) on = false;
        return;
      }
      bad = 0;
      if (!on || now - last > SKY_GAP_MS) since = now;
      on = true;
      last = now;
    }
    uint32_t ms(uint32_t now) const { return on && now - last <= SKY_GAP_MS ? last - since : 0; }
  };
  uint32_t retryMs() const {
    const uint32_t ms = RETRY_MS << (fails_ < 6 ? fails_ - 1 : 5);
    return ms < EVERY_MS ? ms : EVERY_MS;
  }
  Streak good_, heard_;
  uint32_t at_ = 0, coldAt_ = 0, engineAt_ = 0;
  uint32_t droveAt_ = 0, droveMs_ = 0, noFixS_ = 0;
  uint8_t fails_ = 0;
  bool have_ = false, colds_ = false, engine_ = false, ign_ = false, drive_ = false, drove_ = false;
  bool start_ = false;      // the engine went on and no fix since
  bool startCold_ = false;  // the last cold start was the one at the start of a drive
};

// Under way: the wheels turned in the last KEEP_MS. A red light does not end it, so estimates of the
// place are renewed every minute in stop-and-go traffic too (1.8.12; until then a car that stood at
// the moment of the question waited 5 min).
// KeepPlace (1.8.15): in a garage the last satellite position is far better than a tower or Wi-Fi
// estimate, for days. Before, towers replaced it after KEEP_S, and the parked car jumped by hundreds
// of metres with every estimate. Now the way driven since that position is added up from the
// car's own speed: an estimate is used only if it is more exact than "last place plus that way". Without
// any way driven, only estimates that contradict the place again and again end it (towed without
// satellites). Since 1.8.16 each source is counted by itself: a coarse answer that happens to fit says
// nothing against an exact one that does not. A car that never answers may have driven off unnoticed:
// its place is given up sooner, and "has not moved" is never said.
class KeepPlace {
 public:
  enum class Knows : uint8_t {
    Way,    // the car tells its speed, or that its ignition is off
    Stood,  // it says nothing, but it stood at the last satellite position
    No,     // it says nothing and was moving: the rule of before 1.8.15
  };
  enum Source : uint8_t { Net, Tower };
  static constexpr float STAND_M = 20;         // way that is no driving (speed blips)
  static constexpr uint32_t FAR_MS = 120000;   // contradicted for this long ...
  static constexpr uint8_t FAR_N = 3;          // ... by this many estimates of one source in a row
  static constexpr uint32_t SAME_MS = 300000;  // a repeated answer counts again only after this
  static constexpr uint32_t MUTE_MS = 120000;  // engine on without a speed: it may have driven
  static constexpr float EXACT_M = 300;        // an estimate this good that fits clears all doubt

  // Every satellite position in use.
  void fix(float accM, Knows knows) {
    have_ = true;
    knows_ = knows;
    acc_ = accM;
    way_ = 0;
    mute_ = 0;
    far_[0] = far_[1] = Far();
  }
  // Every step. speedOk: kmh is the car's own, fresh speed.
  void drive(uint32_t now, bool speedOk, float kmh, bool ignition) {
    // the modem can keep this task busy for minutes (2G): that way counts too
    uint32_t ms = started_ ? now - at_ : 0;
    if (ms > 600000) ms = 600000;
    const float before = kmh_;
    started_ = true;
    at_ = now;
    kmh_ = speedOk ? kmh : 0;
    if (!have_) return;
    if (speedOk) {
      way_ += (kmh > before ? kmh : before) / 3.6f * ms / 1000.0f;
      mute_ = 0;
    } else if (ignition && (mute_ += ms) > MUTE_MS) {
      knows_ = Knows::No;
    }
  }
  // It has not moved since the last satellite position, and we know that.
  bool stands() const { return have_ && knows_ == Knows::Way && way_ < STAND_M; }
  // Ask for estimates more often. Ends by itself when none come any more.
  bool doubt(uint32_t now) const {
    for (const Far& f : far_)
      if (have_ && f.n && now - f.last < 600000) return true;
    return false;
  }

  // An estimate, distM away from the last satellite position. True: that position stays.
  bool keep(uint32_t now, Source src, double distM, double accM, uint32_t fixAgeS) {
    if (!have_) return false;
    if (accM <= 0) accM = 3000;
    Far& f = far_[src];
    if (distM <= accM) {  // no contradiction, and the place is far more exact
      f = Far();
      if (accM <= EXACT_M) far_[0] = far_[1] = Far();
      return true;
    }
    if (knows_ == Knows::No) return (fixAgeS < Aid::KEEP_S && way_ < STAND_M) || drop();
    if (way_ >= STAND_M && acc_ + way_ > accM) return drop();
    if (distM <= (knows_ == Knows::Way ? 3 * accM + 1000 : 1.5 * accM + 300)) {
      f = Far();
      return true;
    }
    const bool same = f.n && fabs(distM - f.m) < 1 && now - f.last < SAME_MS;
    if (!f.n) f.since = now;
    if (!same) {
      if (f.n < 250) f.n++;
      f.m = distM;
      f.last = now;
    }
    return f.n < FAR_N || now - f.since < FAR_MS || drop();
  }

  // Over a restart of the tracker (RTC memory; a power loss ends it).
  struct Kept { float acc, way; bool have; uint8_t knows; };
  Kept kept() const { return {acc_, way_, have_, (uint8_t)knows_}; }
  void restore(const Kept& k) {
    acc_ = k.acc;
    way_ = k.way;
    have_ = k.have;
    knows_ = k.knows > 1 ? Knows::No : (Knows)k.knows;
  }

 private:
  struct Far { double m = 0; uint32_t since = 0, last = 0; uint8_t n = 0; };
  bool drop() { return have_ = false; }
  Far far_[2];
  float acc_ = 0, way_ = 0, kmh_ = 0;
  uint32_t at_ = 0, mute_ = 0;
  Knows knows_ = Knows::No;
  bool have_ = false, started_ = false;
};

class UnderWay {
 public:
  static constexpr uint32_t KEEP_MS = 180000;
  bool feed(uint32_t now, bool driving) {
    if (driving) { on_ = true; at_ = now; }
    else if (on_ && now - at_ > KEEP_MS) on_ = false;
    return on_;
  }

 private:
  uint32_t at_ = 0;
  bool on_ = false;
};

}  // namespace gnss
