#pragma once
// Which live satellite positions are believed at once (pure, host-tested in test/sky_host).
// Since 1.8.2.
//
// FixFilter: a reflected signal (tall buildings, a garage ramp) can put a fix hundreds of metres
// away for a few seconds. Before, only the odometer left such a jump out; the map showed a spike
// and a geofence could raise a false alert. Now a position the vehicle cannot have reached waits
// until the next ones confirm it (3 records over 5 s), and a weak fix (2D, HDOP > 4) right
// after a good one waits for a better one. Nothing waits longer than MAX_HOLD_MS: a real move
// (ferry, tow, wrong first fix) is always accepted, only a few seconds later.
//
// MoveCheck (1.8.8): a receiver with a weak signal reports speeds of 5-15 km/h for a vehicle that
// stands. With the ignition off such a speed alone woke the tracker, sent "moving" positions and
// asked the car's computer again and again. So while the engine is not known to run, a speed is
// believed only after the vehicle has really left its place (two fixes beyond farM). Towing is
// still noticed, some 10-20 s later. The immobilizer and firmware updates use the raw speed.
//
// PlaceHold (1.8.14): a standing receiver wanders by 5-15 m, between buildings by 50 m, and a
// reflected signal throws it 50-100 m aside. FixFilter cannot tell that from a short drive. So
// while the vehicle stands, one averaged place is reported. Turning wheels end that at once;
// without them (engine off, no OBD-II) a speed with growing distance, or positions that stay
// elsewhere. Every contradiction ends after a bounded time: a theft is never hidden.
//
// AntennaWatch: a vehicle that drives for 8 min while not one satellite is received has an
// antenna problem (plug, cable, supply). Standing in a garage never counts.
#include <math.h>
#include <stdint.h>

namespace gnss {

inline double metresBetween(double la1, double lo1, double la2, double lo2) {
  const double k = 111195.0, dla = (la2 - la1) * k;
  double dlo = lo2 - lo1;
  if (dlo > 180) dlo -= 360;
  if (dlo < -180) dlo += 360;
  dlo *= k * cos((la1 + la2) * 0.5 * 0.017453292519943295);
  return sqrt(dla * dla + dlo * dlo);
}

class MoveCheck {
 public:
  static constexpr uint32_t REST_MS = 180000;  // no way made for this long: it stands again (a red light does not count)
  static constexpr uint8_t HURRY = 10;         // quick looks in a row at a speed that is not confirmed
  static double farM(float hdop) { return hdop > 1.5f ? 40.0 * hdop : 60.0; }

  // Every accepted live fix. engineOn: the car itself says so, then every speed counts.
  // True: the vehicle moves.
  bool feed(uint32_t now, double lat, double lon, float kmh, float hdop, float moveKmh, bool engineOn) {
    const bool fast = kmh >= moveKmh;
    if (engineOn) {
      engine_ = true;
      return fast;
    }
    if (engine_) engine_ = moving_ = have_ = false;  // just switched off: it stands here
    const bool away = have_ && metresBetween(lat_, lon_, lat, lon) > farM(hdop);
    if (moving_) {
      if (away) place(now, lat, lon);
      if (now - at_ < REST_MS) return fast;
      moving_ = have_ = false;
    }
    if (!have_) {
      place(now, lat, lon);
      return false;
    }
    if (!fast) {
      // its place, averaged over the slow fixes
      lat_ += (lat - lat_) / 16;
      double d = lon - lon_;
      if (d > 180) d -= 360;
      if (d < -180) d += 360;
      lon_ += d / 16;
      far_ = tries_ = 0;
      return false;
    }
    if (tries_ < HURRY) tries_++;
    far_ = away ? far_ + 1 : 0;
    if (far_ < 2) return false;
    place(now, lat, lon);
    return moving_ = true;
  }
  // A speed waits for its confirmation: look again in 2 s, not in 30 (bounded).
  bool hurry() const { return far_ || (tries_ && tries_ < HURRY); }

 private:
  void place(uint32_t now, double lat, double lon) {
    have_ = true;
    lat_ = lat;
    lon_ = lon;
    at_ = now;
    far_ = tries_ = 0;
  }
  double lat_ = 0, lon_ = 0;  // standing: its place; moving: the last point it got away from
  uint32_t at_ = 0;
  uint8_t far_ = 0, tries_ = 0;
  bool have_ = false, moving_ = false, engine_ = false;
};

class FixFilter {
 public:
  static constexpr uint32_t GAP_MS = 60000;      // older than this: nothing to compare with
  static constexpr uint32_t WEAK_WAIT_MS = 8000;
  static constexpr uint32_t CONFIRM_MS = 5000, MAX_HOLD_MS = 20000;
  static constexpr uint8_t CONFIRM = 3;
  static constexpr float WEAK_HDOP = 4.0f;

  static bool weak(int fixMode, float hdop) { return fixMode < 3 || hdop > WEAK_HDOP; }

  // Feed every live fix. speedKmh: of the vehicle if known, else of the fix. True: use it.
  // jitterM: how far a position may be off without any movement (jitterFor).
  bool feed(uint32_t now, double lat, double lon, float speedKmh, bool isWeak, float jitterM = 50) {
    const float before = speed_;
    if (!have_ || now - last_ > GAP_MS) return take(now, lat, lon, speedKmh, isWeak);
    const float v = speedKmh > before ? speedKmh : before;
    if (metresBetween(lat_, lon_, lat, lon) <= reach(now - last_, v, jitterM)) {
      n_ = 0;
      // a good fix a moment ago is worth more than a weak one now
      if (isWeak && !weak_ && now - last_ < WEAK_WAIT_MS) return false;
      return take(now, lat, lon, speedKmh, isWeak);
    }
    if (!n_) holdSince_ = now;
    if (!n_ || metresBetween(cLat_, cLon_, lat, lon) > reach(now - cAt_, speedKmh, jitterM)) {
      n_ = 0;
      firstAt_ = now;
    }
    n_++;
    cLat_ = lat;
    cLon_ = lon;
    cAt_ = now;
    if ((n_ >= CONFIRM && now - firstAt_ >= CONFIRM_MS) || now - holdSince_ >= MAX_HOLD_MS)
      return take(now, lat, lon, speedKmh, isWeak);
    return false;
  }
  bool jumping() const { return n_ > 0; }
  // 30 m with a good sky, 50 m (as before 1.8.14) with a poor one.
  static float jitterFor(float hdop) { return hdop >= 3 ? 50.0f : hdop > 1 ? 20 + 10 * hdop : 30.0f; }

 private:
  // How far a vehicle can come: 1.3 times its speed plus hard acceleration, and the jitter.
  static double reach(uint32_t ms, float kmh, float jitterM) {
    if (kmh > 250) kmh = 250;
    const double t = ms / 1000.0;
    return jitterM + t * (kmh / 3.6 * 1.3) + (t < 3.2 ? 2.5 * t * t : 8.0 * t);
  }
  bool take(uint32_t now, double lat, double lon, float speedKmh, bool isWeak) {
    have_ = true;
    lat_ = lat;
    lon_ = lon;
    speed_ = speedKmh;
    weak_ = isWeak;
    last_ = now;
    n_ = 0;
    return true;
  }
  bool have_ = false, weak_ = false;
  double lat_ = 0, lon_ = 0, cLat_ = 0, cLon_ = 0;
  float speed_ = 0;
  uint32_t last_ = 0, cAt_ = 0, firstAt_ = 0, holdSince_ = 0;
  uint8_t n_ = 0;
};

class PlaceHold {
 public:
  enum class Wheels : uint8_t { Unknown, Still, Turning };  // the car's own speed, if it answers
  static constexpr uint32_t GAP_MS = 900000;    // silent for longer: nothing to hold on to
  static constexpr uint32_t SETTLE_MS = 15000;  // slow for this long = stands (car says nothing)
  static constexpr uint32_t AWAY_MS = 60000, AWAY_MAX_MS = 120000;  // elsewhere this long: believed
  static constexpr float FAR_M = 300;  // no reflection reaches that far for long
  static constexpr uint8_t YOUNG = 5, UNSURE = 20;  // fixes the place is made of
  static double leaveM(float hdop) { return clamp(20.0 * hdop, 25, 100); }
  static double farM(float hdop) { return clamp(30.0 * hdop, 40, 150); }

  // The car's wheels turn, also without a position (garage): the place is over.
  void release() {
    held_ = slow_ = false;
    away_ = run_ = 0;
  }

  // Every accepted live fix. True: it stands, and lat / lon are now the held place.
  // engineOff: known to be off, not just unknown.
  bool feed(uint32_t now, double& lat, double& lon, float hdop, float kmh, float moveKmh, Wheels wheels, bool engineOff) {
    if (now - last_ > GAP_MS) release();
    last_ = now;
    if (wheels == Wheels::Turning) {
      liar_ = false;
      release();
      return false;
    }
    const bool still = wheels == Wheels::Still && !liar_, slow = kmh < moveKmh;
    if (!held_) {
      if (!slow && !still) return slow_ = false;
      if (!slow_) slowAt_ = now;
      slow_ = true;
      if (!still && !engineOff && now - slowAt_ < SETTLE_MS) return false;
      held_ = true;
      away_ = run_ = 0;
      set(lat, lon, 1);
      return true;
    }
    const double d = metresBetween(lat_, lon_, lat, lon);
    // It drives off: a speed, and farther away with every fix. A reflection stays where it is.
    // Wheels said to stand still need more (on a truck with the ignition on, a wrong sensor).
    if (d > leaveM(hdop) && (still ? kmh >= 15 : !slow)) {
      if (!run_) runM_ = d;
      if (run_ < 250) run_++;
      if (run_ >= (still ? 5 : 3) && d - runM_ > 5) {
        if (still) liar_ = true;  // on a truck, or a sensor that always says 0: not held again at the next fix
        release();
        return false;
      }
    } else {
      run_ = 0;
    }
    if (d <= farM(hdop)) {
      away_ = 0;
      if (d <= leaveM(hdop)) mean(lat_, lon_, n_, lat, lon, 500);
    } else {
      if (!away_) awayAt_ = now;
      if (!away_ || metresBetween(cLat_, cLon_, lat, lon) > farM(hdop)) {
        cLat_ = lat;
        cLon_ = lon;
        cN_ = cAll_ = 1;
        cAt_ = now;
      } else {
        if (cAll_ < 250) cAll_++;
        mean(cLat_, cLon_, cN_, lat, lon, 8);  // it may still be rolling to its place
      }
      away_ = 1;
      const uint32_t slowly = still ? 2 : 1, same = now - cAt_;
      const uint32_t need = n_ < YOUNG ? 5000 : d > FAR_M ? 10000 : AWAY_MS * slowly;
      // stopped during a reflection: the place is made of a few wrong fixes, and now more say otherwise
      const bool outvoted = n_ < UNSURE && cAll_ > n_ && same >= 8000;
      if (outvoted || (cN_ >= 3 && same >= need)) {  // it stands there now (or the first fixes were wrong)
        set(cLat_, cLon_, 3);
        away_ = run_ = 0;
      } else if (now - awayAt_ >= (d > FAR_M ? 20000 : AWAY_MAX_MS * slowly)) {  // nowhere for long: it moves
        release();
        return false;
      }
    }
    lat = lat_;
    lon = lon_;
    return true;
  }
  bool held() const { return held_; }
  bool wheelsLie() const { return liar_; }  // said 0 km/h while it was clearly carried along
  bool away() const { return away_; }  // the newest fix contradicts the place

  // In how many ms to look again while something contradicts the place, 0 = no hurry. Bounded:
  // every look wakes the modem of a parked car.
  uint32_t lookAgainMs(uint32_t now) {
    if (!held_ || (!away_ && !run_)) return 0;
    if (now - looksAt_ > 1800000) looksAt_ = now, looks_ = 0;
    if (looks_ >= 40) return 0;
    looks_++;
    return run_ ? 2000 : 10000;
  }

 private:
  static double clamp(double v, double lo, double hi) { return v < lo ? lo : v > hi ? hi : v; }
  static double lonDiff(double d) { return d > 180 ? d - 360 : d < -180 ? d + 360 : d; }
  void set(double lat, double lon, uint16_t n) {
    lat_ = lat;
    lon_ = lon;
    n_ = n;
  }
  // Mean of the last `most` fixes; for the place of nearly all, so that it gets calmer with time.
  static void mean(double& la, double& lo, uint16_t& n, double lat, double lon, uint16_t most) {
    if (n < most) n++;
    la += (lat - la) / n;
    lo += lonDiff(lon - lo) / n;
    lo = lonDiff(lo);
  }
  double lat_ = 0, lon_ = 0, cLat_ = 0, cLon_ = 0, runM_ = 0;
  uint32_t last_ = 0, slowAt_ = 0, awayAt_ = 0, cAt_ = 0, looksAt_ = 0;
  uint16_t n_ = 0, cN_ = 0;
  uint8_t run_ = 0, away_ = 0, looks_ = 0, cAll_ = 0;
  bool held_ = false, slow_ = false, liar_ = false;
};

class AntennaWatch {
 public:
  static constexpr uint32_t FAULT_MS = 8 * 60000UL;
  static constexpr uint32_t GAP_MS = 150000;  // samples further apart are not one drive
  // A sky sample (gnss_sky.h) was taken.
  void sample(uint32_t now, bool valid, uint8_t withSignal, bool driving) {
    if (valid && withSignal) return received();
    if (!driving) { on_ = false; return; }
    if (!valid) return;
    if (!on_ || now - last_ > GAP_MS) since_ = now;
    on_ = true;
    last_ = now;
    if (now - since_ >= FAULT_MS) fault_ = true;
  }
  void received() { on_ = fault_ = false; }
  // Stays while parked, until a satellite is received.
  bool fault() const { return fault_; }

 private:
  uint32_t since_ = 0, last_ = 0;
  bool on_ = false, fault_ = false;
};

}  // namespace gnss
