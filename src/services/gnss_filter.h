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
  bool feed(uint32_t now, double lat, double lon, float speedKmh, bool isWeak) {
    const float before = speed_;
    if (!have_ || now - last_ > GAP_MS) return take(now, lat, lon, speedKmh, isWeak);
    const float v = speedKmh > before ? speedKmh : before;
    if (metresBetween(lat_, lon_, lat, lon) <= reach(now - last_, v)) {
      n_ = 0;
      // a good fix a moment ago is worth more than a weak one now
      if (isWeak && !weak_ && now - last_ < WEAK_WAIT_MS) return false;
      return take(now, lat, lon, speedKmh, isWeak);
    }
    if (!n_) holdSince_ = now;
    if (!n_ || metresBetween(cLat_, cLon_, lat, lon) > reach(now - cAt_, speedKmh)) {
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

 private:
  // How far a vehicle can come: 1.3 times its speed plus hard acceleration, and 50 m of jitter.
  static double reach(uint32_t ms, float kmh) {
    if (kmh > 250) kmh = 250;
    return 50.0 + ms / 1000.0 * (kmh / 3.6 * 1.3 + 8.0);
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
