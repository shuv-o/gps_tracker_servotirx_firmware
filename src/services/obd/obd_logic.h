#pragma once
// Decisions of the OBD service without hardware (pure, host-tested in test/obd_host).
// Since 1.8.3.
//
// ReplyWatch: does this car answer at all? Some cars do not (diagnosis over K-line only, or only
// in the maker's own language), and their owner looked at empty gauges without a reason. "No
// answer" is normal while the ignition is off, so an attempt counts only while GNSS shows the
// vehicle driving. The result goes into `info` as obd.reply (docs/MQTT_PROTOCOL.md).
//
// BusMemory, ProbeWait (1.8.4): what a restart must not forget, so that a parked car is not asked
// at other bitrates and again every minute after each restart (offline restarts: 48 a day).
//
// WakePace (1.8.5): how soon a waking car is asked whether its ignition is on.
//
// fuelLph: fuel flow from the air flow, for cars without PID 5E.
#include <stdint.h>

namespace obd {

enum class Reply : uint8_t {
  Unknown,  // not known yet
  Ok,       // answers standard OBD-II questions
  None,     // CAN traffic on the port, but nobody answers
  Refused,  // the engine unit answers, but refuses the standard questions
  NoCan,    // driving, and no CAN traffic on the port at all
};

inline const char* replyName(Reply r) {
  switch (r) {
    case Reply::Ok:      return "ok";
    case Reply::None:    return "none";
    case Reply::Refused: return "refused";
    case Reply::NoCan:   return "no_can";
    default:             return nullptr;
  }
}

// Did errors happen WHILE listening (= wrong bitrate, never transmit)? Only new ones count: the
// receive error counter survives a new configuration and, on a silent bus, nothing lowers it. A
// few errors from the moment the car fell asleep kept the tracker from ever asking again, and the
// engine was shown off for whole drives (seen 2027-01-01, fixed in 1.8.8).
// recBefore / recAfter: error counter at both ends; lec: last error code since the first reading
// (0 = none, 7 = nothing happened).
inline bool listenErrors(uint8_t recBefore, uint8_t recAfter, uint8_t lec) {
  return recAfter > recBefore || (lec != 0 && lec != 7);
}

inline bool replyNever(Reply r) { return r == Reply::None || r == Reply::Refused || r == Reply::NoCan; }

// Refusal that will not change by waiting: service or sub-function not supported. Others (busy,
// conditions not correct) are normal while a car starts.
inline bool finalRefusal(uint8_t nrc) { return nrc == 0x11 || nrc == 0x12; }

class ReplyWatch {
 public:
  static constexpr uint8_t TRIES = 3;       // failed attempts while driving
  static constexpr uint32_t RETRY_MS = 20000, SETTLED_MS = 300000;

  explicit ReplyWatch(uint8_t stored = 0) { load(stored); }
  void load(uint8_t stored) {
    r_ = stored <= (uint8_t)Reply::NoCan ? (Reply)stored : Reply::Unknown;
    restart();
  }
  Reply get() const { return r_; }
  bool settled() const { return replyNever(r_); }
  // Shortest time between attempts caused by bus traffic or movement: a car that never answers
  // is not asked every 20 s for whole journeys.
  uint32_t retryMs() const { return settled() ? SETTLED_MS : RETRY_MS; }

  // All return true when the result changed (store and report it).
  bool answered() { restart(); return set(Reply::Ok); }
  // The tracker was plugged in again: maybe another car.
  bool replugged() { restart(); return set(Reply::Unknown); }
  bool failed(bool driving, bool heard, bool refused) {
    if (refused) {
      if (refused_ < TRIES) refused_++;
      return refused_ >= TRIES && set(Reply::Refused);
    }
    // A car that has answered stays "ok" until the tracker is plugged in again: silence while
    // moving then means a tow truck or a ferry, not another car.
    if (!driving || r_ == Reply::Ok) return false;
    heard_ |= heard;
    if (failed_ < TRIES) failed_++;
    if (failed_ < TRIES) return false;
    if (r_ == Reply::Refused) return false;                 // says more than silence
    if (r_ == Reply::None && !heard_) return false;         // traffic was heard before
    return set(heard_ ? Reply::None : Reply::NoCan);
  }

 private:
  void restart() { failed_ = refused_ = 0; heard_ = false; }
  bool set(Reply r) {
    if (r_ == r) return false;
    r_ = r;
    return true;
  }
  Reply r_ = Reply::Unknown;
  uint8_t failed_ = 0, refused_ = 0;
  bool heard_ = false;
};

// Bitrate and id length the car answered with, kept over restarts. "In doubt" = search everything
// again: plugged in again, a manual rescan, or bus errors at the remembered bitrate.
class BusMemory {
 public:
  uint32_t pack() const { return kbps_ | (ext_ ? 0x10000u : 0); }
  void load(uint32_t v) {
    const uint16_t k = v & 0xFFFF;
    kbps_ = k == 500 || k == 250 ? k : 0;
    ext_ = kbps_ && (v & 0x10000u);
    doubt_ = false;
  }
  // true = changed: store it
  bool found(uint16_t kbps, bool ext) {
    const uint32_t before = pack();
    kbps_ = kbps;
    ext_ = ext;
    doubt_ = false;
    return pack() != before;
  }
  void doubt() { doubt_ = true; }
  bool certain() const { return kbps_ && !doubt_; }
  uint16_t kbps() const { return kbps_; }
  bool ext() const { return ext_; }

 private:
  uint16_t kbps_ = 0;
  bool ext_ = false, doubt_ = false;
};

// Seconds until the next question to a silent car: doubles from min to max, and goes on where it
// was after a deliberate restart (kept = value from RTC memory, 0 = none).
class ProbeWait {
 public:
  int32_t start(int32_t kept, int32_t min, int32_t max) { return s_ = clamp(kept, min, max); }
  int32_t unanswered(int32_t min, int32_t max) { return s_ = clamp(s_ > max / 2 ? max : s_ * 2, min, max); }
  int32_t reset(int32_t min) { return s_ = min; }
  int32_t get() const { return s_; }

 private:
  static int32_t clamp(int32_t v, int32_t min, int32_t max) { return v > max ? (max > min ? max : min) : v < min ? min : v; }
  int32_t s_ = 0;
};

// When a parked car wakes up (door, key), its bus starts to talk after a silence. The driver
// starts the engine some time after that, so for FAST_FOR_MS the car is asked every FAST_MS
// instead of every 20 s. A sleeping car is never woken by this: it is asked only while it
// talks. Traffic after the ignition went off is the car going to sleep, not waking up.
class WakePace {
 public:
  static constexpr uint32_t QUIET_MS = 60000, FAST_FOR_MS = 120000, FAST_MS = 5000;

  void heard(uint32_t now) {  // a burst of frames while the ignition is off
    if (!any_ || now - last_ >= QUIET_MS) { awake_ = true; wokeAt_ = now; }
    any_ = true;
    last_ = now;
  }
  void ignitionOff(uint32_t now) { any_ = true; last_ = now; awake_ = false; }
  bool waking(uint32_t now) {
    if (awake_ && now - wokeAt_ >= FAST_FOR_MS) awake_ = false;
    return awake_;
  }
  // normalMs = ReplyWatch::retryMs(); a car that never answers keeps its long pause, and one
  // whose bus is not known yet is not searched more often.
  uint32_t retryMs(uint32_t now, uint32_t normalMs, bool settled, bool busKnown) {
    return waking(now) && !settled && busKnown && FAST_MS < normalMs ? FAST_MS : normalMs;
  }

 private:
  uint32_t last_ = 0, wokeAt_ = 0;
  bool any_ = false, awake_ = false;
};

// Litres per hour from the air flow (g/s); < 0 = this fuel can not be estimated so. A petrol
// engine keeps a fixed mixture, corrected by the commanded lambda; a diesel does not (only
// PID 5E helps there), and for gas a litre means nothing. fuelType = PID 51, -1 = not reported.
// lambda = PID 44, <= 0 = not known; values outside a running engine's range are ignored.
inline float fuelLph(float maf, float lambda, int fuelType) {
  float afr, gramsPerLitre;
  switch (fuelType) {
    case -1: case 0: case 1: case 9: case 17: case 20: case 21: case 22:  // petrol, petrol hybrids
      afr = 14.7f; gramsPerLitre = 745.0f; break;
    case 3: case 11: case 18:                                             // ethanol
      afr = 9.0f; gramsPerLitre = 789.0f; break;
    default: return -1;
  }
  if (!(maf >= 0)) return -1;
  if (!(lambda >= 0.7f && lambda <= 1.3f)) lambda = 1;
  return maf * 3600.0f / (afr * lambda * gramsPerLitre);
}

// Fuel of one trip. Without any source it is not known, which is not the same as 0 litres.
class TripFuel {
 public:
  void add(float lph, bool measured, float seconds) {
    if (!(lph >= 0)) return;
    known_ = true;
    estimated_ |= !measured;
    litres_ += lph * seconds / 3600.0f;
  }
  bool known() const { return known_; }
  float litres() const { return litres_; }
  const char* source() const { return estimated_ ? "est" : "rate"; }

 private:
  bool known_ = false, estimated_ = false;
  float litres_ = 0;
};

}  // namespace obd
