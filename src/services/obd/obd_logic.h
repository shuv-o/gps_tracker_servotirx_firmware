#pragma once
// Two decisions of the OBD service without hardware (pure, host-tested in test/obd_host).
// Since 1.8.3.
//
// ReplyWatch: does this car answer at all? Some cars do not (diagnosis over K-line only, or only
// in the maker's own language), and their owner looked at empty gauges without a reason. "No
// answer" is normal while the ignition is off, so an attempt counts only while GNSS shows the
// vehicle driving. The result goes into `info` as obd.reply (docs/MQTT_PROTOCOL.md).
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
