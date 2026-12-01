#pragma once
// Immobilizer state machine - normative spec: web portal docs/DIAGNOSTICS.md §2.
// Behaviourally identical to tools/virtual_tracker.py (ImmobilizerEngine).
//
// A relay on a tracker GPIO cuts the starter / fuel circuit. The tracker - not the portal -
// enforces the safety rules:
//
//   Fitted        only when config immob_gpio is a pin this board can drive safely
//                 (pinAllowed); otherwise every command answers "immobilizer not fitted" and
//                 the GPIO is never touched. immob_active_high selects the engaged level.
//   States        off -> pending -> on, persisted (NVS "immob"), sealed e2e/event
//                 {"ev":"immobilizer","d":{"state":...}} on every change; the command answer
//                 is "state off|pending|on".
//   on            never cuts a moving vehicle: the state becomes `pending`; the relay engages
//                 only after the vehicle was stationary for STILL_MS (10 s) continuously:
//                   * every speed source that is valid (GNSS fix, OBD PID 0D) reads
//                     < STILL_KMH (5 km/h) - and at least one source must be valid: with no
//                     speed information at all the tracker cannot prove the car stands still,
//                     so it stays pending (fail closed; e.g. no GNSS fix in a garage and no
//                     OBD speed);
//                   * when OBD reports the engine speed, the engine is off or idling
//                     (rpm <= IDLE_MAX_RPM).
//                 Any sample that breaks the condition restarts the 10 s. Already pending /
//                 on: no change.
//   off           releases the relay immediately (also from pending), whatever the speed.
//   status        reports only (member class; on/off are admin class: signer org).
//   Persistence   a reboot restores the state: `on` re-engages the relay at boot (the car was
//                 stationary when it engaged and stays immobilized), `pending` stays pending
//                 and needs a fresh 10 s of evidence. begin() drives the released level
//                 BEFORE reading the saved state, so a crash loop never leaves the output
//                 floating or engaged by accident. If saving "off" fails the relay is still
//                 released and the save is retried every step (an unsaved "on" would
//                 otherwise re-engage after a reboot); a failed save of "pending" refuses the
//                 command ("storage error") and nothing changes.
//   Factory reset (e2ee factory-reset confirm, new owner) releases the relay and erases the
//                 saved state.
//
// Pure C++ (std only): the device glue (immob.cpp) implements Platform with NVS, the GPIO
// and the message bus and feeds one Sample per second; the host test (test/immob_host)
// drives every rule with a fake clock. Thread safe (one mutex); Platform::changed is called
// outside the lock (it publishes the event and the sealed info, which reads state()).
#include <stdint.h>

#include <mutex>
#include <string>

namespace immob {

enum class State : uint8_t { Off = 0, Pending = 1, On = 2 };
const char* stateName(State s);

constexpr float STILL_KMH = 5.0f;        // "not moving" below this
constexpr uint32_t STILL_MS = 10000;     // ... continuously for this long
constexpr float IDLE_MAX_RPM = 1500.0f;  // engine off (0) or idling (cold idle ~1200 rpm)

// ESP32-S3 GPIOs that may drive the relay on this board (Nabil V0.3, include/board_pins.h):
// not used by the modem / CAN / LED, not a strapping pin (0, 3, 45, 46), not USB (19, 20),
// not flash / octal PSRAM (26-37), not UART0 (43, 44: the ROM prints boot messages there,
// which would toggle the relay at every reset).
bool pinAllowed(int gpio);

struct Sample {
  uint32_t ms = 0;  // monotonic milliseconds
  bool gnssValid = false;
  float gnssKmh = 0;
  bool obdKmhValid = false;
  float obdKmh = 0;
  bool rpmValid = false;  // OBD reports the engine speed
  float rpm = 0;
};

class Platform {
 public:
  virtual ~Platform() {}
  virtual bool load(uint8_t* state) = 0;   // false = nothing saved
  virtual bool save(uint8_t state) = 0;
  virtual void erase() = 0;
  virtual void relay(bool engaged) = 0;    // drive the GPIO (engaged / released level)
  virtual void changed(State s) {}         // sealed event + info (outside the lock)
  virtual void log(int level, const char* msg) {}  // 1 error 2 warn 3 info
};

class Engine {
 public:
  Engine(Platform& p, bool fitted) : _p(p), _fitted(fitted) {}
  // Released level first, then the saved state (on -> relay engaged again).
  void begin();
  // "on" | "off" | "status" (lower case). out = "state <name>" or the refusal.
  bool command(const std::string& sub, std::string& out);
  // Periodic evaluation (glue: every second): pending -> on, retry of a failed save.
  void step(const Sample& s);
  // E2EE factory reset: relay released, saved state erased.
  void factoryReset();
  State state();
  bool fitted() const { return _fitted; }
  // Safety condition of one sample (no timing): stationary and engine off / idling.
  static bool still(const Sample& s);

 private:
  bool set(State s);  // under lock; false = could not save (pending) -> unchanged

  Platform& _p;
  const bool _fitted;
  std::mutex _mtx;
  State _st = State::Off;
  bool _stillOn = false;  // condition held since _stillSince
  uint32_t _stillSince = 0;
  uint32_t _lastMs = 0;   // previous sample
  bool _dirty = false;    // saved state differs from _st (retry in step)
};

}  // namespace immob
