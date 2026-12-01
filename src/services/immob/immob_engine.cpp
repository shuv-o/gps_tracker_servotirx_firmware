// Immobilizer state machine - see immob_engine.h (web portal docs/DIAGNOSTICS.md §2).
#include "services/immob/immob_engine.h"

namespace immob {

typedef std::lock_guard<std::mutex> Guard;

// Samples further apart than this do not count as "continuously" stationary (the app task
// stalled or the glue stopped feeding): the 10 s window restarts.
static constexpr uint32_t MAX_GAP_MS = 3000;

const char* stateName(State s) {
  switch (s) {
    case State::Pending: return "pending";
    case State::On: return "on";
    default: return "off";
  }
}

bool pinAllowed(int gpio) {
  static const int OK[] = {1, 2, 6, 9, 38, 39, 40, 41, 42, 47, 48};
  for (int p : OK)
    if (p == gpio) return true;
  return false;
}

bool Engine::still(const Sample& s) {
  if (!s.gnssValid && !s.obdKmhValid) return false;                // no speed information
  if (s.gnssValid && !(s.gnssKmh < STILL_KMH)) return false;       // (NaN fails too)
  if (s.obdKmhValid && !(s.obdKmh < STILL_KMH)) return false;
  if (s.rpmValid && !(s.rpm <= IDLE_MAX_RPM)) return false;        // engine revving
  return true;
}

void Engine::begin() {
  Guard g(_mtx);
  _st = State::Off;
  if (!_fitted) return;
  _p.relay(false);  // released level before anything else
  uint8_t v = 0;
  if (!_p.load(&v)) return;
  if (v == (uint8_t)State::On) {
    _st = State::On;
    _p.relay(true);
    _p.log(3, "immobilizer: saved state restored");  // the state itself is E2EE-class
  } else if (v == (uint8_t)State::Pending) {
    _st = State::Pending;
    _p.log(3, "immobilizer: saved state restored");
  } else if (v != (uint8_t)State::Off) {
    _p.erase();  // unknown record: fail safe (released)
    _p.log(1, "immobilizer: invalid saved state erased");
  }
}

bool Engine::set(State s) {
  if (s == State::Off) _p.relay(false);  // release first: never wait for storage
  bool saved = _p.save((uint8_t)s);
  if (!saved && s == State::Pending) return false;  // refuse: a reboot would forget it
  if (s == State::On) _p.relay(true);
  _st = s;
  _stillOn = false;
  _dirty = !saved;
  if (!saved) _p.log(1, "immobilizer state not saved - retrying");
  return true;
}

bool Engine::command(const std::string& sub, std::string& out) {
  if (!_fitted) {
    out = "immobilizer not fitted";
    return false;
  }
  bool changed = false;
  State now;
  {
    Guard g(_mtx);
    if (sub == "on") {
      if (_st == State::Off) {
        if (!set(State::Pending)) {
          out = "storage error";
          return false;
        }
        changed = true;
      }
    } else if (sub == "off") {
      if (_st != State::Off) {
        set(State::Off);
        changed = true;
      }
    } else if (sub != "status") {
      out = "usage: immobilize on|off|status";
      return false;
    }
    now = _st;
  }
  out = std::string("state ") + stateName(now);
  if (changed) _p.changed(now);
  return true;
}

void Engine::step(const Sample& s) {
  if (!_fitted) return;
  {
    Guard g(_mtx);
    if (_dirty && _p.save((uint8_t)_st)) {
      _dirty = false;
      _p.log(3, "immobilizer state saved");
    }
    bool gap = s.ms - _lastMs > MAX_GAP_MS;  // not observed continuously
    _lastMs = s.ms;
    if (_st != State::Pending || !still(s)) {
      _stillOn = false;
      return;
    }
    if (!_stillOn || gap) {  // (re)start the 10 s window at this sample
      _stillOn = true;
      _stillSince = s.ms;
      return;
    }
    if (s.ms - _stillSince < STILL_MS) return;
    set(State::On);
  }
  _p.changed(State::On);
}

void Engine::factoryReset() {
  Guard g(_mtx);
  if (_fitted) _p.relay(false);
  _p.erase();
  _st = State::Off;
  _stillOn = false;
  _dirty = false;
}

State Engine::state() {
  Guard g(_mtx);
  return _st;
}

}  // namespace immob
