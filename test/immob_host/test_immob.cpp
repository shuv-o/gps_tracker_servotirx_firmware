// Host test: immobilizer state machine (src/services/immob/immob_engine.cpp), web portal
// docs/DIAGNOSTICS.md §2.
//
// The engine runs against an in-memory Platform (storage that survives a simulated reboot =
// a new Engine on the same store, a relay that records every level written, the change
// notifications) with a fake monotonic clock fed one sample per second like the app task.
#include <math.h>
#include <stdio.h>

#include <string>
#include <vector>

#include "services/immob/immob_engine.h"

using namespace immob;

static int g_fail = 0, g_pass = 0;
#define CHECK(cond, what)                                                         \
  do {                                                                            \
    if (cond) { g_pass++; }                                                       \
    else { g_fail++; printf("FAIL  %s  (%s:%d)\n", what, __FILE__, __LINE__); }   \
  } while (0)

struct Fake : Platform {
  bool has = false;
  uint8_t stored = 0;
  bool failSave = false;
  int saves = 0;
  std::vector<bool> levels;        // relay writes (true = engaged)
  std::vector<State> notes;        // changed() calls
  bool load(uint8_t* st) override {
    if (!has) return false;
    *st = stored;
    return true;
  }
  bool save(uint8_t st) override {
    if (failSave) return false;
    saves++;
    has = true;
    stored = st;
    return true;
  }
  void erase() override { has = false; }
  void relay(bool engaged) override { levels.push_back(engaged); }
  void changed(State s) override { notes.push_back(s); }
  bool engaged() const { return !levels.empty() && levels.back(); }
};

static Sample parked(uint32_t ms) {
  Sample s;
  s.ms = ms;
  s.gnssValid = true;
  s.gnssKmh = 0.4f;  // GNSS jitter while parked
  return s;
}
static Sample moving(uint32_t ms, float kmh) {
  Sample s = parked(ms);
  s.gnssKmh = kmh;
  return s;
}

static std::string cmd(Engine& e, const char* sub, bool* ok = nullptr) {
  std::string out;
  bool r = e.command(sub, out);
  if (ok) *ok = r;
  return out;
}

// run samples every second from t to t+secs (exclusive); returns the time after
static uint32_t feed(Engine& e, uint32_t t, int secs, Sample (*mk)(uint32_t)) {
  for (int i = 0; i < secs; i++, t += 1000) e.step(mk(t));
  return t;
}

static void testNotFitted() {
  Fake f;
  f.has = true;
  f.stored = (uint8_t)State::On;  // stale record from an earlier wiring
  Engine e(f, false);
  e.begin();
  bool ok = true;
  CHECK(cmd(e, "on", &ok) == "immobilizer not fitted" && !ok, "not fitted: on refused");
  CHECK(cmd(e, "status", &ok) == "immobilizer not fitted" && !ok, "not fitted: status refused");
  e.step(parked(1000));
  CHECK(f.levels.empty() && e.state() == State::Off && f.notes.empty(), "not fitted: GPIO never driven");
  CHECK(pinAllowed(9) && pinAllowed(48) && !pinAllowed(-1) && !pinAllowed(0) && !pinAllowed(10) &&
            !pinAllowed(17) && !pinAllowed(21) && !pinAllowed(43) && !pinAllowed(19) && !pinAllowed(35) &&
            !pinAllowed(46),
        "only free, non-strapping GPIOs");
}

static void testOnPendingOn() {
  Fake f;
  Engine e(f, true);
  e.begin();
  CHECK(f.levels.size() == 1 && !f.levels[0], "boot: released level first");
  bool ok = false;
  CHECK(cmd(e, "status", &ok) == "state off" && ok, "status off");
  // command while driving -> pending, relay untouched
  uint32_t t = feed(e, 1000, 3, [](uint32_t ms) { return moving(ms, 60); });
  CHECK(cmd(e, "on", &ok) == "state pending" && ok && e.state() == State::Pending && f.stored == 1 &&
            f.notes.size() == 1 && f.notes[0] == State::Pending,
        "on while moving -> pending (saved, event)");
  t = feed(e, t, 30, [](uint32_t ms) { return moving(ms, 60); });
  CHECK(e.state() == State::Pending && !f.engaged(), "never cuts while moving");
  CHECK(cmd(e, "on") == "state pending" && f.notes.size() == 1, "repeated on: no change, no event");
  // slows down: 4.9 km/h counts as stopped, 9 s is not enough
  t = feed(e, t, 9, [](uint32_t ms) { return moving(ms, 4.9f); });
  e.step(moving(t, 5.0f));  // 5 km/h is moving again -> window restarts
  t += 1000;
  t = feed(e, t, 10, parked);
  CHECK(e.state() == State::Pending && !f.engaged(), "10 s window restarts on any moving sample");
  e.step(parked(t));  // 10 s since the window started
  CHECK(e.state() == State::On && f.engaged() && f.stored == 2 && f.notes.back() == State::On,
        "stationary 10 s continuously -> on (relay engaged, saved, event)");
  t = feed(e, t + 1000, 5, [](uint32_t ms) { return moving(ms, 30); });
  CHECK(e.state() == State::On && f.engaged(), "on stays on");
  CHECK(cmd(e, "off", &ok) == "state off" && ok && !f.engaged() && f.stored == 0 && f.notes.back() == State::Off,
        "off releases immediately");
  CHECK(cmd(e, "off") == "state off" && f.notes.size() == 3, "repeated off: no event");
  std::string out;
  CHECK(!e.command("toggle", out) && out == "usage: immobilize on|off|status", "unknown sub refused");
}

static void testSources() {
  Sample s;
  s.ms = 1;
  CHECK(!Engine::still(s), "no speed source: not provably stationary (fail closed)");
  s.obdKmhValid = true;
  s.obdKmh = 0;
  CHECK(Engine::still(s), "OBD speed alone is enough");
  s.gnssValid = true;
  s.gnssKmh = 12;
  CHECK(!Engine::still(s), "GNSS says moving although OBD says 0");
  s.gnssKmh = 1;
  s.obdKmh = 7;
  CHECK(!Engine::still(s), "OBD says moving although GNSS says 1");
  s.obdKmh = 0;
  s.rpmValid = true;
  s.rpm = 2500;
  CHECK(!Engine::still(s), "engine revving: not idle");
  s.rpm = 800;
  CHECK(Engine::still(s), "idling");
  s.rpm = 0;
  CHECK(Engine::still(s), "engine off");
  s.gnssKmh = NAN;
  CHECK(!Engine::still(s), "NaN speed is not stationary");

  // pending with GNSS lost (garage): stays pending; gap in samples restarts the window
  Fake f;
  Engine e(f, true);
  e.begin();
  cmd(e, "on");
  uint32_t t = 1000;
  for (int i = 0; i < 30; i++, t += 1000) {
    Sample n;
    n.ms = t;
    e.step(n);
  }
  CHECK(e.state() == State::Pending, "no speed information: stays pending");
  t = feed(e, t, 5, parked);
  t += 20000;  // app task stalled: not observed
  e.step(parked(t));
  CHECK(e.state() == State::Pending, "a gap in the samples restarts the window");
  t = feed(e, t + 1000, 10, parked);
  CHECK(e.state() == State::On, "then 10 s observed -> on");
}

static void testRebootRestore() {
  Fake f;
  {
    Engine e(f, true);
    e.begin();
    cmd(e, "on");
    feed(e, 1000, 11, parked);
    CHECK(e.state() == State::On, "engaged before reboot");
  }
  f.levels.clear();
  f.notes.clear();
  Engine e2(f, true);  // reboot / power loss
  e2.begin();
  CHECK(f.levels.size() == 2 && !f.levels[0] && f.levels[1] && e2.state() == State::On && f.notes.empty(),
        "reboot: released level first, then on restored (no event)");
  // pending survives a reboot and needs fresh evidence
  cmd(e2, "off");
  {
    Engine e3(f, true);
    e3.begin();
    CHECK(e3.state() == State::Off && !f.engaged(), "off restored");
    cmd(e3, "on");
  }
  f.levels.clear();
  Engine e4(f, true);
  e4.begin();
  CHECK(e4.state() == State::Pending && f.levels.size() == 1 && !f.levels[0], "pending restored, relay released");
  feed(e4, 5000, 10, parked);
  CHECK(e4.state() == State::Pending, "pending after reboot needs a full 10 s");
  e4.step(parked(15000));
  CHECK(e4.state() == State::On, "then engages");
  // invalid stored value -> erased, off
  f.stored = 7;
  f.levels.clear();
  Engine e5(f, true);
  e5.begin();
  CHECK(e5.state() == State::Off && !f.has && f.levels.size() == 1 && !f.levels[0], "invalid record erased");
}

static void testStorageFailures() {
  Fake f;
  Engine e(f, true);
  e.begin();
  f.failSave = true;
  bool ok = true;
  CHECK(cmd(e, "on", &ok) == "storage error" && !ok && e.state() == State::Off && f.notes.empty(),
        "on refused when the request cannot be saved");
  f.failSave = false;
  cmd(e, "on");
  feed(e, 1000, 11, parked);
  CHECK(e.state() == State::On, "on");
  f.failSave = true;
  CHECK(cmd(e, "off", &ok) == "state off" && ok && !f.engaged() && f.stored == 2, "off releases even if not saved");
  e.step(parked(20000));
  CHECK(f.stored == 2, "retry fails while storage fails");
  f.failSave = false;
  e.step(parked(21000));
  CHECK(f.stored == 0, "off saved by the retry (no re-engage after a reboot)");
}

static void testFactoryReset() {
  Fake f;
  Engine e(f, true);
  e.begin();
  cmd(e, "on");
  feed(e, 1000, 11, parked);
  e.factoryReset();
  CHECK(e.state() == State::Off && !f.engaged() && !f.has, "factory reset releases and erases");
  Engine e2(f, true);
  e2.begin();
  CHECK(e2.state() == State::Off, "stays off after reboot");
}

int main() {
  testNotFitted();
  testOnPendingOn();
  testSources();
  testRebootRestore();
  testStorageFailures();
  testFactoryReset();
  printf("immob: %d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
