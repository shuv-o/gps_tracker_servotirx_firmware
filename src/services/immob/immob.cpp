// Immobilizer service - device glue (NVS, GPIO, samples, sealed event). Rules: immob_engine.h.
#include "services/immob/immob.h"

#include <Preferences.h>

#include "core/config.h"
#include "core/counters.h"
#include "core/log.h"
#include "core/msgbus.h"
#include "services/gnss.h"
#include "services/immob/immob_engine.h"
#include "services/obd/obd.h"
#include "services/power.h"
#include "services/reporter.h"

namespace immob {

static const char* TAG = "IMMOB";

class DevicePlatform : public Platform {
 public:
  Preferences nv;
  bool open = false;
  int pin = -1;
  bool activeHigh = true;

  bool load(uint8_t* st) override {
    if (!open || !nv.isKey("st")) return false;
    *st = nv.getUChar("st", 0);
    return true;
  }
  bool save(uint8_t st) override { return open && nv.putUChar("st", st) == 1; }
  void erase() override {
    if (open) nv.clear();
  }
  void relay(bool engaged) override {
    if (pin >= 0) digitalWrite(pin, engaged == activeHigh ? HIGH : LOW);
  }
  void changed(State s) override {
    CNT_INC(immob_changes);
    char d[32];
    snprintf(d, sizeof d, "{\"state\":\"%s\"}", stateName(s));
    bus::event("immobilizer", d);  // E2EE-class (dataclass.h): sealed e2e/event, never logged
    report::sendVehicleInfo();     // sealed e2e/info carries "immob"
  }
  void log(int lvl, const char* msg) override {  // never contains the state
    if (lvl <= 1) LOGE(TAG, "%s", msg);
    else if (lvl == 2) LOGW(TAG, "%s", msg);
    else LOGI(TAG, "%s", msg);
  }
};

static DevicePlatform s_plat;
static Engine* s_eng = nullptr;  // created once in begin() (fitted is known only then)

void begin() {
  int pin = cfg().immob_gpio;
  bool hi = cfg().immob_active_high != 0;
  bool fitted = false;
  if (pin >= 0) {
    if (pinAllowed(pin)) {
      fitted = true;
      s_plat.pin = pin;
      s_plat.activeHigh = hi;
      // released level latched before the output driver is enabled: no glitch at boot
      digitalWrite(pin, hi ? LOW : HIGH);
      pinMode(pin, OUTPUT);
      digitalWrite(pin, hi ? LOW : HIGH);
    } else {
      LOGE(TAG, "immob_gpio %d cannot drive a relay on this board - immobilizer disabled", pin);
    }
  }
  s_plat.open = s_plat.nv.begin("immob", false);
  if (fitted && !s_plat.open) LOGE(TAG, "NVS namespace unavailable - 'immobilize on' will be refused");
  s_eng = new Engine(s_plat, fitted);
  s_eng->begin();
  if (fitted) LOGI(TAG, "relay on GPIO %d (active %s)", pin, hi ? "high" : "low");
}

void tick() {
  if (!s_eng || !s_eng->fitted()) return;
  // A pending request needs 10 s of live speed. Parked, GNSS is asked every 30 s only, so the
  // window never completed and the relay cut at the first stop of the next drive (before 1.8.6).
  if (s_eng->state() == State::Pending) power::holdFastGnss(15000);
  Sample s;
  s.ms = millis();
  LocInfo l;
  gnss::snapshot(l);
  s.gnssValid = l.valid && l.src == LocSrc::Gnss && l.ageMs <= 2500;  // live fix only (asked every second)
  s.gnssKmh = l.rawKmh;  // never the smoothed one: a doubtful speed also blocks the cut
  s.obdKmh = obd::speedKmh(&s.obdKmhValid);
  s.rpm = obd::rpm(&s.rpmValid);
  s_eng->step(s);
}

bool command(const std::string& line, std::string& out) {
  if (!s_eng) {
    out = "immobilizer unavailable";
    return false;
  }
  // "immobilize <sub>": the sub-command is the second word (case-insensitive)
  std::string sub;
  size_t p = line.find_first_of(" \t");
  if (p != std::string::npos) {
    size_t q = line.find_first_not_of(" \t", p);
    if (q != std::string::npos) sub = line.substr(q, line.find_first_of(" \t", q) - q);
  }
  for (auto& c : sub) c = (char)tolower((unsigned char)c);
  return s_eng->command(sub, out);
}

void console(int argc, char** argv, Print& out) {
  std::string line = "immobilize";
  line += ' ';
  line += argc > 1 ? argv[1] : "status";
  std::string o;
  command(line, o);
  out.println(o.c_str());
}

uint8_t level() { return s_eng && s_eng->fitted() ? (uint8_t)s_eng->state() : 0; }

void infoJson(JsonObject o) {
  o["fitted"] = s_eng && s_eng->fitted();
  o["state"] = stateName(s_eng ? s_eng->state() : State::Off);
}

void factoryReset() {
  if (s_eng) s_eng->factoryReset();
}

}  // namespace immob
