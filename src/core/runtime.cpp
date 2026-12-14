#include "core/runtime.h"
#include <Preferences.h>
#include "core/clock.h"
#include "core/log.h"
#include "core/supervisor.h"
#include "services/cellular.h"
#include "services/power.h"

namespace runtime {

static const char* TAG = "RT";
static const uint32_t FLUSH_EVERY_MS = 600000;  // 10 min: bounded loss, low NVS wear
static Totals s_t;
static Accum s_acc;
static uint32_t s_since = 0, s_pwrOn = 0, s_lastFlushMs = 0;
static bool s_started = false;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

void begin(bool powerOn) {
  Preferences nv;
  nv.begin("rt", false);
  s_t.life_s = nv.getUInt("life", 0);
  s_t.act_s = nv.getUInt("act", 0);
  s_t.park_s = nv.getUInt("park", 0);
  s_t.msl_s = nv.getUInt("msl", 0);
  s_since = nv.getUInt("since", 0);
  s_pwrOn = nv.getUInt("pon", 0) + (powerOn ? 1 : 0);
  if (powerOn) nv.putUInt("pon", s_pwrOn);
  nv.end();
  s_acc.start(millis());
  s_lastFlushMs = millis();
  s_started = true;
  LOGI(TAG, "powered %lu h in total, %lu power-ons", (unsigned long)(s_t.life_s / 3600), (unsigned long)s_pwrOn);
}

void tick() {
  if (!s_started) return;
  bool parked = power::parked(), msl = cell::modemAsleep();
  uint32_t now = millis();
  portENTER_CRITICAL(&s_mux);
  s_acc.step(now, parked, msl, s_t);
  portEXIT_CRITICAL(&s_mux);
  // first valid clock: counting began `life_s` seconds ago
  if (!s_since && clockx::valid()) s_since = clockx::now() - s_t.life_s;
  if (now - s_lastFlushMs >= FLUSH_EVERY_MS) flush();
}

void flush() {
  if (!s_started) return;
  Totals t = totals();
  Preferences nv;
  if (!nv.begin("rt", false)) return;
  nv.putUInt("life", t.life_s);
  nv.putUInt("act", t.act_s);
  nv.putUInt("park", t.park_s);
  nv.putUInt("msl", t.msl_s);
  if (s_since) nv.putUInt("since", s_since);
  nv.end();
  s_lastFlushMs = millis();
}

Totals totals() {
  portENTER_CRITICAL(&s_mux);
  Totals t = s_t;
  portEXIT_CRITICAL(&s_mux);
  return t;
}
uint32_t since() { return s_since; }
uint32_t powerOns() { return s_pwrOn; }

void healthJson(JsonObject o) {
  Totals t = totals();
  o["life_s"] = t.life_s;
  o["msl_s"] = t.msl_s;
  o["pwr_on"] = s_pwrOn;
  if (s_since) o["since"] = s_since;
}

void usageJson(JsonObject o) {
  healthJson(o);
  Totals t = totals();
  o["act_s"] = t.act_s;
  o["park_s"] = t.park_s;
  o["up_s"] = millis() / 1000;
  o["boots"] = sup::bootCount();
}

static void hms(Print& out, const char* label, uint32_t s) {
  out.printf("  %-14s %lu d %02lu:%02lu:%02lu\n", label, (unsigned long)(s / 86400), (unsigned long)(s % 86400 / 3600),
             (unsigned long)(s % 3600 / 60), (unsigned long)(s % 60));
}

void print(Print& out) {
  Totals t = totals();
  out.printf("runtime (since %lu, %lu power-ons, %lu boots):\n", (unsigned long)s_since, (unsigned long)s_pwrOn,
             (unsigned long)sup::bootCount());
  hms(out, "powered", t.life_s);
  hms(out, "active", t.act_s);
  hms(out, "parked", t.park_s);
  hms(out, "modem asleep", t.msl_s);
  hms(out, "this start", millis() / 1000);
}

}  // namespace runtime
