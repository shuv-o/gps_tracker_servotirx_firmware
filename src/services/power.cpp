#include "services/power.h"
#include "core/config.h"
#include "core/log.h"
#include "services/gnss.h"
#include "services/obd/obd.h"
#include "services/ota.h"

namespace power {

static const char* TAG = "PWR";
static const uint32_t PARKED_FOR_MS = 120000;
static const uint32_t ECO_MHZ = 80, FULL_MHZ = 240;
static uint32_t s_offSince = 0;
static bool s_off = false;  // ignition-off timer running
static bool s_eco = false;

static bool wantEco() {
  if (!cfg().pwr_eco || ota::inProgress()) return false;
  if (obd::state() != obd::State::IgnOff) { s_off = false; return false; }
  if (!s_off) { s_off = true; s_offSince = millis(); }
  if (millis() - s_offSince < PARKED_FOR_MS) return false;
  LocInfo l;
  gnss::snapshot(l);
  return !(l.valid && l.src == LocSrc::Gnss && l.ageMs < 10000 && l.speedKmh > 5.0f);
}

void tick() {
  bool want = wantEco();
  if (want == s_eco) return;
  if (setCpuFrequencyMhz(want ? ECO_MHZ : FULL_MHZ)) {
    s_eco = want;
    LOGI(TAG, "cpu %u MHz (%s)", (unsigned)getCpuFrequencyMhz(), want ? "parked" : "active");
  }
}

bool eco() { return s_eco; }

void print(Print& out) {
  out.printf("power: cpu %u MHz, eco %s (pwr_eco=%ld), obd %s\n", (unsigned)getCpuFrequencyMhz(), s_eco ? "on" : "off",
             (long)cfg().pwr_eco, obd::stateName());
}

}  // namespace power
