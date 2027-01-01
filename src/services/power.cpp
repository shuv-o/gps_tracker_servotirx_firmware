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
static volatile bool s_parked = false;
static volatile bool s_battery = false;

// Parked = OBD reports the ignition off for >= 2 min and GNSS sees no movement. While
// parked GNSS is polled slowly (gnss_park_s), so a GNSS speed up to 60 s old counts.
static bool computeParked() {
  if (obd::state() != obd::State::IgnOff) { s_off = false; return false; }
  if (!s_off) { s_off = true; s_offSince = millis(); }
  // Movement starts the 2 min again: a car that never answers OBD (always "ignition off") or is
  // towed must not count as parked at every red light (1.8.6).
  LocInfo l;
  gnss::snapshot(l);
  if (l.valid && l.src == LocSrc::Gnss && l.ageMs < 60000 && l.speedKmh > 5.0f) s_offSince = millis();
  if (millis() - s_offSince < PARKED_FOR_MS) return false;
  return !obd::wakingUp();  // someone is about to drive: GNSS and modem get ready
}

static volatile uint32_t s_liveUntil = 0;
static volatile bool s_liveOn = false;

void setLiveUntil(uint32_t untilMs) {
  s_liveUntil = untilMs;
  s_liveOn = untilMs != 0;
}
bool live() { return s_liveOn && (int32_t)(s_liveUntil - millis()) > 0; }

static volatile uint32_t s_fastUntil = 0;
static volatile bool s_fastOn = false;

void setFastGnssUntil(uint32_t untilMs) {
  s_fastUntil = untilMs;
  s_fastOn = true;
}
void holdFastGnss(uint32_t ms) {
  const uint32_t until = millis() + ms;
  if (!s_fastOn || (int32_t)(until - s_fastUntil) > 0) setFastGnssUntil(until);
}
bool fastGnss() { return live() || (s_fastOn && (int32_t)(s_fastUntil - millis()) > 0); }

bool parked() { return (s_parked || s_battery) && !live(); }
uint32_t parkedForS() { return s_parked && !live() ? (millis() - s_offSince) / 1000 : 0; }
bool onBattery() { return s_battery; }
const char* modeName() { return s_battery ? "battery" : s_parked ? "parked" : "active"; }

void tick() {
  // One log line per change of what the tracker actually does: battery mode covers the
  // vehicle's parked / active state (unknown without the CAN chip), so that is not logged
  // while on battery - it read like "full power" right after "battery mode" before 1.1.21.
  bool b = obd::vehicleSupply() == obd::Supply::Absent;
  bool p = computeParked();
  if (b != s_battery) {
    s_battery = b;
    s_parked = p;
    if (b) LOGI(TAG, "battery mode: vehicle supply gone, saving power");
    else LOGI(TAG, "vehicle supply back: battery mode off, %s", p ? "parked" : "active");
  } else if (p != s_parked) {
    s_parked = p;
    if (!b) LOGI(TAG, "%s", p ? "parked: slow polling, modem may sleep" : "active");
  }
  if (s_liveOn && !live()) s_liveOn = false;
  if (s_fastOn && (int32_t)(s_fastUntil - millis()) <= 0) s_fastOn = false;
  bool want = parked() && cfg().pwr_eco && !ota::inProgress() && !ota::phoneBusy();
  if (want == s_eco) return;
  if (setCpuFrequencyMhz(want ? ECO_MHZ : FULL_MHZ)) {
    s_eco = want;
    LOGI(TAG, "cpu %u MHz (%s)", (unsigned)getCpuFrequencyMhz(),
         want ? (s_battery ? "battery mode" : "parked") : live() ? "live" : "active");
  }
}

bool eco() { return s_eco; }

void print(Print& out) {
  out.printf("power: %s, cpu %u MHz, eco %s (pwr_eco=%ld), obd %s\n",
             s_battery ? "BATTERY (vehicle supply gone)" : s_parked ? "PARKED" : "active",
             (unsigned)getCpuFrequencyMhz(), s_eco ? "on" : "off", (long)cfg().pwr_eco, obd::stateName());
}

}  // namespace power
