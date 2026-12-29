// Alerts service - device glue (NVS, samples, sealing). Rules: alert_engine.h.
#include "services/alerts/alerts.h"
#include "services/phone.h"
#include "core/psram.h"
#include <new>

#include <Preferences.h>
#include <esp_timer.h>

#include "core/clock.h"
#include "core/counters.h"
#include "core/log.h"
#include "core/msgbus.h"
#include "services/alerts/alert_engine.h"
#include "services/e2ee/e2ee.h"
#include "services/gnss.h"
#include "services/obd/obd.h"
#include "services/reporter.h"

namespace alerts {

static const char* TAG = "ALERT";

class DevicePlatform : public Platform {
 public:
  Preferences nv;
  bool open = false;

  bool read(const char* key, std::string& out, size_t max) override {
    if (!open || !nv.isKey(key)) return false;
    size_t n = nv.getBytesLength(key);
    if (!n || n > max) return false;
    out.resize(n);
    return nv.getBytes(key, &out[0], n) == n;
  }
  bool write(const char* key, const void* buf, size_t len) override {
    return open && nv.putBytes(key, buf, len) == len;
  }
  void erase(const char* key) override {
    if (open && nv.isKey(key)) nv.remove(key);
  }
  void dropped() override { CNT_INC(alert_drop); }
  void log(int lvl, const char* msg) override {  // engine messages carry kinds / revs only
    if (lvl <= 1) LOGE(TAG, "%s", msg);
    else if (lvl == 2) LOGW(TAG, "%s", msg);
    else LOGI(TAG, "%s", msg);
  }
};

static DevicePlatform s_plat;
// 4.5 KB of rule state: lives in PSRAM (core/psram.h), constructed once, never destroyed.
static Engine& s_eng = *new (psram::alloc(sizeof(Engine))) Engine(s_plat);
static bool s_ok = false;
static uint32_t s_dtcSeq = 0, s_harshSeq = 0;
static uint32_t s_guardLiveUntil = 0;  // millis, 0 = no guard live reporting

void begin() {
  s_plat.open = s_plat.nv.begin("alerts", false);
  if (!s_plat.open) LOGE(TAG, "NVS namespace unavailable - alerts disabled");
  s_eng.begin();
  s_ok = s_plat.open;
  // events that happened before boot are not alerts
  s_dtcSeq = obd::storedDtcs(nullptr, 0, nullptr);
  s_harshSeq = obd::lastHarsh(nullptr, nullptr, nullptr);
}

static void build(Sample& s) {
  s.mono = (uint32_t)(esp_timer_get_time() / 1000000);  // millis() starts again after 49.7 days
  s.utc = clockx::now();
  s.paired = e2ee::paired();
  LocInfo l;
  gnss::snapshot(l);
  s.posValid = l.valid;
  s.lat = l.lat;
  s.lon = l.lon;
  s.gnss = l.valid && l.src == LocSrc::Gnss;
  s.fixId = l.fixEpoch;
  s.hdop = l.hdop;
  s.gnssKmh = l.speedKmh;
  obd::State st = obd::state();
  s.ignKnown = (st == obd::State::Running || st == obd::State::IgnOff) && obd::ignitionReadable();
  s.ign = st == obd::State::Running;
  s.obdKmh = obd::speedKmh(&s.obdKmhValid);
  // vehicle voltage: OBD ecu_volt only. The board has no vehicle-supply ADC (the modem's
  // VBAT is a regulated ~4 V rail), so without OBD data low_voltage is not evaluated.
  s.volt = obd::ecuVoltage(&s.voltValid);
  obd::Supply sup = obd::vehicleSupply();  // unplugged alert (§3.2)
  s.vpowKnown = sup != obd::Supply::Unknown;
  s.vpow = sup == obd::Supply::Present;
}

static void emit(Out& out) {
  for (auto& a : out) {
    // sealed into e2e/alert (QoS 1, persisted offline); withheld if pairing just ended
    if (bus::publishPrivate("alert", a.c_str(), 1, false, true)) CNT_INC(alert_raised);
    else LOGW(TAG, "alert not queued");
    phone::notifyAlert(a.c_str());  // SMS alert, if the owner chose this kind (docs/ALERTS.md §7)
    std::fill(a.begin(), a.end(), '\0');
  }
  out.clear();
}

void tick() {
  if (!s_ok) return;
  Sample s;
  build(s);
  Out out;
  s_eng.step(s, out);
  bool accel;
  float kmhS, kmh;
  uint32_t hs = obd::lastHarsh(&accel, &kmhS, &kmh);
  if (hs != s_harshSeq) {
    s_harshSeq = hs;
    s_eng.onHarsh(accel, kmhS, kmh, s, out);
  }
  if (s.paired) {  // DTC copy only when it can be used
    char codes[MAX_DTC][DTC_LEN];
    int n = 0;
    uint32_t ds = obd::storedDtcs(codes, MAX_DTC, &n);
    if (ds != s_dtcSeq) {
      s_dtcSeq = ds;
      s_eng.onDtcRead(codes, n, s, out);
    }
  }
  emit(out);
  // parked guard alert: report live for live_min (positions every rpt_live_s, modem awake).
  // One live request is capped at report::LIVE_MAX_S, so it is renewed until the end.
  if (uint32_t liveS = s_eng.takeLiveRequest()) {
    s_guardLiveUntil = millis() + liveS * 1000UL;
    if (!s_guardLiveUntil) s_guardLiveUntil = 1;
  }
  if (s_guardLiveUntil) {
    const int32_t left = (int32_t)(s_guardLiveUntil - millis());
    if (left <= 0) s_guardLiveUntil = 0;
    else if (report::liveRemainingS() < 60) {
      uint32_t sec = (uint32_t)left / 1000 + 1;
      report::live(sec > report::LIVE_MAX_S ? report::LIVE_MAX_S : sec);
    }
  }
}

bool command(const std::string& line, const std::string& args, std::string& out) {
  if (!s_ok) {
    out = "alerts unavailable";
    return false;
  }
  // "alerts <sub> [<word>]" - everything after "alerts", lower case, single spaces
  // ("set", "get", "clear", "guard on|off|status")
  std::string sub;
  size_t p = line.find_first_of(" \t");
  while (p != std::string::npos) {
    size_t q = line.find_first_not_of(" \t", p);
    if (q == std::string::npos) break;
    size_t e = line.find_first_of(" \t", q);
    if (!sub.empty()) sub += ' ';
    sub += line.substr(q, e == std::string::npos ? std::string::npos : e - q);
    p = e;
  }
  for (auto& c : sub) c = (char)tolower((unsigned char)c);
  return s_eng.command(sub, args, out);
}

void console(int argc, char** argv, Print& out) {
  if (!s_ok) { out.println("alerts unavailable"); return; }
  out.println(s_eng.summary().c_str());
  if (argc > 1)
    out.println("alerts set|get|clear|guard are E2EE commands only (the config is end-to-end encrypted data)");
}

void eraseAll() {
  if (s_ok) s_eng.eraseAll();
}

}  // namespace alerts
