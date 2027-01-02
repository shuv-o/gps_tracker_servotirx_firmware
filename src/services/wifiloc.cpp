// Wi-Fi location hints - see wifiloc.h for the why and the flow.
#include "services/wifiloc.h"
#include <WiFi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include "core/config.h"
#include "core/counters.h"
#include "core/deadline.h"
#include "core/log.h"
#include "core/privacy.h"
#include "drivers/wifi_radio.h"

namespace wifiloc {

static const char* TAG = "WIFI";
static constexpr uint32_t PASSIVE_MS_PER_CH = 150;  // > one beacon interval (102.4 ms)
static constexpr uint32_t SCAN_TIMEOUT_MS = 15000;  // 13 channels * 150 ms ~ 2 s; generous guard

static SemaphoreHandle_t s_mtx;
static Ap s_aps[MAX_APS];          // last completed scan (filtered, strongest first)
static uint8_t s_count = 0;
static uint32_t s_scanMs = 0;      // millis of the last completed scan (0 = none)
static uint32_t s_startedMs = 0;   // millis the running scan started (0 = idle)
static uint32_t s_seen = 0;        // APs the radio reported in the last scan (before filtering)
static bool s_radioOn = false;
static bool s_runWithFix = false;  // the running scan was started with a GNSS fix (learning)
static double s_runLat = 0, s_runLon = 0;
static bool s_withFix = false;     // ... same for the last completed scan
static double s_lat = 0, s_lon = 0;
static uint32_t s_lastLearnMs = 0;

struct Lock {
  Lock() { xSemaphoreTake(s_mtx, portMAX_DELAY); }
  ~Lock() { xSemaphoreGive(s_mtx); }
};

void begin() {
  if (!s_mtx) s_mtx = xSemaphoreCreateMutex();
  radio::begin();
}

static void radioOff() {
  WiFi.scanDelete();
  radio::staOff();  // RF stopped (driver RAM freed only without BLE - wifi_radio.cpp) unless the app's AP is up
  s_radioOn = false;
  s_startedMs = 0;
}

static bool start(bool withFix = false, double lat = 0, double lon = 0) {
  if (s_startedMs) return false;  // already scanning
  s_runWithFix = withFix;
  s_runLat = lat;
  s_runLon = lon;
  if (radio::apActive() || radio::linkIsBusy()) return false;  // someone else needs the radio (wifi_radio.h)
  if (!s_radioOn) {
    if (!radio::staOn()) {  // scan only, joins nothing
      CNT_INC(wifi_fail);
      LOGW(TAG, "radio start failed");
      return false;
    }
    s_radioOn = true;
  }
  // async, hidden SSIDs not needed, PASSIVE: listen for beacons only (no probe requests
  // revealing the tracker's MAC to every AP around).
  int16_t r = WiFi.scanNetworks(true, false, true, PASSIVE_MS_PER_CH);
  if (r != WIFI_SCAN_RUNNING) {
    CNT_INC(wifi_fail);
    LOGW(TAG, "scan start failed (%d)", r);
    radioOff();
    return false;
  }
  s_startedMs = millis() | 1;  // never 0 while running
  return true;
}

static void collect(int16_t n) {
  Ap list[MAX_APS];
  uint8_t count = 0;
  for (int16_t i = 0; i < n; i++) {
    uint8_t* mac = WiFi.BSSID(i);
    if (!mac || !usable(mac, WiFi.SSID(i).c_str())) continue;
    Ap ap{};
    memcpy(ap.mac, mac, 6);
    ap.rssi = (int8_t)constrain(WiFi.RSSI(i), -127, 0);
    ap.ch = (uint8_t)WiFi.channel(i);
    count = insertStrongest(list, count, MAX_APS, ap);
  }
  {
    Lock l;
    memcpy(s_aps, list, sizeof(Ap) * count);
    s_count = count;
    s_seen = n > 0 ? n : 0;
    s_scanMs = millis() | 1;
    s_withFix = s_runWithFix;
    s_lat = s_runLat;
    s_lon = s_runLon;
  }
  CNT_INC(wifi_scans);
  LOGI(TAG, "scan done%s: %d seen, %u usable", s_runWithFix ? " (learning)" : "", (int)n,
       count);  // counts only: BSSIDs are location data
}

static const uint32_t PARKED_MAX_S = 1800;  // parked rescans at most this far apart
static uint32_t s_parkedEveryS = 0;         // current parked interval (0 = not parked)

void step(bool fix, uint32_t noFixSec, double lat, double lon, float speedKmh, bool parked, bool underWay) {
  if (s_startedMs) {  // a scan is running: collect or abort
    int16_t r = WiFi.scanComplete();
    if (r >= 0 || r == WIFI_SCAN_FAILED) {
      if (r >= 0) collect(r);
      else { CNT_INC(wifi_fail); LOGW(TAG, "scan failed"); }
      radioOff();
    } else if (millis() - s_startedMs > SCAN_TIMEOUT_MS) {
      CNT_INC(wifi_fail);
      LOGW(TAG, "scan timeout");
      radioOff();
    }
    return;
  }
  const Config& c = cfg();
  const uint32_t now = millis();
  if (fix) {  // learning scan: slow / parked with a fix, every wifi_learn_s
    if (!c.wifi_learn_s || speedKmh >= LEARN_MAX_KMH) return;
    if (s_lastLearnMs && now - s_lastLearnMs < (uint32_t)c.wifi_learn_s * 1000UL) return;
    if (start(true, lat, lon)) s_lastLearnMs = now;
    return;
  }
  if (!c.wifi_after_s || noFixSec < (uint32_t)c.wifi_after_s) return;
  // Parked (OBD reports the ignition off) in a basement: the place does not change, so
  // the rescan interval doubles up to PARKED_MAX_S to save power; any drive resets it.
  if (!parked) s_parkedEveryS = 0;
  uint32_t every = (uint32_t)c.wifi_scan_s;
  if (parked && s_parkedEveryS) every = s_parkedEveryS;
  // under way without satellites every minute is another place (1.8.12)
  if (underWay && every > DRIVE_SCAN_S) every = DRIVE_SCAN_S;
  // a learning scan does not count: the car may have driven into the basement since
  if (s_scanMs && !s_withFix && now - s_scanMs < every * 1000UL) return;
  if (start() && parked) {
    uint32_t next = s_parkedEveryS ? s_parkedEveryS * 2 : (uint32_t)c.wifi_scan_s * 2;
    s_parkedEveryS = next > PARKED_MAX_S ? (PARKED_MAX_S > (uint32_t)c.wifi_scan_s ? PARKED_MAX_S : (uint32_t)c.wifi_scan_s) : next;
  }
}

bool scanNow() { return start(); }

void addToLoc(JsonObject loc, bool fix, double lat, double lon) {
  Lock l;
  if (!s_scanMs) return;
  uint32_t age = (millis() - s_scanMs) / 1000;
  ScanMeta m{s_count, age, s_withFix, s_lat, s_lon};
  if (!includeInLoc(m, fix, lat, lon)) return;
  JsonArray a = loc["wifi"].to<JsonArray>();
  char mac[18];
  for (uint8_t i = 0; i < s_count; i++) {
    JsonObject o = a.add<JsonObject>();
    macStr(s_aps[i].mac, mac, sizeof mac);
    o["mac"] = mac;
    o["ss"] = s_aps[i].rssi;
    o["ch"] = s_aps[i].ch;
  }
  loc["wifi_age"] = age;
}

uint8_t noFixAps(Ap* out, uint8_t cap) {
  Lock l;
  if (!s_scanMs) return 0;
  ScanMeta m{s_count, (millis() - s_scanMs) / 1000, s_withFix, s_lat, s_lon};
  if (!includeInLoc(m, false, 0, 0)) return 0;
  uint8_t n = s_count < cap ? s_count : cap;
  memcpy(out, s_aps, sizeof(Ap) * n);
  return n;
}

void toJson(JsonObject o) {
  Lock l;
  o["wifi_n"] = s_count;
  if (s_scanMs) o["wifi_age"] = (millis() - s_scanMs) / 1000;
}

void factoryJson(JsonObject o) {
  Lock l;
  o["seen"] = s_seen;
  int8_t best = 0;
  for (uint8_t i = 0; i < s_count; i++)
    if (best == 0 || s_aps[i].rssi > best) best = s_aps[i].rssi;
  if (s_count) o["rssi_max"] = best;
  if (s_scanMs) o["age"] = (millis() - s_scanMs) / 1000;
}

void print(Print& out) {
  uint8_t n;
  uint32_t seen, ageS = 0;
  bool have, running = s_startedMs != 0;
  Ap aps[MAX_APS];
  {
    Lock l;
    n = s_count;
    seen = s_seen;
    have = s_scanMs != 0;
    if (have) ageS = (millis() - s_scanMs) / 1000;
    memcpy(aps, s_aps, sizeof(Ap) * n);
  }
  out.printf("Wi-Fi scan: %s, after %ld s without fix every %ld s; learning every %ld s with fix\n",
             running ? "running" : "idle", (long)cfg().wifi_after_s, (long)cfg().wifi_scan_s,
             (long)cfg().wifi_learn_s);
  if (!have) { out.println("  no scan yet"); return; }
  out.printf("  last scan %lu s ago%s: %lu seen, %u usable (strongest kept)\n", (unsigned long)ageS,
             s_withFix ? " (learning, with fix)" : "", (unsigned long)seen, n);
  if (privacy::redactOutput()) return;  // plaintext remote command on a paired tracker
  char mac[18];
  for (uint8_t i = 0; i < n; i++) {
    macStr(aps[i].mac, mac, sizeof mac);
    out.printf("  %s ch %u %d dBm\n", mac, aps[i].ch, aps[i].rssi);
  }
}

bool scanning() { return s_startedMs != 0; }
uint32_t lastScanMs() { return s_scanMs; }

}  // namespace wifiloc
