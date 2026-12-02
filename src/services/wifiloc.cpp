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

struct Lock {
  Lock() { xSemaphoreTake(s_mtx, portMAX_DELAY); }
  ~Lock() { xSemaphoreGive(s_mtx); }
};

void begin() {
  if (!s_mtx) s_mtx = xSemaphoreCreateMutex();
}

static void radioOff() {
  WiFi.scanDelete();
  WiFi.mode(WIFI_OFF);  // frees the Wi-Fi driver's RAM and stops the RF
  s_radioOn = false;
  s_startedMs = 0;
}

static bool start() {
  if (s_startedMs) return false;  // already scanning
  if (!s_radioOn) {
    WiFi.persistent(false);         // never write Wi-Fi settings to flash
    WiFi.setAutoReconnect(false);   // scan only: the tracker never joins a network
    if (!WiFi.mode(WIFI_STA)) {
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
  }
  CNT_INC(wifi_scans);
  LOGI(TAG, "scan done: %d seen, %u usable", (int)n, count);  // counts only: BSSIDs are location data
}

void step(uint32_t noFixSec) {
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
  if (!c.wifi_after_s || !noFixSec || noFixSec < (uint32_t)c.wifi_after_s) return;  // off / GNSS fix
  if (s_scanMs && millis() - s_scanMs < (uint32_t)c.wifi_scan_s * 1000UL) return;
  start();
}

bool scanNow() { return start(); }

void addToLoc(JsonObject loc) {
  Lock l;
  if (s_count < MIN_APS || !s_scanMs) return;
  uint32_t age = (millis() - s_scanMs) / 1000;
  if (age > MAX_AGE_S) return;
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

void toJson(JsonObject o) {
  Lock l;
  o["wifi_n"] = s_count;
  if (s_scanMs) o["wifi_age"] = (millis() - s_scanMs) / 1000;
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
  out.printf("Wi-Fi scan: %s, enabled after %ld s without fix, every %ld s\n", running ? "running" : "idle",
             (long)cfg().wifi_after_s, (long)cfg().wifi_scan_s);
  if (!have) { out.println("  no scan yet"); return; }
  out.printf("  last scan %lu s ago: %lu seen, %u usable (strongest kept)\n", (unsigned long)ageS,
             (unsigned long)seen, n);
  if (privacy::redactOutput()) return;  // plaintext remote command on a paired tracker
  char mac[18];
  for (uint8_t i = 0; i < n; i++) {
    macStr(aps[i].mac, mac, sizeof mac);
    out.printf("  %s ch %u %d dBm\n", mac, aps[i].ch, aps[i].rssi);
  }
}

}  // namespace wifiloc
