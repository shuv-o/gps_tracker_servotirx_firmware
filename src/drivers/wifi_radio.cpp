// Wi-Fi radio arbiter - see wifi_radio.h.
#include "drivers/wifi_radio.h"

#include <WiFi.h>
#include <esp_bt.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include "core/log.h"

namespace radio {

static const char* TAG = "RADIO";
static SemaphoreHandle_t s_mtx;
static bool s_sta = false, s_ap = false, s_link = false;
static volatile bool s_linkBusy = false;

struct Lock {
  Lock() { xSemaphoreTakeRecursive(s_mtx, portMAX_DELAY); }
  ~Lock() { xSemaphoreGiveRecursive(s_mtx); }
};

void begin() {
  if (!s_mtx) s_mtx = xSemaphoreCreateRecursiveMutex();
  WiFi.persistent(false);  // never write Wi-Fi settings to flash
}

// Turning the radio off while Bluetooth LE is running (app local link, ble_en=1):
// esp_wifi_deinit() then times out ("E wifi:timeout when WiFi un-init, type=4") - the
// Wi-Fi/BT coexistence layer shares the one radio and does not let go - and the driver is
// left half torn down: later scans failed to start (1.1.15: 8 errors in 7 scans and 1-3 of
// 10 scans refused; with ble_en=0: 10/10 scans, 0 errors - measured 2026-12-15).
// So with BT up the driver is only STOPPED (RF off, nothing transmitted) and kept
// initialised; the next scan starts it again. Without BT it is fully de-initialised as
// before (frees its RAM). Arduino keeps its own "started" flag, hence the direct
// esp_wifi_start() on the way back.
static constexpr uint32_t START_WAIT_MS = 500;
static bool s_stopped = false;  // driver initialised but stopped by us (BT coexistence)

static bool btUp() { return esp_bt_controller_get_status() == ESP_BT_CONTROLLER_STATUS_ENABLED; }

static bool apply() {
  const bool sta = s_sta || s_link;
  wifi_mode_t m = s_ap ? (sta ? WIFI_AP_STA : WIFI_AP) : (sta ? WIFI_STA : WIFI_OFF);
  if (m == WIFI_OFF) {
    if (WiFi.getMode() == WIFI_OFF) return true;
    if (btUp()) {
      esp_wifi_scan_stop();  // no-op without a running scan
      s_stopped = esp_wifi_stop() == ESP_OK;
      return s_stopped;
    }
    s_stopped = false;
    return WiFi.mode(WIFI_OFF);
  }
  if (s_stopped) {  // stopped by us: set the mode, then start the driver again
    WiFi.setAutoReconnect(false);  // services/uplink decides when to join
    bool ok = WiFi.mode(m) && esp_wifi_start() == ESP_OK;
    s_stopped = !ok;
    // a scan issued before the driver has processed its own start fails (SCAN_DONE with
    // an error) - wait, bounded, for the STA/AP start events
    int want = ((m & WIFI_MODE_STA) ? STA_STARTED_BIT : 0) | ((m & WIFI_MODE_AP) ? AP_STARTED_BIT : 0);
    if (ok) WiFi.waitStatusBits(want, START_WAIT_MS);
    return ok;
  }
  if (m != WIFI_OFF) WiFi.setAutoReconnect(false);  // services/uplink decides when to join
  return WiFi.mode(m);
}

bool staOn() {
  Lock l;
  if (s_sta) return true;
  s_sta = true;
  if (!apply()) {
    s_sta = false;
    apply();
    return false;
  }
  return true;
}

void staOff() {
  Lock l;
  if (!s_sta) return;
  s_sta = false;
  apply();
}

bool apOn(const char* ssid, const char* psk, uint8_t channel) {
  Lock l;
  s_ap = true;
  if (!apply() || !WiFi.softAP(ssid, psk, channel, 0, 1)) {
    LOGW(TAG, "access point start failed");
    s_ap = false;
    apply();
    return false;
  }
  return true;
}

void apOff() {
  Lock l;
  if (!s_ap) return;
  WiFi.softAPdisconnect(true);
  s_ap = false;
  apply();
}

bool linkOn() {
  Lock l;
  if (s_link) return true;
  s_link = true;
  if (!apply()) {
    s_link = s_linkBusy = false;
    apply();
    return false;
  }
  return true;
}

void linkOff() {
  Lock l;
  if (!s_link) return;
  WiFi.disconnect(false, true);  // name and password out of the driver's RAM too
  s_link = s_linkBusy = false;
  apply();
}

void linkBusy(bool busy) { s_linkBusy = busy; }
bool linkIsBusy() { return s_linkBusy; }

bool apActive() {
  Lock l;
  return s_ap;
}

}  // namespace radio
