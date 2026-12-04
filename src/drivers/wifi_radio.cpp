// Wi-Fi radio arbiter - see wifi_radio.h.
#include "drivers/wifi_radio.h"

#include <WiFi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include "core/log.h"

namespace radio {

static const char* TAG = "RADIO";
static SemaphoreHandle_t s_mtx;
static bool s_sta = false, s_ap = false;

struct Lock {
  Lock() { xSemaphoreTakeRecursive(s_mtx, portMAX_DELAY); }
  ~Lock() { xSemaphoreGiveRecursive(s_mtx); }
};

void begin() {
  if (!s_mtx) s_mtx = xSemaphoreCreateRecursiveMutex();
  WiFi.persistent(false);  // never write Wi-Fi settings to flash
}

static bool apply() {
  wifi_mode_t m = s_ap ? (s_sta ? WIFI_AP_STA : WIFI_AP) : (s_sta ? WIFI_STA : WIFI_OFF);
  if (m != WIFI_OFF) WiFi.setAutoReconnect(false);  // the tracker never joins a network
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

bool apActive() {
  Lock l;
  return s_ap;
}

}  // namespace radio
