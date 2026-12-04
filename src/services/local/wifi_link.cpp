// Wi-Fi transport of the local link - see wifi_link.h.
#include "services/local/wifi_link.h"

#include <WiFi.h>

#include "core/config.h"
#include "core/counters.h"
#include "core/log.h"
#include "drivers/wifi_radio.h"
#include "services/e2ee/e2ee_crypto.h"
#include "services/local/local_link.h"

namespace wifilink {

static const char* TAG = "WIFIAP";
static const char ALNUM[] = "ABCDEFGHJKLMNPQRSTUVWXYZabcdefghijkmnopqrstuvwxyz23456789";  // no 0/O/1/l/I

static WiFiServer s_server(PORT);
static WiFiClient s_client;
static bool s_on = false, s_hasClient = false;
static Info s_info{};
static uint32_t s_idleSinceMs = 0;  // last time without a client (TTL runs from here)
static uint32_t s_accepted = 0;

static void randomText(char* out, size_t n, const char* alphabet, size_t alen) {
  uint8_t r[32];
  e2ee::crypto::randomBytes(r, n);
  for (size_t i = 0; i < n; i++) out[i] = alphabet[r[i] % alen];  // alen | 256 is not needed for a PSK
  out[n] = 0;
  e2ee::crypto::wipe(r, sizeof r);
}

bool on(Info& out) {
  if (!s_on) {
    uint8_t b[2];
    e2ee::crypto::randomBytes(b, 2);
    snprintf(s_info.ssid, sizeof s_info.ssid, "SVX-%02X%02X", b[0], b[1]);
    randomText(s_info.psk, 20, ALNUM, sizeof ALNUM - 1);
    if (!radio::apOn(s_info.ssid, s_info.psk)) {
      e2ee::crypto::wipe(s_info.psk, sizeof s_info.psk);
      return false;
    }
    s_server.begin();
    s_server.setNoDelay(true);
    strlcpy(s_info.ip, WiFi.softAPIP().toString().c_str(), sizeof s_info.ip);
    s_info.port = PORT;
    s_on = true;
    s_idleSinceMs = millis();
    CNT_INC(local_wifi_on);
    LOGI(TAG, "access point on (ttl %d s)", cfg().wifi_ap_ttl_s);  // never log the passphrase
  }
  s_info.on = true;
  s_info.ttl = (uint32_t)cfg().wifi_ap_ttl_s;
  out = s_info;
  return true;
}

void dropClient() {
  if (s_hasClient) {
    s_client.stop();
    s_hasClient = false;
    s_idleSinceMs = millis();
    local::transportDown(local::Transport::Tcp);
  }
}

void off() {
  if (!s_on) return;
  dropClient();
  s_server.end();
  radio::apOff();
  e2ee::crypto::wipe(s_info.psk, sizeof s_info.psk);
  s_info = Info{};
  s_on = false;
  LOGI(TAG, "access point off");
}

bool active() { return s_on; }

void poll() {
  if (!s_on) return;
  if (s_hasClient && !s_client.connected()) dropClient();
  if (!s_hasClient) {
    WiFiClient c = s_server.available();
    if (c) {
      s_client = c;
      s_client.setNoDelay(true);
      s_hasClient = true;
      s_accepted++;
      local::transportUp(local::Transport::Tcp);
    } else if (millis() - s_idleSinceMs > (uint32_t)cfg().wifi_ap_ttl_s * 1000UL) {
      LOGI(TAG, "no session for %d s", cfg().wifi_ap_ttl_s);
      off();
      return;
    }
  } else {
    // a second station/connection is not served (one TCP session at a time)
    WiFiClient extra = s_server.available();
    if (extra) extra.stop();
  }
  if (s_hasClient) {
    uint8_t buf[512];
    int guard = 8;  // bounded work per poll
    while (guard-- && s_client.available() > 0) {
      int n = s_client.read(buf, sizeof buf);
      if (n <= 0) break;
      local::rx(local::Transport::Tcp, buf, (size_t)n);
    }
  }
}

bool send(const uint8_t* p, size_t n) {
  if (!s_hasClient) return false;
  uint32_t t0 = millis();
  while (n) {
    size_t w = s_client.write(p, n);
    if (w == 0) {
      if (!s_client.connected() || millis() - t0 > 3000) return false;
      vTaskDelay(pdMS_TO_TICKS(5));
      continue;
    }
    p += w;
    n -= w;
  }
  return true;
}

void print(Print& out) {
  if (!s_on) {
    out.println("wifi ap:  off");
    return;
  }
  out.printf("wifi ap:  on, ssid %s, %s, accepted %lu, ttl %d s\n", s_info.ssid,
             s_hasClient ? "client connected" : "no client", (unsigned long)s_accepted, cfg().wifi_ap_ttl_s);
}

}  // namespace wifilink
