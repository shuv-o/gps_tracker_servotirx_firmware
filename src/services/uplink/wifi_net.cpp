// MQTT and HTTPS over the ESP32's Wi-Fi - see wifi_net.h.
#include "services/uplink/wifi_net.h"

#include <esp_heap_caps.h>
#include <esp_http_client.h>
#include <esp_tls.h>
#include <freertos/event_groups.h>
#include <mbedtls/platform.h>
#include <mqtt_client.h>  // ESP-IDF's (ours is services/mqtt_client.h)

#include "core/counters.h"
#include "core/log.h"
#include "core/supervisor.h"
#include "services/mqtt_client.h"
#include "services/uplink/server_ca.h"

namespace uplink {

static const char* TAG = "WIFINET";
// The largest message is an "alerts set" envelope (~6 KB, at_channel.cpp) + its topic.
static constexpr int RX_BUF = 9216, TX_BUF = 4096;
static constexpr int NET_MS = 10000;
static constexpr size_t MIN_INTERNAL = 40 * 1024;  // supervisor restarts below 20 KB

static constexpr int UP = 1, DOWN = 2, ACK = 4;
static esp_mqtt_client_handle_t s_client = nullptr;
static EventGroupHandle_t s_ev = nullptr;
static volatile int s_acked = -1;
static volatile bool s_open = false;  // connected and subscribed: a drop is reported
static volatile int s_refused = 0;    // CONNACK return code

// TLS record buffers (2 x 16 KB per connection) would eat the internal RAM that tasks, BLE and
// the Wi-Fi driver need; large blocks go to PSRAM. Freed the same way, so it may be switched
// at any time; done on first use only, trackers without a saved network keep the default.
static void* tlsCalloc(size_t n, size_t size) {
  void* p = nullptr;
  if (n && size > SIZE_MAX / n) return nullptr;
  if (n * size >= 4096) p = heap_caps_calloc(n, size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  return p ? p : heap_caps_calloc(n, size, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
}
static bool prepare() {
  static bool done = false;
  if (!done) {
    mbedtls_platform_set_calloc_free(tlsCalloc, heap_caps_free);
    done = true;
  }
  const size_t free = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  if (free >= MIN_INTERNAL) return true;
  LOGW(TAG, "not enough memory for a TLS connection (%u B)", (unsigned)free);
  return false;
}

// esp-mqtt task.
static void onEvent(void*, esp_event_base_t, int32_t id, void* data) {
  auto* e = static_cast<esp_mqtt_event_handle_t>(data);
  switch (id) {
    case MQTT_EVENT_CONNECTED: xEventGroupSetBits(s_ev, UP); break;
    case MQTT_EVENT_SUBSCRIBED:
    case MQTT_EVENT_PUBLISHED:
      s_acked = e->msg_id;
      xEventGroupSetBits(s_ev, ACK);
      break;
    case MQTT_EVENT_ERROR:
      if (e->error_handle && e->error_handle->error_type == MQTT_ERROR_TYPE_CONNECTION_REFUSED)
        s_refused = e->error_handle->connect_return_code;
      break;
    case MQTT_EVENT_DISCONNECTED:
      xEventGroupSetBits(s_ev, DOWN);
      if (s_open) mqtt::wifiLost();
      break;
    case MQTT_EVENT_DATA: {
      if (e->data_len != e->total_data_len || e->topic_len <= 0 || e->topic_len >= 160) {
        LOGW(TAG, "incoming message too long (%d B), ignored", e->total_data_len);
        break;
      }
      char topic[160];
      memcpy(topic, e->topic, e->topic_len);
      topic[e->topic_len] = 0;
      CNT_INC(mqtt_rx);
      mqtt::onRx(topic, e->data, e->data_len);
      break;
    }
    default: break;
  }
}

// Wait for `bit`; false when the connection drops or ms pass. Keeps the watchdog fed.
static bool await(int bit, uint32_t ms) {
  const uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    sup::feed();
    const EventBits_t b = xEventGroupWaitBits(s_ev, bit | DOWN, pdFALSE, pdFALSE, pdMS_TO_TICKS(500));
    if (b & DOWN) return false;
    if (b & bit) return true;
  }
  return false;
}
static bool awaitAck(int id, uint32_t ms) {
  const uint32_t t0 = millis();
  while (s_acked != id) {
    const uint32_t el = millis() - t0;
    if (el >= ms || !await(ACK, ms - el)) return false;
    if (s_acked == id) break;
    xEventGroupClearBits(s_ev, ACK);
    if (s_acked == id) break;  // arrived in between
  }
  xEventGroupClearBits(s_ev, ACK);
  return true;
}

void mqttClose(bool clean) {
  if (!s_client) return;
  s_open = false;
  if (clean) esp_mqtt_client_disconnect(s_client);
  sup::feed();
  esp_mqtt_client_destroy(s_client);  // stops its task first
  sup::feed();
  s_client = nullptr;
}

bool mqttOpen(const Session& s, const char* const* topics, size_t n, char* why, size_t whyLen) {
  mqttClose(false);
  if (!s_ev) s_ev = xEventGroupCreate();
  if (!s_ev || !prepare()) { strlcpy(why, "Wi-Fi: out of memory", whyLen); return false; }
  xEventGroupClearBits(s_ev, UP | DOWN | ACK);
  s_acked = -1;
  s_refused = 0;
  esp_mqtt_client_config_t c = {};
  c.host = s.host;
  c.port = (uint32_t)s.port;
  c.transport = MQTT_TRANSPORT_OVER_SSL;
  c.cert_pem = SERVER_CA;
  c.client_id = s.clientId;
  c.username = s.user;
  c.password = s.pass;
  c.lwt_topic = s.willTopic;
  c.lwt_msg = s.will;
  c.lwt_qos = 1;
  c.keepalive = s.keepaliveS;
  c.disable_auto_reconnect = true;  // mqtt_client.cpp decides: every connect is a new session number
  c.buffer_size = RX_BUF;
  c.out_buffer_size = TX_BUF;
  c.network_timeout_ms = NET_MS;
  c.protocol_ver = MQTT_PROTOCOL_V_3_1_1;
  s_client = esp_mqtt_client_init(&c);
  if (!s_client) { strlcpy(why, "Wi-Fi: out of memory", whyLen); return false; }
  esp_mqtt_client_register_event(s_client, MQTT_EVENT_ANY, onEvent, nullptr);
  const char* bad = nullptr;
  if (esp_mqtt_client_start(s_client) != ESP_OK) bad = "Wi-Fi: client start";
  else if (!await(UP, 30000)) bad = s_refused ? "Wi-Fi: login refused" : "Wi-Fi: no connection to the server";
  for (size_t i = 0; i < n && !bad; i++) {
    const int id = esp_mqtt_client_subscribe(s_client, topics[i], 1);
    if (id < 0 || !awaitAck(id, 10000)) bad = "Wi-Fi: subscribe failed";
  }
  if (!bad) {
    s_open = true;
    if (!(xEventGroupGetBits(s_ev) & DOWN)) return true;
    bad = "Wi-Fi: dropped at once";
  }
  strlcpy(why, bad, whyLen);
  mqttClose(false);
  return false;
}

bool mqttPublish(const char* topic, const char* payload, size_t len, int qos, bool retain) {
  if (!s_client || !s_open) return false;
  s_acked = -1;
  xEventGroupClearBits(s_ev, ACK);
  sup::feed();
  // len 0 would make the library take strlen(payload)
  const int id = esp_mqtt_client_publish(s_client, topic, len ? payload : nullptr, (int)len, qos, retain);
  sup::feed();
  return id >= 0 && (qos == 0 || awaitAck(id, 15000));
}

bool serverReachable(const char* host, int port) {
  if (!prepare()) return false;
  esp_tls_cfg_t c = {};
  c.cacert_buf = (const unsigned char*)SERVER_CA;
  c.cacert_bytes = sizeof SERVER_CA;
  c.timeout_ms = NET_MS;
  esp_tls_t* t = esp_tls_init();
  if (!t) return false;
  sup::feed();
  const bool ok = esp_tls_conn_new_sync(host, strlen(host), port, &c, t) == 1;
  esp_tls_conn_destroy(t);
  sup::feed();
  return ok;
}

static long s_rangeTotal = 0;
static esp_err_t onHttp(esp_http_client_event_t* e) {
  if (e->event_id == HTTP_EVENT_ON_HEADER && !strcasecmp(e->header_key, "Content-Range"))
    if (const char* slash = strchr(e->header_value, '/')) s_rangeTotal = atol(slash + 1);
  return ESP_OK;
}

int httpRange(const char* url, size_t from, size_t to, uint8_t* buf, size_t cap, size_t* got, long* total) {
  *got = 0;
  *total = s_rangeTotal = 0;
  if (!prepare()) return -1;
  esp_http_client_config_t c = {};
  c.url = url;
  c.cert_pem = SERVER_CA;
  c.timeout_ms = NET_MS;
  c.event_handler = onHttp;
  c.buffer_size = 2048;
  c.buffer_size_tx = 1024;
  c.disable_auto_redirect = true;
  esp_http_client_handle_t h = esp_http_client_init(&c);
  if (!h) return -1;
  char range[48];
  snprintf(range, sizeof range, "bytes=%u-%u", (unsigned)from, (unsigned)to);
  esp_http_client_set_header(h, "Range", range);
  int status = -2;
  sup::feed();
  if (esp_http_client_open(h, 0) == ESP_OK) {
    const int len = esp_http_client_fetch_headers(h);
    status = esp_http_client_get_status_code(h);
    // only a real range answer: a server that sends the whole file is not ours
    if (status == 206 && len > 0 && (size_t)len <= cap && (size_t)len <= to - from + 1) {
      const uint32_t t0 = millis();
      while (*got < (size_t)len && millis() - t0 < 60000) {
        sup::feed();
        const int k = esp_http_client_read(h, (char*)buf + *got, min(len - (int)*got, 2048));
        if (k <= 0) break;
        *got += (size_t)k;
      }
      *total = s_rangeTotal;
      if (*got != (size_t)len) status = -3;
    } else if (status == 206 || status == 200) {
      status = -4;
    }
  }
  esp_http_client_close(h);
  esp_http_client_cleanup(h);
  return status;
}

}  // namespace uplink
