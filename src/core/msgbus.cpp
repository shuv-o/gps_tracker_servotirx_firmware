#include "core/msgbus.h"
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include "core/clock.h"
#include "core/counters.h"
#include "core/dataclass.h"
#include "core/log.h"
#include "services/offline_store.h"

namespace bus {

static QueueHandle_t s_q;
static volatile TaskHandle_t s_consumer = nullptr;

void setConsumer(void* taskHandle) { s_consumer = (TaskHandle_t)taskHandle; }
static inline void wakeConsumer() {
  if (TaskHandle_t t = s_consumer) xTaskNotifyGive(t);
}
static PrivateSink s_sink = nullptr;
static volatile Tap s_tap = nullptr;

void setPrivateSink(PrivateSink sink) { s_sink = sink; }
void setTap(Tap tap) { s_tap = tap; }

bool publishPrivate(const char* type, const char* payload, uint8_t qos, bool retain, bool persist) {
  if (Tap t = s_tap) t(type, payload, strlen(payload));
  if (s_sink) return s_sink(type, payload, strlen(payload), qos, retain, persist);
  CNT_INC(e2ee_withheld);
  return false;
}

void begin(size_t depth) { s_q = xQueueCreate(depth, sizeof(OutMsg*)); }

OutMsg* make(const char* suffix, const char* payload, size_t len, uint8_t qos, bool retain, bool persist) {
  OutMsg* m = (OutMsg*)calloc(1, sizeof(OutMsg));
  if (!m) return nullptr;
  m->payload = (char*)(psramFound() ? ps_malloc(len + 1) : malloc(len + 1));
  if (!m->payload) { free(m); return nullptr; }
  memcpy(m->payload, payload, len);
  m->payload[len] = 0;
  m->len = len;
  strlcpy(m->suffix, suffix, sizeof m->suffix);
  m->qos = qos;
  m->retain = retain;
  m->persist = persist;
  return m;
}

void release(OutMsg* m) {
  if (!m) return;
  free(m->payload);
  free(m);
}

bool publish(const char* suffix, const char* payload, uint8_t qos, bool retain, bool persist) {
  if (dataclass::isPrivateSuffix(suffix)) return publishPrivate(suffix, payload, qos, retain, persist);
  size_t len = strlen(payload);
  if (Tap t = s_tap) t(suffix, payload, len);
  if (len > MAX_PAYLOAD) { LOGE("BUS", "payload too large (%u) for %s", (unsigned)len, suffix); return false; }
  OutMsg* m = make(suffix, payload, len, qos, retain, persist);
  if (!m) { CNT_INC(msg_dropped); return false; }
  if (s_q && xQueueSend(s_q, &m, 0) == pdTRUE) { wakeConsumer(); return true; }
  // RAM queue full (network down for a while) -> straight to flash
  bool ok = persist && offline::store(m);
  if (ok) wakeConsumer();
  if (!ok) CNT_INC(msg_dropped);
  release(m);
  return ok;
}

bool event(const char* name, const char* detailJson) {
  char buf[512];
  snprintf(buf, sizeof buf, "{\"ts\":%lu,\"up\":%lu,\"ev\":\"%s\",\"d\":%s}", (unsigned long)clockx::now(),
           (unsigned long)(millis() / 1000), name, detailJson && *detailJson ? detailJson : "{}");
  if (dataclass::isPrivateEvent(name)) {
    LOGI("EVT", "%s (private details not logged)", name);  // may contain speed/VIN/position
    return publishPrivate("event", buf, 1, false, true);
  }
  LOGI("EVT", "%s %s", name, detailJson ? detailJson : "");
  return publish("event", buf, 1, false, true);
}

bool eventDurable(const char* name, const char* detailJson) {
  char buf[512];
  snprintf(buf, sizeof buf, "{\"ts\":%lu,\"up\":%lu,\"ev\":\"%s\",\"d\":%s}", (unsigned long)clockx::now(),
           (unsigned long)(millis() / 1000), name, detailJson && *detailJson ? detailJson : "{}");
  LOGI("EVT", "%s %s (flash)", name, detailJson ? detailJson : "");
  OutMsg* m = make("event", buf, strlen(buf), 1, false, true);
  if (!m) { CNT_INC(msg_dropped); return false; }
  bool ok = offline::store(m);  // the flash queue is sent first once MQTT is up
  release(m);
  if (ok) wakeConsumer();
  if (!ok) return publish("event", buf, 1, false, true);
  return true;
}

OutMsg* take(uint32_t waitMs) {
  OutMsg* m = nullptr;
  if (s_q && xQueueReceive(s_q, &m, pdMS_TO_TICKS(waitMs)) == pdTRUE) return m;
  return nullptr;
}

size_t pending() { return s_q ? uxQueueMessagesWaiting(s_q) : 0; }

}  // namespace bus
