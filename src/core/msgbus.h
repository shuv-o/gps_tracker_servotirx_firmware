#pragma once
// Outgoing message bus. Any task can publish; the cellular task delivers.
//
//   bus::publish("loc", json, /*qos*/1, /*retain*/false, /*persist*/true);
//   bus::event("ignition", "{\"on\":true}");
//
// Topic = <topic_root>/<device id>/<suffix>. Persistent messages survive
// network loss (stored in flash, replayed oldest-first on reconnect).
//
// E2EE: publish()/event() check core/dataclass.h. E2EE-class messages (loc, obd, dtc,
// driving events) never go out as plaintext: they are passed to the private sink
// (services/e2ee), which seals them into an envelope on e2e/<type> - or withholds
// them while the tracker is not paired. Without a sink they are dropped.
#include <Arduino.h>

struct OutMsg {
  char     suffix[24];
  uint8_t  qos;
  bool     retain;
  bool     persist;
  uint16_t len;
  char*    payload;   // heap (PSRAM) - owned by the message
};

namespace bus {
// Largest payload one publish can carry: the A7672's AT+CMQTTPAYLOAD accepts at most 10240 B
// (margin kept). Only the sealed e2e/diag report comes close (e2ee::MAX_DIAG_PLAINTEXT).
constexpr size_t MAX_PAYLOAD = 10000;
void begin(size_t depth = 48);
// Copies payload. Returns false if dropped.
bool publish(const char* suffix, const char* payload, uint8_t qos = 1, bool retain = false,
             bool persist = true);
// Event helper: {"ts":..,"ev":"<name>","d":<detailJson>}
bool event(const char* name, const char* detailJson = nullptr);
// Ops event straight into the flash queue: survives a reboot before it was sent
// (supervisor "watchdog" / "error" reports). Plaintext names only.
bool eventDurable(const char* name, const char* detailJson);
// E2EE-class payload of the given type ("loc", "info", "cmdresp", ...): sealed by
// the private sink or withheld. Never published in plaintext.
bool publishPrivate(const char* type, const char* payload, uint8_t qos = 1, bool retain = false,
                    bool persist = true);
typedef bool (*PrivateSink)(const char* type, const char* payload, size_t len, uint8_t qos, bool retain,
                            bool persist);
void setPrivateSink(PrivateSink sink);
// Local link tap (services/local, E2EE_PROTOCOL §14): sees every message published here -
// plaintext ops types and E2EE-class payloads BEFORE sealing - so the tracker can forward it
// to an authenticated app session. Must copy and return at once (called from any task).
typedef void (*Tap)(const char* type, const char* payload, size_t len);
void setTap(Tap tap);
// Consumer side (cellular task)
// The consumer task is notified (xTaskNotifyGive) whenever a message is queued (RAM or
// flash), so it can idle long instead of polling the queue (1.1.25).
void setConsumer(void* taskHandle);
OutMsg* take(uint32_t waitMs);
void release(OutMsg* m);
size_t pending();
OutMsg* make(const char* suffix, const char* payload, size_t len, uint8_t qos, bool retain, bool persist);
}  // namespace bus
