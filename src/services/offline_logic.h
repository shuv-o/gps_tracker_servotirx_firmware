#pragma once
// Pure logic of the offline (store-and-forward) queue - no Arduino, host-testable
// (test/offline_host). services/offline_store.cpp does the flash I/O.
//
// Record line in a segment file (one per message):
//   <suffix>\t<qos>\t<retain>\te<epoch>\t<payload>\n      (since 1.1.13)
//   <suffix>\t<qos>\t<retain>\t<payload>\n                 (older firmware - still read)
// <epoch> = device clock when the message was queued (0 = clock not set yet). The payload
// is compact JSON and always starts with '{', so the optional "e<digits>" field is
// unambiguous.
//
// Two queues (docs/MQTT_PROTOCOL.md "Offline queue"):
//   * priority - sealed alerts, driving/trip events, DTCs, SMS and calls: small and rare, but the ones
//     an owner must not lose; replayed first, dropped only when this queue itself is full;
//   * main     - everything else (positions, OBD, health, ops events); its oldest segment
//     is dropped when full, so the newest data survives a long outage.
// Plaintext ops events (boot, watchdog) are NOT priority: a crash loop produces thousands
// and would push the alerts out.
//
// Delay marker: a record replayed DELAY_MARK_S or more after it was queued gets a
// plaintext "dly":<seconds> as the first key of its JSON (outside the sealed part of an
// envelope). The server uses it only to word notifications ("delayed alert") and to skip
// SMS for old alerts; the browser shows the trusted time from inside the ciphertext.
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

namespace offline_logic {

constexpr uint32_t DELAY_MARK_S = 120;          // younger records are sent unmarked
constexpr uint32_t MAX_DELAY_S = 400u * 86400u;  // cap (a clock error must not send nonsense)
constexpr uint32_t MIN_VALID_EPOCH = 1700000000;  // 2023-11: anything earlier = clock not set

inline bool isPriority(const char* suffix) {
  static const char* const P[] = {"e2e/alert", "e2e/event", "e2e/dtc", "e2e/sms", "e2e/call", "e2e/ussd"};
  if (!suffix) return false;
  for (const char* p : P)
    if (!strcmp(suffix, p)) return true;
  return false;
}

// "e<epoch>\t" field written after <retain>\t. Returns chars written (0 on overflow).
inline size_t epochField(char* out, size_t cap, uint32_t epoch) {
  int n = snprintf(out, cap, "e%lu\t", (unsigned long)epoch);
  return n > 0 && (size_t)n < cap ? (size_t)n : 0;
}

// Parses the optional epoch field at `p` (the text after the third tab). On success sets
// *epoch and returns the payload start; without the field returns `p` and *epoch = 0.
inline const char* parseEpoch(const char* p, uint32_t* epoch) {
  *epoch = 0;
  if (!p || *p != 'e') return p;
  const char* q = p + 1;
  uint64_t v = 0;
  int digits = 0;
  while (*q >= '0' && *q <= '9' && digits < 11) { v = v * 10 + (uint64_t)(*q - '0'); q++; digits++; }
  if (!digits || *q != '\t' || v > 0xFFFFFFFFull) return p;  // not our field: treat as payload
  *epoch = (uint32_t)v;
  return q + 1;
}

// Seconds the record waited, or -1 if unknown (clock not set then or now, clock went back).
inline int64_t delaySeconds(uint32_t queuedEpoch, uint32_t nowEpoch) {
  if (queuedEpoch < MIN_VALID_EPOCH || nowEpoch < MIN_VALID_EPOCH || nowEpoch < queuedEpoch) return -1;
  uint32_t d = nowEpoch - queuedEpoch;
  return d > MAX_DELAY_S ? (int64_t)MAX_DELAY_S : (int64_t)d;
}

// Writes the payload with "dly":<delay> as its first key into out. Returns the new length,
// or 0 if the payload is not a JSON object or out is too small (then send it unchanged).
inline size_t withDelay(const char* payload, size_t len, uint32_t delay, char* out, size_t cap) {
  if (!payload || len < 2 || payload[0] != '{') return 0;
  char head[24];
  int h = snprintf(head, sizeof head, "{\"dly\":%lu", (unsigned long)delay);
  if (h <= 0 || (size_t)h >= sizeof head) return 0;
  // "{}" -> {"dly":N} ; "{...}" -> {"dly":N,...}
  size_t i = 1;
  while (i < len && (payload[i] == ' ' || payload[i] == '\t')) i++;
  bool empty = i < len && payload[i] == '}';
  size_t total = (size_t)h + (empty ? 0 : 1) + (len - 1);
  if (total + 1 > cap) return 0;
  memcpy(out, head, (size_t)h);
  size_t o = (size_t)h;
  if (empty) {
    memcpy(out + o, payload + i, len - i);
    o += len - i;
  } else {
    out[o++] = ',';
    memcpy(out + o, payload + 1, len - 1);
    o += len - 1;
  }
  out[o] = 0;
  return o;
}

}  // namespace offline_logic
