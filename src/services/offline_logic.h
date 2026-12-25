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

// ------------------------------------------------ hand-over to a phone (since 1.6.0)
// Web portal docs/E2EE_PROTOCOL.md §14.8: a member's phone next to the car copies what is
// waiting here. Only what is sealed anyway goes out (envelopes and their key announcements);
// ops messages stay for the server. Reading never removes anything.
inline bool relayable(const char* suffix, size_t n) {
  if (n == 4 && !memcmp(suffix, "keyx", 4)) return true;
  if (n < 5 || memcmp(suffix, "e2e/", 4)) return false;
  return !(n == 7 && !memcmp(suffix, "e2e/cmd", 7));
}

// Place in the queues after which the phone wants to go on: "<boot>.<p|m>.<segment>.<offset>".
// `boot` because segment numbers may start again after a restart.
struct Cursor {
  bool prio = true;
  uint32_t seg = 0, ofs = 0;
};
inline bool parseCursor(const char* s, uint32_t boot, Cursor& c) {
  unsigned long b = 0, seg = 0, ofs = 0;
  char q = 0, extra = 0;
  c = Cursor();
  if (!s || strlen(s) > 40 || sscanf(s, "%lu.%c.%lu.%lu%c", &b, &q, &seg, &ofs, &extra) != 4) return false;
  if (b != boot || (q != 'p' && q != 'm')) return false;
  c.prio = q == 'p';
  c.seg = (uint32_t)seg;
  c.ofs = (uint32_t)ofs;
  return true;
}
inline void writeCursor(char* out, size_t cap, uint32_t boot, const Cursor& c) {
  snprintf(out, cap, "%lu.%c.%lu.%lu", (unsigned long)boot, c.prio ? 'p' : 'm', (unsigned long)c.seg,
           (unsigned long)c.ofs);
}

// Collects records as lines "<suffix>\t<epoch>\t<payload>\n" (epoch 0 = clock was unknown).
// `room` counts what the text costs inside a JSON string.
struct Batch {
  Batch(char* o, size_t c, size_t r) : out(o), cap(c), room(r) {}  // (C++11: no aggregate here)
  char* out;
  size_t cap;       // bytes of `out`
  size_t room;      // JSON budget left
  size_t len = 0;
  uint32_t records = 0;
  bool full = false;
};
inline size_t jsonCost(const char* p, size_t n) {
  size_t c = n;
  for (size_t i = 0; i < n; i++) {
    uint8_t ch = (uint8_t)p[i];
    if (ch == '"' || ch == '\\' || ch == '\t' || ch == '\n') c++;
    else if (ch < 0x20 || ch == 0x7f) c += 5;
  }
  return c;
}

// Takes whole records from `buf` (n bytes of a segment, `last` = nothing follows in it).
// Returns the bytes dealt with; stops with b.full when the next record does not fit any more.
// A record that never fits, a torn or a corrupt one is passed over.
inline size_t takeRecords(const char* buf, size_t n, bool last, Batch& b) {
  size_t at = 0;
  while (at < n) {
    const char* line = buf + at;
    const char* nl = (const char*)memchr(line, '\n', n - at);
    if (!nl) return last || at == 0 ? n : at;  // torn end / longer than any record
    const size_t len = (size_t)(nl - line), next = at + len + 1;
    const char* t1 = (const char*)memchr(line, '\t', len);
    const char* t2 = t1 ? (const char*)memchr(t1 + 1, '\t', (size_t)(nl - t1 - 1)) : nullptr;
    const char* t3 = t2 ? (const char*)memchr(t2 + 1, '\t', (size_t)(nl - t2 - 1)) : nullptr;
    if (t3 && relayable(line, (size_t)(t1 - line))) {
      uint32_t epoch = 0;
      const char* p = t3 + 1;
      if (*p == 'e') {  // bounded by the '\n' at nl: parseEpoch stops at the first non-digit
        p = parseEpoch(p, &epoch);
      }
      const size_t plen = p < nl ? (size_t)(nl - p) : 0, slen = (size_t)(t1 - line);
      char mid[16];
      const int m = snprintf(mid, sizeof mid, "\t%lu\t", (unsigned long)epoch);
      const size_t cost = slen + (size_t)m + 2 + jsonCost(p, plen) + 2;
      const size_t size = slen + (size_t)m + plen + 1;
      if (plen >= 2 && p[0] == '{') {
        if (cost <= b.room && b.len + size <= b.cap) {
          memcpy(b.out + b.len, line, slen);
          memcpy(b.out + b.len + slen, mid, (size_t)m);
          memcpy(b.out + b.len + slen + m, p, plen);
          b.len += size;
          b.out[b.len - 1] = '\n';
          b.room -= cost;
          b.records++;
        } else if (b.records) {
          b.full = true;
          return at;
        }  // else: larger than a whole message (a full diagnosis): it goes through the cloud
      }
    }
    at = next;
  }
  return at;
}

}  // namespace offline_logic
