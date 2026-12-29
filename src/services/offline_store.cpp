// Store-and-forward queue in flash (LittleFS): messages produced while MQTT is
// unreachable, replayed oldest-first once it is back. Rules in services/offline_logic.h
// (record format, priority types, delay marker) and docs/MQTT_PROTOCOL.md "Offline queue".
//
// Layout: two segment queues, each a run of numbered files of SEG_BYTES:
//   /q/<n>.log  + /q/tail    main queue (positions, OBD, health, ops events)
//   /qk/<n>.log + /qk/tail   priority queue (sealed alerts, driving events, DTCs)
// Capacity follows the partition: the priority queue gets PRIO_SHARE of the usable
// space, the main queue the rest (a 3.4 MB partition -> ~2.5 MB usable as before; the
// larger factory layout, docs/FACTORY.md, gives ~7 MB). A full queue drops its OWN oldest
// segment, so a flood of positions never removes an alert.
#include "services/offline_store.h"
#include <LittleFS.h>
#include <freertos/semphr.h>
#include "core/clock.h"
#include "core/counters.h"
#include "core/log.h"
#include "core/supervisor.h"
#include "services/offline_logic.h"

namespace offline {

static const char* TAG = "STORE";
static const size_t SEG_BYTES = 32 * 1024;
static const float USABLE_SHARE = 0.75f;  // of the partition: LittleFS metadata, tail files, headroom
static const float PRIO_SHARE = 0.15f;    // of the usable segments, for the priority queue
static const uint32_t MIN_MAIN_SEGS = 8, MIN_PRIO_SEGS = 2;

struct Queue {
  Queue(const char* d, bool p) : dir(d), prio(p) {}
  const char* dir;
  bool prio;
  uint32_t maxSegs = 0;
  uint32_t head = 0, tail = 0;  // segment numbers: write head, read tail
  uint32_t tailOfs = 0;         // read offset in the tail segment
  uint32_t peekNext = 0;        // offset after the peeked record
  uint32_t peekSeg = 0;         // segment it is in: a full queue may drop it before ack()
  uint32_t count = 0;
};

static Queue s_main("/q", false);
static Queue s_prio("/qk", true);
static Queue* s_peeked = nullptr;  // queue of the last peek() (for ack())
static SemaphoreHandle_t s_mtx;
static bool s_ok = false;

struct Lock {
  Lock() { xSemaphoreTake(s_mtx, portMAX_DELAY); }
  ~Lock() { xSemaphoreGive(s_mtx); }
};

static String segPath(const Queue& q, uint32_t n) { return String(q.dir) + "/" + String(n) + ".log"; }
static String tailPath(const Queue& q) { return String(q.dir) + "/tail"; }

static void saveTail(const Queue& q) {
  File f = LittleFS.open(tailPath(q), "w");
  if (f) { f.printf("%lu %lu", (unsigned long)q.tail, (unsigned long)q.tailOfs); f.close(); }
}

static uint32_t countLines(const String& path, uint32_t from) {
  File f = LittleFS.open(path, "r");
  if (!f) return 0;
  f.seek(from);
  uint32_t n = 0;
  uint8_t buf[256];
  while (int k = f.read(buf, sizeof buf))
    for (int i = 0; i < k; i++) n += buf[i] == '\n';
  f.close();
  return n;
}

static void openQueue(Queue& q) {
  if (!LittleFS.exists(q.dir)) LittleFS.mkdir(q.dir);
  uint32_t lo = UINT32_MAX, hi = 0;
  File dir = LittleFS.open(q.dir);
  for (File f = dir.openNextFile(); f; f = dir.openNextFile()) {
    String n = f.name();
    if (n.endsWith(".log")) {
      uint32_t v = n.toInt();
      lo = min(lo, v);
      hi = max(hi, v);
    }
  }
  if (lo == UINT32_MAX) lo = hi = 1;
  q.tail = lo;
  q.head = hi;
  q.tailOfs = 0;
  File t = LittleFS.open(tailPath(q), "r");
  if (t) {
    unsigned long a = 0, b = 0;
    String s = t.readString();
    if (sscanf(s.c_str(), "%lu %lu", &a, &b) == 2 && a == q.tail) q.tailOfs = b;
    t.close();
  }
  q.count = 0;
  // Reads the whole queue: after days without internet that is up to 7 MB. Start-up is watched
  // (30 s), so every segment counts as progress - else a full queue could be a boot loop.
  for (uint32_t n = q.tail; n <= q.head; n++) {
    q.count += countLines(segPath(q, n), n == q.tail ? q.tailOfs : 0);
    sup::feed();
  }
}

bool begin() {
  s_mtx = xSemaphoreCreateMutex();
  if (!LittleFS.begin(true, "/littlefs", 10, "spiffs")) {
    LOGE(TAG, "LittleFS mount failed - offline storage disabled");
    return false;
  }
  // capacity from the real partition size: the same firmware runs on the original
  // 3.4 MB layout (OTA-updated trackers) and on the larger factory layout
  uint32_t segs = (uint32_t)(LittleFS.totalBytes() * USABLE_SHARE / SEG_BYTES);
  s_prio.maxSegs = max(MIN_PRIO_SEGS, (uint32_t)(segs * PRIO_SHARE));
  s_main.maxSegs = max(MIN_MAIN_SEGS, segs > s_prio.maxSegs ? segs - s_prio.maxSegs : 0);
  openQueue(s_main);
  openQueue(s_prio);
  s_ok = true;
  LOGI(TAG, "offline queue: %lu + %lu priority records (capacity %lu + %lu x %u KB of %lu KB)",
       (unsigned long)s_main.count, (unsigned long)s_prio.count, (unsigned long)s_main.maxSegs,
       (unsigned long)s_prio.maxSegs, (unsigned)(SEG_BYTES / 1024), (unsigned long)(LittleFS.totalBytes() / 1024));
  return true;
}

static bool storeIn(Queue& q, const OutMsg* m) {
  File f = LittleFS.open(segPath(q, q.head), "a");
  if (f && f.size() >= SEG_BYTES) {
    f.close();
    q.head++;
    f = LittleFS.open(segPath(q, q.head), "a");
  }
  if (!f) { LOGE(TAG, "open segment failed (%s)", q.dir); return false; }
  // full: drop this queue's oldest segment (keeps the newest data of the same class)
  if (q.head - q.tail >= q.maxSegs) {
    uint32_t lost = countLines(segPath(q, q.tail), q.tailOfs);
    LittleFS.remove(segPath(q, q.tail));
    q.tail++;
    q.tailOfs = 0;
    q.count -= min(q.count, lost);
    if (q.prio) CNT_ADD(q_prio_dropped, lost);
    else CNT_ADD(q_dropped, lost);
    saveTail(q);
    LOGW(TAG, "%s full, dropped %lu oldest records", q.prio ? "priority queue" : "queue", (unsigned long)lost);
  }
  char ef[16];
  size_t en = offline_logic::epochField(ef, sizeof ef, clockx::valid() ? (uint32_t)clockx::now() : 0);
  f.printf("%s\t%u\t%u\t", m->suffix, m->qos, m->retain ? 1 : 0);
  if (en) f.write((const uint8_t*)ef, en);
  // payloads are compact JSON (no newlines); sanitise just in case
  for (uint16_t i = 0; i < m->len; i++) {
    char c = m->payload[i];
    f.write((uint8_t)(c == '\n' || c == '\r' ? ' ' : c));
  }
  f.write('\n');
  f.close();
  q.count++;
  CNT_INC(q_stored);
  return true;
}

bool store(const OutMsg* m) {
  if (!s_ok || !m) return false;
  Lock l;
  return storeIn(offline_logic::isPriority(m->suffix) ? s_prio : s_main, m);
}

// Oldest record of q, or nullptr if q is empty. Skips corrupt lines.
static OutMsg* peekIn(Queue& q) {
  for (;;) {
    if (q.count == 0) return nullptr;
    String path = segPath(q, q.tail);
    File f = LittleFS.open(path, "r");
    if (!f || q.tailOfs >= f.size()) {
      if (f) f.close();
      if (q.tail >= q.head) { q.count = 0; return nullptr; }  // everything read: resync counter
      LittleFS.remove(path);
      q.tail++;
      q.tailOfs = 0;
      saveTail(q);
      continue;
    }
    f.seek(q.tailOfs);
    String line = f.readStringUntil('\n');
    q.peekNext = f.position();
    q.peekSeg = q.tail;
    f.close();
    int t1 = line.indexOf('\t'), t2 = line.indexOf('\t', t1 + 1), t3 = line.indexOf('\t', t2 + 1);
    // corrupt (or grown together by a failed write, so nobody could ever send it): skip
    if (t1 < 1 || t1 >= (int)sizeof(OutMsg::suffix) || t2 < 0 || t3 < 0 || line.length() > bus::MAX_PAYLOAD + 64) {
      q.tailOfs = q.peekNext;
      if (q.count) q.count--;
      continue;
    }
    uint32_t queued = 0;
    const char* rest = line.c_str() + t3 + 1;
    const char* payload = offline_logic::parseEpoch(rest, &queued);
    size_t plen = line.length() - (size_t)(payload - line.c_str());
    String suffix = line.substring(0, t1);
    uint8_t qos = line.substring(t1 + 1, t2).toInt();
    bool retain = line.substring(t2 + 1, t3).toInt();
    int64_t dly = clockx::valid() ? offline_logic::delaySeconds(queued, (uint32_t)clockx::now()) : -1;
    if (dly >= (int64_t)offline_logic::DELAY_MARK_S) {
      size_t cap = plen + 24;
      char* buf = (char*)ps_malloc(cap);
      size_t n = buf ? offline_logic::withDelay(payload, plen, (uint32_t)dly, buf, cap) : 0;
      if (n && n <= bus::MAX_PAYLOAD) {
        OutMsg* m = bus::make(suffix.c_str(), buf, n, qos, retain, true);
        free(buf);
        if (m) return m;
      } else if (buf) {
        free(buf);
      }
    }
    return bus::make(suffix.c_str(), payload, plen, qos, retain, true);
  }
}

OutMsg* peek() {
  if (!s_ok) return nullptr;
  Lock l;
  // priority first: after a long outage the owner learns about alerts before the
  // position backlog has drained
  if (OutMsg* m = peekIn(s_prio)) { s_peeked = &s_prio; return m; }
  if (OutMsg* m = peekIn(s_main)) { s_peeked = &s_main; return m; }
  s_peeked = nullptr;
  return nullptr;
}

void ack() {
  if (!s_ok || !s_peeked) return;
  Lock l;
  Queue& q = *s_peeked;
  s_peeked = nullptr;
  if (q.tail != q.peekSeg) return;  // dropped (and counted) while it was being sent
  q.tailOfs = q.peekNext;
  if (q.count) q.count--;
  CNT_INC(q_replayed);
  static uint8_t n = 0;
  if (++n % 10 == 0 || q.count == 0) saveTail(q);  // limit flash writes
}

size_t readAt(offline_logic::Cursor& c, char* buf, size_t cap, bool& last) {
  last = true;
  if (!s_ok) return 0;
  Lock l;
  for (;;) {
    const Queue& q = c.prio ? s_prio : s_main;
    if (c.seg < q.tail || c.seg > q.head || (c.seg == q.tail && c.ofs < q.tailOfs)) {
      c.seg = q.tail;  // sent or dropped meanwhile, or the queue was cleared
      c.ofs = q.tailOfs;
    }
    for (; c.seg <= q.head; c.seg++, c.ofs = 0) {
      File f = LittleFS.open(segPath(q, c.seg), "r");
      if (!f) continue;
      const size_t size = f.size();
      if (c.ofs < size && f.seek(c.ofs)) {
        const size_t n = f.read((uint8_t*)buf, min(cap, size - c.ofs));
        f.close();
        if (n) {
          last = c.ofs + n >= size;
          return n;
        }
      } else {
        f.close();
      }
      if (c.seg == q.head) break;  // keep the place: new records are appended here
    }
    if (!c.prio) return 0;
    c = offline_logic::Cursor();
    c.prio = false;
  }
}

uint32_t count() { return s_main.count + s_prio.count; }
uint32_t priorityCount() { return s_prio.count; }

uint32_t bytes() { return s_ok ? LittleFS.usedBytes() : 0; }
bool ready() { return s_ok; }
uint32_t capacityBytes() { return s_ok ? (s_main.maxSegs + s_prio.maxSegs) * SEG_BYTES : 0; }

static void clearQueue(Queue& q) {
  for (uint32_t n = q.tail; n <= q.head; n++) LittleFS.remove(segPath(q, n));
  LittleFS.remove(tailPath(q));
  q.tail = q.head = q.head + 1;
  q.tailOfs = 0;
  q.count = 0;
}

void clear() {
  if (!s_ok) return;
  Lock l;
  clearQueue(s_main);
  clearQueue(s_prio);
  s_peeked = nullptr;
}

}  // namespace offline
