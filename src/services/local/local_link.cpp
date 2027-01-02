// Local link service - see local_link.h (flow) and local_proto.h (protocol core).
#include "services/local/local_link.h"

#include <ArduinoJson.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

#include "core/clock.h"
#include "core/counters.h"
#include "core/log.h"
#include "core/msgbus.h"
#include "core/psram.h"
#include "core/supervisor.h"
#include "drivers/wifi_radio.h"
#include "fw_version.h"
#include "services/cmd_class.h"
#include "services/e2ee/e2ee.h"
#include "services/immob/immob.h"
#include "services/local/ble_link.h"
#include "services/local/local_proto.h"
#include "services/local/wifi_link.h"
#include "services/obd/obd.h"
#include "services/offline_store.h"
#include "services/ota.h"
#include "services/reporter.h"

namespace local {

static const char* TAG = "LOCAL";
static constexpr uint32_t HANDSHAKE_MS = 10000;
// §14.7: after answering a pairing request the link stays up this long so the answer
// reaches the app (BLE notifications are queued), then the tracker closes it
static constexpr uint32_t PAIR_LINGER_MS = 2000;
static constexpr uint32_t IDLE_MS = 60000;
static constexpr int EVT_DEPTH = 96;          // transport events (BLE writes are <= 244 B each)
static constexpr int TAP_DEPTH = 24;
static constexpr uint32_t BACKOFF_MIN_MS = 2000, BACKOFF_MAX_MS = 60000;
static constexpr uint32_t OBD_MIN_MS = 250, OBD_MAX_MS = 10000, LOC_MIN_MS = 1000, LOC_MAX_MS = 60000;

// Item copied by the bus tap (any task) for the local task.
struct TapItem {
  char type[12];
  uint16_t len;
  char* payload;
};

// Transport events in arrival order (up, bytes, down) - one queue, so a quick reconnect can
// never mix bytes of two connections.
struct Event {
  uint8_t slot, kind;  // kind 0 up, 1 data, 2 down
  uint16_t len;
  uint8_t* data;
};

struct Slot {
  explicit Slot(Transport tt) : t(tt) {}  // (C++11 build: no aggregate with member initializers)
  Transport t;
  Session* s = nullptr;
  Identity* id = nullptr;
  uint32_t openedMs = 0, lastRxMs = 0, doneMs = 0;
  uint32_t obdMs = 0, locMs = 0, lastObd = 0, lastLoc = 0;
};

class DevIdentity : public Identity {
 public:
  bool pins(Pins& out) override { return e2ee::localPins(out); }
  bool signDs(const uint8_t* m, size_t n, uint8_t sig[64]) override { return e2ee::signDs(m, n, sig); }
  const char* pair(const char* j, size_t n, std::string& resp) override { return e2ee::pairLocal(j, n, resp); }
};

static DevIdentity s_ident;
static Slot s_slots[2] = {Slot(Transport::Ble), Slot(Transport::Tcp)};
static QueueHandle_t s_tapQ = nullptr;
static QueueHandle_t s_evtQ = nullptr;
// the local task: producers notify it after queueing, so it handles a transport event or a
// live-stream item at once instead of at its next 10 / 50 ms step
static TaskHandle_t s_task = nullptr;
static inline void wake() {
  if (s_task) xTaskNotifyGive(s_task);
}
static volatile bool s_evtOverflow[2] = {false, false};
static volatile bool s_anyReady = false;
static uint32_t s_refuseUntil = 0, s_backoffMs = 0;
static int s_hb = -1;
static uint32_t s_ready = 0, s_failed = 0;

static bool transportSend(Transport t, const uint8_t* p, size_t n) {
  return t == Transport::Ble ? blelink::send(p, n) : wifilink::send(p, n);
}
static void transportDrop(Transport t) {
  if (t == Transport::Ble) blelink::disconnect();
  else wifilink::dropClient();
}

// ------------------------------------------------------------------ bus tap
// sms, call, ussd since 1.8.13 (ready.caps.msgs): without them an app beside a tracker without
// internet could dial a code but never see the answer. Same readers as in the cloud: the group.
static bool forwarded(const char* type) {
  static const char* const T[] = {"loc",  "obd",   "dtc",    "event",  "info", "alert", "diag",
                                  "units", "status", "health", "sms",    "call", "ussd"};
  for (const char* x : T)
    if (!strcmp(type, x)) return true;
  return false;
}

static void tap(const char* type, const char* payload, size_t len) {
  if (!s_anyReady || !s_tapQ || !forwarded(type) || len > MAX_SEALED_PLAINTEXT - 40) return;
  TapItem it{};
  strlcpy(it.type, type, sizeof it.type);
  it.len = (uint16_t)len;
  it.payload = (char*)(psramFound() ? ps_malloc(len + 1) : malloc(len + 1));
  if (!it.payload) {
    CNT_INC(local_drop);
    return;
  }
  memcpy(it.payload, payload, len);
  it.payload[len] = 0;
  if (xQueueSend(s_tapQ, &it, 0) != pdTRUE) {
    free(it.payload);
    CNT_INC(local_drop);
    return;
  }
  wake();
}

// ------------------------------------------------------------------ transport events
static void post(Transport t, uint8_t kind, const uint8_t* p, size_t n) {
  if (!s_evtQ) return;
  Event e{(uint8_t)t, kind, (uint16_t)n, nullptr};
  if (n) {
    e.data = (uint8_t*)(psramFound() ? ps_malloc(n) : malloc(n));
    if (!e.data) {
      s_evtOverflow[(int)t] = true;
      return;
    }
    memcpy(e.data, p, n);
  }
  // up/down must not get lost: wait a little for space; data overflow closes the session
  if (xQueueSend(s_evtQ, &e, kind == 1 ? 0 : pdMS_TO_TICKS(200)) != pdTRUE) {
    free(e.data);
    s_evtOverflow[(int)t] = true;
  }
  wake();  // also after an overflow: the task closes that session
}

void transportUp(Transport t) { post(t, 0, nullptr, 0); }
void transportDown(Transport t) { post(t, 2, nullptr, 0); }

void rx(Transport t, const uint8_t* p, size_t n) {
  while (n) {  // TCP reads can be larger than one event
    size_t k = n > 1024 ? 1024 : n;
    post(t, 1, p, k);
    p += k;
    n -= k;
  }
}

// ------------------------------------------------------------------ sessions
static void refreshReady() {
  bool any = false;
  for (Slot& s : s_slots) any = any || (s.s && s.s->state() == Session::St::Ready);
  s_anyReady = any;
}

static void endSession(Slot& s, bool dropTransport) {
  if (s.s) {
    const char* why = s.s->closeReason();
    Session::St st = s.s->state();
    if (st != Session::St::Ready && *why && strcmp(why, "io") && strcmp(why, "rate") && strcmp(why, "closed") &&
        strcmp(why, "transport") && strcmp(why, "done")) {
      // failed handshake: back off (2 s doubling to 60 s)
      s_failed++;
      if (!strcmp(why, "auth")) CNT_INC(local_auth_fail);
      s_backoffMs = s_backoffMs ? (s_backoffMs * 2 > BACKOFF_MAX_MS ? BACKOFF_MAX_MS : s_backoffMs * 2) : BACKOFF_MIN_MS;
      s_refuseUntil = millis() + s_backoffMs;
      LOGW(TAG, "%s handshake failed (%s), back off %lu ms", s.t == Transport::Ble ? "BLE" : "TCP", why,
           (unsigned long)s_backoffMs);
    }
    delete s.s;
    s.s = nullptr;
  }
  s_evtOverflow[(int)s.t] = false;
  s.obdMs = s.locMs = 0;
  if (dropTransport) transportDrop(s.t);
  refreshReady();
}

static void answerFw(Slot& s, const char* err, uint32_t at);

static void openSession(Slot& s) {
  endSession(s, false);
  Transport t = s.t;
  s.s = new (std::nothrow) Session(s_ident, [t](const uint8_t* p, size_t n) { return transportSend(t, p, n); });
  if (!s.s) {
    transportDrop(t);
    return;
  }
  Slot* slot = &s;
  s.s->setOnPiece([slot](uint32_t offset, const uint8_t* p, size_t n) {
    uint32_t at = 0;
    const char* err = ota::phonePiece(offset, p, n, at);
    answerFw(*slot, err, at);
  });
  s.openedMs = s.lastRxMs = millis();
  s.doneMs = 0;
}

static void sendJson(Slot& s, JsonDocument& d) {
  std::string out;
  serializeJson(d, out);
  if (!s.s->send(out)) LOGW(TAG, "send failed (%u B)", (unsigned)out.size());
}

static void sendData(Slot& s, const char* type, const char* payload, size_t len) {
  // {"t":"data","type":"<type>","p":<payload JSON>} without re-parsing the payload
  std::string m;
  m.reserve(len + 40);
  m += "{\"t\":\"data\",\"type\":\"";
  m += type;
  m += "\",\"p\":";
  m.append(payload, len);
  m += "}";
  if (m.size() <= MAX_SEALED_PLAINTEXT) s.s->send(m);
}

static void sendBuilt(Slot& s, const char* what, const char* type) {
  String p;
  if (report::build(what, p)) sendData(s, type, p.c_str(), p.length());
}

static void onReady(Slot& s) {
  s_ready++;
  // A member's app reached the new firmware: enough for an image that came without a server
  // connection. One that came over the network still has to reach the server itself.
  if (sup::otaPendingOffline()) sup::markHealthy();
  s_backoffMs = 0;
  s_refuseUntil = 0;
  CNT_INC(local_sessions);
  JsonDocument d;
  d["t"] = "ready";
  d["role"] = roleName(s.s->role());
  d["fw"] = FW_VERSION;
  JsonObject caps = d["caps"].to<JsonObject>();
  caps["wifi"] = true;
  caps["hist"] = true;  // since 1.6.0: "hist" below
  caps["fw"] = true;    // since 1.8.2: "fw" below
  caps["msgs"] = true;  // since 1.8.13: sms, call and ussd are forwarded too
  obd::State st = obd::state();
  caps["obd"] = st != obd::State::Disabled && st != obd::State::NoChip;
  JsonObject live = d["live"].to<JsonObject>();
  live["obd_ms_min"] = OBD_MIN_MS;
  live["loc_ms_min"] = LOC_MIN_MS;
  sendJson(s, d);
  // snapshot: plaintext info, vehicle info (sealed part), position, live data, codes
  String info;
  report::buildInfo(info);
  sendData(s, "info", info.c_str(), info.length());
  sendBuilt(s, "vehicle", "info");
  sendBuilt(s, "loc", "loc");
  if (obd::ignitionOn()) sendBuilt(s, "obd", "obd");
  sendBuilt(s, "dtc", "dtc");
  LOGI(TAG, "%s session ready (%s)", s.t == Transport::Ble ? "BLE" : "TCP", roleName(s.s->role()));
  refreshReady();
}

static uint32_t clampMs(JsonVariantConst v, uint32_t lo, uint32_t hi) {
  if (!v.is<uint32_t>()) return 0;
  uint32_t x = v.as<uint32_t>();
  if (x == 0) return 0;
  return x < lo ? lo : (x > hi ? hi : x);
}

static void onCommand(Slot& s, JsonObjectConst o) {
  const char* id = o["id"] | "";
  const char* line = o["cmd"] | "";
  JsonDocument r;
  r["t"] = "cmdresp";
  r["id"] = id;
  if (!*id || strlen(id) > 40 || !*line || strlen(line) > 600) {
    r["ok"] = false;
    r["out"] = "bad command";
    sendJson(s, r);
    return;
  }
  cmdclass::Cls cls = cmdclass::classify(line);
  if (!cmdclass::allowedE2e(cls, s.s->role() == Role::Admin)) {
    CNT_INC(cmd_refused);
    r["ok"] = false;
    r["out"] = cls == cmdclass::LOCAL ? "USB console only" : "needs an organization admin";
    sendJson(s, r);
    return;
  }
  std::string args, out;
  if (o["args"].is<JsonObjectConst>() && o["args"].size()) serializeJson(o["args"], args);
  CNT_INC(local_cmds);
  bool ok = e2ee::execCommand(id, line, args, out);
  if (out.size() > 4096) out.resize(4096);
  r["ok"] = ok;
  r["out"] = out;
  sendJson(s, r);
}

static void onWifi(Slot& s, JsonObjectConst o) {
  const char* op = o["op"] | "";
  JsonDocument r;
  r["t"] = "wifi";
  if (!strcmp(op, "on")) {
    wifilink::Info i;
    if (wifilink::on(i)) {
      r["on"] = true;
      r["ssid"] = i.ssid;
      r["psk"] = i.psk;
      r["ip"] = i.ip;
      r["port"] = i.port;
      r["ttl"] = i.ttl;
      e2ee::crypto::wipe(i.psk, sizeof i.psk);
    } else {
      r["on"] = false;
      r["error"] = "access point failed";
    }
  } else {
    if (s.t != Transport::Tcp) wifilink::off();  // a TCP session keeps its own link alive
    r["on"] = wifilink::active();
  }
  sendJson(s, r);
}

// §14.8 (since 1.6.0): {"t":"hist","after":<cursor>} -> the next records waiting in flash,
// signed with DS so that the server can take them from a phone it does not trust. One
// answer per question: the phone sets the pace and live values keep flowing in between.
static void onHist(Slot& s, JsonObjectConst o) {
  static constexpr size_t READ = 16384;  // > longest record (bus::MAX_PAYLOAD + header)
  static constexpr int READS = 6;        // per answer: ops records are only passed over
  static char* const raw = (char*)psram::alloc(READ);
  static char* const text = (char*)psram::alloc(HIST_MAX_BATCH + 1);
  JsonDocument r;
  r["t"] = "hist";
  local::Pins pins;
  offline_logic::Cursor c;
  offline_logic::parseCursor(o["after"] | "", sup::bootCount(), c);
  offline_logic::Batch b(text, HIST_MAX_BATCH, HIST_MAX_JSON);
  bool more = true;
  for (int i = 0; i < READS && !b.full; i++) {
    bool last = false;
    size_t n = offline::readAt(c, raw, READ, last);
    if (!n) {
      more = false;
      break;
    }
    c.ofs += (uint32_t)offline_logic::takeRecords(raw, n, last, b);
  }
  if (b.records) {
    text[b.len] = 0;
    uint8_t sig[64];
    if (!e2ee::localPins(pins) || !pins.paired ||
        !signRelay(s_ident, pins.imei, text, b.len, sig)) {
      r["error"] = "sign";
      sendJson(s, r);
      return;
    }
    r["batch"] = (const char*)text;
    r["sig"] = e2ee::crypto::b64u(sig, sizeof sig);
    CNT_ADD(local_hist, b.records);
  }
  char next[48];
  offline_logic::writeCursor(next, sizeof next, sup::bootCount(), c);
  r["next"] = next;
  r["more"] = more;
  sendJson(s, r);
}

// §14.9 (since 1.8.2): the app brings a firmware image. Checks and flash: ota.cpp.
static void answerFw(Slot& s, const char* err, uint32_t at) {
  JsonDocument r;
  r["t"] = "fw";
  if (err) {
    r["no"] = err;
  } else {
    r["at"] = at;
    if (ota::phoneReady()) r["state"] = "ready";
  }
  sendJson(s, r);
}

static void onFw(Slot& s, JsonObjectConst o) {
  if (strcmp(o["op"] | "", "begin")) return;
  fwsig::Signed sig{};
  uint32_t at = 0;
  const char* v = o["version"] | "";
  sig.size = o["size"].is<uint32_t>() ? o["size"].as<uint32_t>() : 0;
  const bool ok = sig.size && strlcpy(sig.version, v, sizeof sig.version) < sizeof sig.version &&
                  fwsig::parseHex32(o["sha256"] | "", sig.sha256) &&
                  e2ee::crypto::b64uDecodeFixed(o["sig"] | "", sig.sig, fwsig::SIG_LEN);
  const char* err = ok ? ota::phoneBegin(sig, at) : "bad";
  answerFw(s, err, at);
}

static void onMessage(Slot& s, const std::string& json) {
  JsonDocument d;
  if (deserializeJson(d, json) || !d.is<JsonObjectConst>()) return;  // ignored (sealed, so it was the app)
  JsonObjectConst o = d.as<JsonObjectConst>();
  const char* t = o["t"] | "";
  if (!strcmp(t, "ping")) {
    JsonDocument r;
    r["t"] = "pong";
    sendJson(s, r);
  } else if (!strcmp(t, "live")) {
    s.obdMs = clampMs(o["obd_ms"], OBD_MIN_MS, OBD_MAX_MS);
    s.locMs = clampMs(o["loc_ms"], LOC_MIN_MS, LOC_MAX_MS);
    s.lastObd = s.lastLoc = 0;
  } else if (!strcmp(t, "cmd")) {
    onCommand(s, o);
  } else if (!strcmp(t, "wifi")) {
    onWifi(s, o);
  } else if (!strcmp(t, "hist")) {
    onHist(s, o);
  } else if (!strcmp(t, "fw")) {
    onFw(s, o);
  }
  // unknown t: ignored (forward compatible, §14.3)
}

static void onBytes(Slot& s, const uint8_t* p, size_t n) {
  if (!s.s) return;  // bytes after a close: ignored until the next "up"
  s.lastRxMs = millis();
  if (s.s->state() == Session::St::WaitHello && s_refuseUntil && (int32_t)(s_refuseUntil - millis()) > 0) {
    s.s->refuse("rate");  // still backing off after failed handshakes
    endSession(s, true);
    return;
  }
  bool alive = s.s->feed(p, n, [&](const std::string& m) { onMessage(s, m); });
  if (s.s && s.s->takeJustReady()) onReady(s);
  if (alive && s.s && s.s->state() == Session::St::Done && !s.doneMs) {
    s.doneMs = millis();
    LOGI(TAG, "paired over %s", s.t == Transport::Ble ? "BLE" : "TCP");
  }
  if (!alive) endSession(s, true);
}

static void drainEvents() {
  Event e;
  int guard = 64;  // bounded work per loop
  while (guard-- && xQueueReceive(s_evtQ, &e, 0) == pdTRUE) {
    Slot& s = s_slots[e.slot & 1];
    if (e.kind == 0) {
      openSession(s);
    } else if (e.kind == 2) {
      if (s.s) {
        s.s->close("transport");
        endSession(s, false);
      }
    } else {
      onBytes(s, e.data, e.len);
    }
    free(e.data);
  }
}

static void serviceSlot(Slot& s) {
  if (!s.s) return;
  uint32_t now = millis();
  if (s_evtOverflow[(int)s.t]) {
    s.s->close("overflow");
    endSession(s, true);
    return;
  }
  if (s.s->state() == Session::St::Done) {
    if (now - s.doneMs > PAIR_LINGER_MS) {
      s.s->close("done");
      endSession(s, true);
    }
    return;
  }
  bool ready = s.s->state() == Session::St::Ready;
  if (!ready && now - s.openedMs > HANDSHAKE_MS) {
    s.s->close("timeout");
    endSession(s, true);
    return;
  }
  if (now - s.lastRxMs > IDLE_MS) {
    s.s->close("idle");
    endSession(s, true);
    return;
  }
  if (!ready) return;
  if (s.obdMs && now - s.lastObd >= s.obdMs) {
    s.lastObd = now;
    if (obd::ignitionOn()) sendBuilt(s, "obd", "obd");
  }
  if (s.locMs && now - s.lastLoc >= s.locMs) {
    s.lastLoc = now;
    sendBuilt(s, "loc", "loc");
  }
}

static void drainTap() {
  TapItem it;
  while (xQueueReceive(s_tapQ, &it, 0) == pdTRUE) {
    for (Slot& s : s_slots)
      if (s.s && s.s->state() == Session::St::Ready) sendData(s, it.type, it.payload, it.len);
    free(it.payload);
  }
}

// The vehicle is parked and the image is complete: tell the apps, restart into it.
static void installFw() {
  JsonDocument r;
  r["t"] = "fw";
  r["state"] = "installing";
  for (Slot& s : s_slots)
    if (s.s && s.s->state() == Session::St::Ready) sendJson(s, r);
  ota::phoneInstall();
}

static void task(void*) {
  s_hb = sup::registerTask("local", 30000);
  bool ble = blelink::begin();
  uint32_t lastTick = 0;
  for (;;) {
    sup::beat(s_hb);
    wifilink::poll();
    drainEvents();
    for (Slot& s : s_slots) serviceSlot(s);
    drainTap();
    if (millis() - lastTick >= 1000) {
      lastTick = millis();
      if (ble) blelink::tick();
      if (ota::phoneDue()) installFw();
    }
    // the step period stays while the app's Wi-Fi AP is up or a session is open (TCP
    // accept / reads are polled by wifilink::poll, handshake / idle timeouts); with
    // neither, only BLE events matter and they wake the task (wake()): 1 s for blelink::tick
    bool busy = s_anyReady || radio::apActive() || s_slots[0].s || s_slots[1].s;
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(s_anyReady ? 10 : busy ? 50 : 1000));
  }
}

bool inUse() { return s_slots[0].s || s_slots[1].s || radio::apActive(); }

void begin() {
  s_evtQ = xQueueCreate(EVT_DEPTH, sizeof(Event));
  s_tapQ = xQueueCreate(TAP_DEPTH, sizeof(TapItem));
  bus::setTap(tap);
  // ECDH / ECDSA (mbedTLS) and JSON need a roomy stack
  xTaskCreatePinnedToCore(task, "local", 12288, nullptr, 3, &s_task, 0);
}

void print(Print& out) {
  blelink::print(out);
  wifilink::print(out);
  for (Slot& s : s_slots) {
    const char* st = !s.s ? "none"
                     : s.s->state() == Session::St::Ready ? "ready"
                     : s.s->state() == Session::St::Closed ? "closed"
                     : s.s->state() == Session::St::Done   ? "paired, closing"
                                                          : "handshake";
    out.printf("session %s: %s%s%s, live obd %lu ms loc %lu ms\n", s.t == Transport::Ble ? "ble" : "tcp", st,
               s.s && s.s->state() == Session::St::Ready ? " as " : "",
               s.s && s.s->state() == Session::St::Ready ? roleName(s.s->role()) : "", (unsigned long)s.obdMs,
               (unsigned long)s.locMs);
  }
  out.printf("sessions ready %lu, failed handshakes %lu, back-off %lu ms\n", (unsigned long)s_ready,
             (unsigned long)s_failed, (unsigned long)s_backoffMs);
}

}  // namespace local
