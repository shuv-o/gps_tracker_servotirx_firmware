#include <nvs.h>
#include "core/deadline.h"
#include "services/reporter.h"
#include <ArduinoJson.h>
#include <math.h>
#include "core/clock.h"
#include "core/runtime.h"
#include "core/config.h"
#include "core/counters.h"
#include "core/log.h"
#include "core/msgbus.h"
#include "core/supervisor.h"
#include "drivers/modem_hw.h"
#include "drivers/status_led.h"
#include "fw_version.h"
#include "services/alerts/alerts.h"
#include "services/cellular.h"
#include "services/e2ee/e2ee.h"
#include "services/gnss.h"
#include "services/immob/immob.h"
#include "services/mqtt_client.h"
#include "services/obd/obd.h"
#include "services/offline_store.h"
#include "services/ota.h"
#include "services/power.h"
#include "services/start_logic.h"
#include "services/uplink/uplink.h"
#include "services/wifiloc.h"

namespace report {

static int s_hb = -1;

const char* fwVersion() { return FW_VERSION; }

static bool publishDoc(const char* suffix, JsonDocument& doc, bool persist = true, bool retain = false) {
  String s;
  serializeJson(doc, s);
  return bus::publish(suffix, s.c_str(), 1, retain, persist);
}

static void stamp(JsonDocument& doc) {
  doc["ts"] = clockx::now();
  doc["up"] = millis() / 1000;
}

// ------------------------------------------------------------------ builders
static void addCell(JsonObject c) {
  NetInfo n;
  cell::snapshot(n);
  char mcc[4] = "", mnc[4] = "";
  sscanf(n.mccmnc, "%3[0-9]-%3[0-9]", mcc, mnc);  // "470-02"
  if (mcc[0]) c["mcc"] = mcc;
  if (mnc[0]) c["mnc"] = mnc;
  c["tac"] = n.tac;
  c["cid"] = n.cellId;
  c["rat"] = n.rat;
  c["csq"] = n.csq;
  if (n.rsrp) c["rsrp"] = n.rsrp;
}

// loc payload. forCloud adds the Wi-Fi scan (basement hints / learning samples for the
// browser's Wi-Fi map); the local link's live stream (forCloud=false) leaves it out.
// Vehicle moving, debounced in schedule() (10 s to start, 60 s to stop). Sent as loc.mv: a
// standing GNSS jitters by a few km/h, and the raw per-fix flag would flip Driving/Parked
// in the apps every second in live mode.
static bool s_moving = false;

static void locDoc(JsonDocument& d, bool forCloud) {
  LocInfo l;
  gnss::snapshot(l);
  stamp(d);
  d["src"] = gnss::srcName(l.src);
  if (l.valid) {
    d["lat"] = serialized(String(l.lat, 6));
    d["lon"] = serialized(String(l.lon, 6));
    d["alt"] = (int)l.alt;
    d["fix_ts"] = l.fixEpoch;
    d["age"] = l.ageMs / 1000;
    if (l.src == LocSrc::Gnss) {
      // stationary filter: a parked vehicle reports 0, not the GNSS jitter below move_kmh
      const float spd = !s_moving && l.speedKmh < cfg().move_kmh ? 0.0f : l.speedKmh;
      d["spd"] = serialized(String(spd, 1));
      d["crs"] = (int)l.course;
      d["hdop"] = serialized(String(l.hdop, 1));
      d["sat"] = l.sats;
      if (l.held) d["hold"] = true;  // averaged place of a standing vehicle (gnss_filter.h PlaceHold)
    }
    if (l.stands) d["kept"] = true;  // src last: not moved since fix_ts (gnss_aid.h KeepPlace)
    if (l.accuracyM > 0) d["acc"] = (int)l.accuracyM;
    // a stale network position, not a GNSS point: must never teach the browser's Wi-Fi map
    if (l.lastFromNet) d["last_src"] = "net";
  }
  bool obdOk;
  float v = obd::speedKmh(&obdOk);
  if (obdOk) d["obd_spd"] = (int)v;
  d["mv"] = s_moving;  // debounced (see s_moving); raw speed is in spd / obd_spd
  if (obd::ignitionReadable()) d["ign"] = obd::ignitionOn();
  d["odo"] = serialized(String(l.odometerKm, 2));
  addCell(d["cell"].to<JsonObject>());
  if (!forCloud) return;
  // no fix: basement hints; with a fix: an occasional learning sample (wifiloc.h)
  bool fix = l.valid && l.src == LocSrc::Gnss;
  wifiloc::addToLoc(d.as<JsonObject>(), fix, l.lat, l.lon);
}

static bool sendLoc(bool persist = true) {
  JsonDocument d;
  locDoc(d, true);
  return publishDoc("loc", d, persist);
}

// ------------------------------------------------------------------ live mode
static const char* TAG = "RPT";
static volatile uint32_t s_liveUntilMs = 0;  // 0 = off

void live(uint32_t seconds) {
  if (seconds > LIVE_MAX_S) seconds = LIVE_MAX_S;
  uint32_t until = seconds ? millis() + seconds * 1000UL : 0;
  if (seconds && !until) until = 1;
  s_liveUntilMs = until;
  power::setLiveUntil(until);
}

uint32_t liveRemainingS() {
  const uint32_t until = s_liveUntilMs;
  if (!until) return 0;
  const int32_t left = (int32_t)(until - millis());
  return left > 0 ? (uint32_t)left / 1000 + 1 : 0;
}

static bool liveActive() {
  if (!s_liveUntilMs) return false;
  if (liveRemainingS()) return true;
  s_liveUntilMs = 0;
  LOGI(TAG, "live mode ended");
  return false;
}

// Interval in live mode: rpt_live_s, at least 3 s on 2G (a publish takes 1-3 s there).
static uint32_t liveIntervalMs() {
  uint32_t s = (uint32_t)cfg().rpt_live_s;
  if (cell::onGsm() && s < 3) s = 3;
  return (s ? s : 1) * 1000UL;
}

static bool sendObd() {
  JsonDocument d;
  stamp(d);
  obd::toJson(d.as<JsonObject>());
  return publishDoc("obd", d);
}

static bool sendDtc() {
  JsonDocument d;
  stamp(d);
  obd::dtcJson(d.as<JsonObject>());
  return publishDoc("dtc", d);
}

// ---- the three board LEDs (docs/MQTT_PROTOCOL.md `led`, drivers/led_logic.h) ----------
static ledlogic::Net ledNet(NetPhase p);

static ledlogic::LedState boardLeds() {
  NetInfo n;
  cell::snapshot(n);
  ledlogic::LedState s;
  s.st = led::opsCode();  // never the immobilizer (E2EE-class)
  const int32_t b = cfg().led_bright;
  s.bright = (uint8_t)(b < 0 ? 0 : b > 255 ? 255 : b);
  s.modem = modemhw::isOn();
  s.net = ledlogic::netLed(s.modem, cell::modemAsleep(), ledNet(n.phase), cell::onGsm(), n.dataUp);
  return s;
}

static void putLeds(JsonObject o, const ledlogic::LedState& s) {
  o["st"] = ledlogic::name(s.st);
  o["bright"] = s.bright;
  o["modem"] = s.modem;
  o["net"] = ledlogic::netLedName(s.net);
}

// Live `led` message: on a change (ReportGate: held 1 s, at most every 3 s, parking /
// driving never triggers), QoS 0, not retained, never queued offline.
static ledlogic::ReportGate s_ledGate;
static bool s_ledConn = false;

static void reportLeds() {
  const bool conn = mqtt::connected();
  if (conn && !s_ledConn) s_ledGate.reset();  // new session: report the current state once
  s_ledConn = conn;
  if (!conn) return;
  const ledlogic::LedState s = boardLeds();
  const uint32_t now = millis();
  if (!s_ledGate.due(s, now)) return;
  JsonDocument d;
  d["ts"] = clockx::now();
  putLeds(d["leds"].to<JsonObject>(), s);
  String out;
  serializeJson(d, out);
  if (bus::publish("led", out.c_str(), 0, false, false)) s_ledGate.sent(s, now);
}

bool build(const char* what, String& out) {
  JsonDocument d;
  if (!strcmp(what, "loc")) {
    locDoc(d, false);
  } else if (!strcmp(what, "obd")) {
    stamp(d);
    obd::toJson(d.as<JsonObject>());
  } else if (!strcmp(what, "dtc")) {
    stamp(d);
    obd::dtcJson(d.as<JsonObject>());
  } else if (!strcmp(what, "vehicle")) {
    stamp(d);
    obd::vehicleJson(d["obd"].to<JsonObject>());
    immob::infoJson(d["immob"].to<JsonObject>());
  } else {
    return false;
  }
  out = "";
  serializeJson(d, out);
  return true;
}

static bool sendHealth() {
  JsonDocument d;
  stamp(d);
  d["fw"] = FW_VERSION;
  d["boot"] = sup::bootCount();
  d["rst"] = sup::resetReason();
  d["safe"] = sup::safeMode();
  d["heap"] = ESP.getFreeHeap();
  d["heap_min"] = ESP.getMinFreeHeap();
  d["heap_blk"] = ESP.getMaxAllocHeap();  // largest internal block: fragmentation
  d["psram"] = ESP.getFreePsram();
  if (psramFound()) d["psram_min"] = ESP.getMinFreePsram();
  d["mcu_temp"] = serialized(String(temperatureRead(), 1));
  d["clk"] = clockx::sourceName();
  d["q_flash"] = offline::count();
  d["q_ram"] = bus::pending();
  d["q_bytes"] = offline::bytes();
  d["q_prio"] = offline::priorityCount();  // alerts / driving events / DTCs waiting (priority queue)
  d["q_cap"] = offline::capacityBytes();   // queue capacity of this partition layout
  nvs_stats_t nv{};
  if (nvs_get_stats(nullptr, &nv) == ESP_OK) {  // settings storage: pairing + config live here
    d["nvs_used"] = nv.used_entries;
    d["nvs_total"] = nv.total_entries;
  }
  // power (ops): parked state drives modem sleep / slower polling, eco = 80 MHz core
  d["pwr"] = power::modeName();
  d["eco"] = power::eco();
  d["cpu"] = getCpuFrequencyMhz();
  runtime::healthJson(d["rt"].to<JsonObject>());  // powered time, modem sleep, power-ons (ops)
  d["led"] = ledlogic::name(led::opsCode());  // what the LED shows, immobilizer left out (E2EE)
  putLeds(d["leds"].to<JsonObject>(), boardLeds());  // the three board LEDs (since 1.1.17)
  d["log_e"] = logx::errorCount();
  d["log_w"] = logx::warnCount();
  cell::toJson(d["net"].to<JsonObject>());
  mqtt::toJson(d["mqtt"].to<JsonObject>());
  if (uplink::configured()) uplink::toJson(d["wnet"].to<JsonObject>());  // state, signal - never names
  gnss::toJson(d["gnss"].to<JsonObject>());
  obd::healthJson(d["obd"].to<JsonObject>());
  JsonObject c = d["cnt"].to<JsonObject>();
  forEachCounter([&](const char* n, uint32_t v) { if (v) c[n] = v; });
  return publishDoc("health", d, false);
}

void buildInfo(String& out) {
  JsonDocument d;
  NetInfo n;
  cell::snapshot(n);
  d["ts"] = clockx::now();
  d["fw"] = FW_VERSION;
  d["fw_build"] = __DATE__ " " __TIME__;
  d["hw"] = HW_REVISION;
  d["name"] = cfg().dev_name;
  d["imei"] = n.imei;
  d["iccid"] = n.iccid;
  d["imsi"] = n.imsi;
  d["modem"] = n.model;
  d["modem_fw"] = n.modemFw;
  d["boot"] = sup::bootCount();
  d["rst"] = sup::resetReason();
  if (sup::lastCrash()[0]) d["crash"] = sup::lastCrash();
  if (sup::lastStall()[0]) d["stall"] = sup::lastStall();
  d["safe"] = sup::safeMode();
  d["ota_pending"] = sup::otaPendingVerify();
  obd::infoJson(d["obd"].to<JsonObject>());
  JsonObject r = d["rpt"].to<JsonObject>();
  r["move_s"] = cfg().rpt_move_s;
  r["park_s"] = cfg().rpt_park_s;
  r["batt_s"] = cfg().rpt_batt_s;
  r["obd_s"] = cfg().rpt_obd_s;
  r["health_s"] = cfg().rpt_health_s;
  e2ee::infoJson(d["e2ee"].to<JsonObject>());  // public device keys + pairing state
  serializeJson(d, out);
}

// Vehicle part of info (VIN, supported PIDs): E2EE-class -> sealed e2e/info envelope
// when paired, withheld otherwise (the bus routes publishPrivate to the E2EE sink).
bool sendVehicleInfo() {
  JsonDocument d;
  stamp(d);
  obd::vehicleJson(d["obd"].to<JsonObject>());
  immob::infoJson(d["immob"].to<JsonObject>());  // DIAGNOSTICS.md §2 rule 6
  runtime::usageJson(d["rt"].to<JsonObject>());   // active / parked time: how the car is used
  String s;
  serializeJson(d, s);
  return bus::publishPrivate("info", s.c_str(), 1, false, false);
}

bool send(const char* what) {
  if (!strcmp(what, "loc")) return sendLoc();
  if (!strcmp(what, "obd")) return sendObd();
  if (!strcmp(what, "dtc")) return sendDtc();
  if (!strcmp(what, "health")) return sendHealth();
  if (!strcmp(what, "info")) {
    String s;
    buildInfo(s);
    bool ok = bus::publish("info", s.c_str(), 1, true, false);
    sendVehicleInfo();
    return ok;
  }
  return false;
}

// ------------------------------------------------------------------ policy
static double s_lastLat = 0, s_lastLon = 0;
static float s_lastCourse = -1;
static uint32_t s_lastLocMs = 0, s_lastObdMs = 0, s_lastHealthMs = 0;
static uint32_t s_moveChangeMs = 0;
static uint32_t s_lastKeptMs = 0;  // last loc that is stored when offline (s_lastLocMs: any loc)
static StartWatch s_start;

// A normal position report: kept in the queue without a connection.
static void keepLoc(uint32_t now) {
  sendLoc();
  s_lastLocMs = s_lastKeptMs = now;
}
static bool s_prevIgn = false, s_prevFix = false;

static double distM(double a1, double o1, double a2, double o2) {
  const double R = 6371008.8, r = M_PI / 180.0;
  double x = (o2 - o1) * r * cos((a1 + a2) * r / 2), y = (a2 - a1) * r;
  return sqrt(x * x + y * y) * R;
}

static void schedule() {
  const Config& c = cfg();
  uint32_t now = millis();
  LocInfo l;
  gnss::snapshot(l);
  bool obdOk;
  float obdSpd = obd::speedKmh(&obdOk);
  bool rawMoving = l.moving || (obdOk && obdSpd >= c.move_kmh);

  // debounce moving / stopped (10 s to start, 60 s to stop)
  if (rawMoving != s_moving) {
    if (!s_moveChangeMs) s_moveChangeMs = now;
    if (now - s_moveChangeMs > (rawMoving ? 10000UL : 60000UL)) {
      s_moving = rawMoving;
      s_moveChangeMs = 0;
      bus::event(s_moving ? "moving" : "stopped", nullptr);
      keepLoc(now);
    }
  } else {
    s_moveChangeMs = 0;
  }

  bool fix = l.valid && l.src == LocSrc::Gnss;
  if (fix != s_prevFix) {
    s_prevFix = fix;
    char d[48];
    snprintf(d, sizeof d, "{\"src\":\"%s\"}", gnss::srcName(l.src));
    bus::event(fix ? "gnss_fix" : "gnss_lost", d);
    // the first position after a garage goes out at once, not at the end of an interval of up
    // to rpt_park_s (a GNSS that comes and goes while parked: at most one a minute)
    if (fix && now - s_lastLocMs >= (obd::ignitionOn() ? 2000UL : 60000UL)) keepLoc(now);
  }

  // the start of a drive: GNSS every second from the ignition on, positions every second from
  // the first movement
  const uint32_t startMs = (uint32_t)c.rpt_start_s * 1000UL;
  const bool ign = obd::ignitionOn();
  const bool starting = s_start.feed(now, obd::ignitionReadable(), ign, rawMoving, startMs);
  if (startMs && ign && !s_prevIgn) power::setFastGnssUntil(now + 60000UL);
  if (starting) power::setFastGnssUntil(now + 5000UL);

  // location - live mode first: someone watches the live map (not stored when offline)
  if (liveActive() && mqtt::connected()) {
    if (now - s_lastLocMs + 150 >= liveIntervalMs()) {  // schedule() runs ~1 Hz: allow jitter
      sendLoc(false);
      s_lastLocMs = s_lastKeptMs = now;
      s_lastLat = l.lat;
      s_lastLon = l.lon;
      s_lastCourse = fix ? l.course : -1;
    }
  } else {
    // on the backup battery: one interval whatever the vehicle does (docs/ALERTS.md §3.2)
    const bool batt = power::onBattery();
    uint32_t interval = (batt ? c.rpt_batt_s : s_moving ? c.rpt_move_s : c.rpt_park_s) * 1000UL;
    bool due = now - s_lastKeptMs >= interval || !s_lastKeptMs;
    if (!due && s_moving && fix && !batt) {
      if (c.rpt_dist_m && distM(s_lastLat, s_lastLon, l.lat, l.lon) >= c.rpt_dist_m) due = true;
      if (c.rpt_head_deg && s_lastCourse >= 0 && l.speedKmh > 15) {
        float dh = fabsf(l.course - s_lastCourse);
        if (dh > 180) dh = 360 - dh;
        if (dh >= c.rpt_head_deg) due = true;
      }
    }
    if (due && now - s_lastKeptMs >= 1000) {
      keepLoc(now);
      s_lastLat = l.lat;
      s_lastLon = l.lon;
      s_lastCourse = fix ? l.course : -1;
    } else if (starting && fix && rawMoving && !batt && mqtt::connected() &&
               now - s_lastLocMs + 150 >= liveIntervalMs()) {
      sendLoc(false);  // between the normal ones; a late one is useless, so never stored
      s_lastLocMs = now;
    }
  }  // not live

  // vehicle data
  if (ign != s_prevIgn) {
    s_prevIgn = ign;
    s_lastObdMs = now - c.rpt_obd_s * 1000UL + 5000;  // first report 5 s after ignition on
    if (ign) keepLoc(now);  // "engine on" shows at once, not up to rpt_park_s later
  }
  if (ign && now - s_lastObdMs >= (uint32_t)c.rpt_obd_s * 1000UL) {
    sendObd();
    s_lastObdMs = now;
  }
  if (obd::dtcChanged()) sendDtc();

  // device telemetry (first one 60 s after boot)
  if ((!s_lastHealthMs && now > 60000) || (s_lastHealthMs && now - s_lastHealthMs >= (uint32_t)c.rpt_health_s * 1000UL)) {
    sendHealth();
    s_lastHealthMs = now;
  }
}

// Status LED inputs (drivers/led_logic.h decides the pattern, docs/STATUS_LED.md).
static ledlogic::Net ledNet(NetPhase p) {
  switch (p) {
    case NetPhase::Off:      return ledlogic::Net::Off;
    case NetPhase::PowerOn:
    case NetPhase::Sync:     return ledlogic::Net::Starting;
    case NetPhase::Sim:      return ledlogic::Net::Sim;
    case NetPhase::Register: return ledlogic::Net::Searching;
    case NetPhase::Attach:   return ledlogic::Net::Attach;
    case NetPhase::Online:   return ledlogic::Net::Online;
    case NetPhase::Recover:  return ledlogic::Net::Recover;
  }
  return ledlogic::Net::Starting;
}

static void updateLed() {
  NetInfo n;
  cell::snapshot(n);
  LocInfo l;
  gnss::snapshot(l);
  ledlogic::Inputs in;
  in.ota = ota::inProgress() || ota::phoneBusy();
  in.safeMode = sup::safeMode();
  in.immob = immob::level();
  in.net = ledNet(n.phase);
  in.netPhaseMs = millis() - n.phaseSinceMs;
  in.recoveryLevel = n.recoveryLevel;
  in.blockedHttp = n.blockedHttp;
  in.mqttConnected = mqtt::connected();
  in.mqttFailStreak = mqtt::failStreak();
  in.paired = e2ee::paired();
  in.parked = power::parked();
  const bool fresh = l.valid && l.ageMs < 120000UL;
  in.pos = fresh && l.src == LocSrc::Gnss                              ? ledlogic::Pos::Gnss
           : fresh && (l.src == LocSrc::Net || l.src == LocSrc::Lbs) ? ledlogic::Pos::Network
                                                                       : ledlogic::Pos::None;
  led::update(in);
}

static void task(void*) {
  s_hb = sup::registerTask("app", 30000);
  uint32_t tick = 0;
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    sup::beat(s_hb);
    led::tick();
    if (++tick % 10 == 0) {
      updateLed();
      reportLeds();
      if (!sup::bareMode()) {
        schedule();
        alerts::tick();  // on-device alert rules (sealed e2e/alert, only while paired)
      }
      immob::tick();     // also in safe mode: a pending request stays pending (no GNSS / OBD)
      if (sup::bareMode() && (!s_lastHealthMs || millis() - s_lastHealthMs > 300000UL)) {
        sendHealth();
        s_lastHealthMs = millis();
      }
    }
    // fixed 100 ms period (LED patterns, 1 s schedule every 10th): no drift by run time
    waitPeriod(last, pdMS_TO_TICKS(100));
  }
}

void start() { xTaskCreatePinnedToCore(task, "app", 8192, nullptr, 3, nullptr, 1); }

}  // namespace report
