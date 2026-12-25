// Tracker-side network geolocation - see netloc.h for the why and the flow.
#include "services/netloc.h"
#include "services/gnss_aid.h"
#include "services/obd/obd.h"
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include "core/config.h"
#include "core/counters.h"
#include "core/log.h"
#include "fw_version.h"
#include "services/cellular.h"
#include "services/wifiloc.h"

namespace netloc {

static const char* TAG = "NETLOC";

// Cellular task only (step / queryNow run there).
static Schedule s_sched{};
// The last answer and the place it belongs to: reused while the tracker is there (or back
// there - the same garage after a short drive) without a new request.
static bool s_haveAnswer = false;
static Env s_answerEnv{};
static Result s_answer{};

// Ops status, read from other tasks (toJson / print).
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static struct {
  bool asked;
  Outcome last;
  int http;          // HTTP status of the last query (0 = no HTTP answer)
  uint32_t atS;      // uptime s of the last query
  uint32_t ms;       // its duration
} s_st{};

static uint32_t uptimeS() { return (uint32_t)(esp_timer_get_time() / 1000000LL); }  // no 49-day wrap

static const char* outcomeName(Outcome o) {
  switch (o) {
    case Outcome::Answered: return "ok";
    case Outcome::NotFound: return "not_found";
    default:                return "failed";
  }
}

// What the tracker sees now: serving cell + the last no-fix Wi-Fi scan.
static void currentEnv(Env& e) {
  memset(&e, 0, sizeof e);
  NetInfo n;
  cell::snapshot(n);
  cellFrom(n.rat, n.mccmnc, n.tac, n.cellId, n.rsrp, e.cell);
  e.nAps = wifiloc::noFixAps(e.aps, wifiloc::MAX_APS);
}

// One POST to cfg().geo_url. Uses the modem HTTP(S) stack (shared with OTA and the
// connectivity probe - all on this task, so never concurrent). SSL context 0 with the same
// settings as MQTT/OTA (TLS 1.2+, SNI). Fails closed: anything unexpected = Failed.
static Outcome post(AtChannel& at, const char* url, const char* body, size_t len, Result& out, int& http) {
  http = 0;
  at.cmd(3000, nullptr, "AT+HTTPTERM");  // a previous session may be left open
  if (at.cmd(5000, nullptr, "AT+HTTPINIT") != At::OK) return Outcome::Failed;
  struct Term {
    AtChannel& at;
    ~Term() { at.cmd(3000, nullptr, "AT+HTTPTERM"); }
  } term{at};
  if (at.cmd(3000, nullptr, "AT+HTTPPARA=\"URL\",\"%s\"", url) != At::OK) return Outcome::Failed;
  if (!strncmp(url, "https", 5)) {
    at.cmd(3000, nullptr, "AT+CSSLCFG=\"sslversion\",0,4");
    at.cmd(3000, nullptr, "AT+CSSLCFG=\"authmode\",0,0");
    at.cmd(3000, nullptr, "AT+CSSLCFG=\"enableSNI\",0,1");
    if (at.cmd(3000, nullptr, "AT+HTTPPARA=\"SSLCFG\",0") != At::OK) return Outcome::Failed;
  }
  at.cmd(3000, nullptr, "AT+HTTPPARA=\"CONTENT\",\"application/json\"");
  // BeaconDB asks clients to identify the software (not the device): no IMEI here.
  at.cmd(3000, nullptr, "AT+HTTPPARA=\"USERDATA\",\"User-Agent: Servotrix-Tracker/%s\"", FW_VERSION);
  if (at.cmdData(10000, body, len, nullptr, "AT+HTTPDATA=%u,10", (unsigned)len) != At::OK) return Outcome::Failed;
  char urc[64] = "";
  uint32_t actionMs = cell::onGsm() ? 150000 : 60000;  // DNS + TLS handshake + request
  if (at.cmdUrc(actionMs, "+HTTPACTION:", urc, sizeof urc, nullptr, "AT+HTTPACTION=1") != At::OK)
    return Outcome::Failed;
  int method = -1;
  long bodyLen = 0;
  if (sscanf(urc, "+HTTPACTION: %d,%d,%ld", &method, &http, &bodyLen) < 2 || method != 1) return Outcome::Failed;
  if (http == 404) return Outcome::NotFound;
  if (http != 200 || bodyLen <= 0 || bodyLen > (long)RESP_MAX) return Outcome::Failed;
  char resp[RESP_MAX + 1];
  size_t got = 0;
  if (at.cmdReadBlock(10000, "+HTTPREAD:", (uint8_t*)resp, RESP_MAX, &got, "AT+HTTPREAD=0,%ld", bodyLen) != At::OK)
    return Outcome::Failed;
  resp[got] = 0;
  switch (parseResponse(http, resp, got, out)) {
    case Parse::Ok:       return Outcome::Answered;
    case Parse::NotFound: return Outcome::NotFound;
    default:              return Outcome::Failed;
  }
}

static Outcome query(AtChannel& at, const Env& e, Result& out) {
  const char* url = cfg().geo_url;
  char body[BODY_MAX];
  size_t len = buildRequest(e, body, sizeof body);
  if (!url[0] || !len) return Outcome::Failed;
  uint32_t t0 = millis();
  int http = 0;
  Outcome o = post(at, url, body, len, out, http);
  uint32_t ms = millis() - t0;
  record(s_sched, e, uptimeS(), o);
  if (o == Outcome::Answered) {
    s_haveAnswer = true;
    s_answerEnv = e;
    s_answer = out;
  }
  portENTER_CRITICAL(&s_mux);
  s_st.asked = true;
  s_st.last = o;
  s_st.http = http;
  s_st.atS = uptimeS();
  s_st.ms = ms;
  portEXIT_CRITICAL(&s_mux);
  if (o == Outcome::Answered) CNT_INC(geo_ok);
  else if (o == Outcome::NotFound) CNT_INC(geo_notfound);
  else CNT_INC(geo_fail);
  // counts and accuracy only: coordinates and hints are location data (E2EE class)
  if (o == Outcome::Answered)
    LOGI(TAG, "position from network (%s, %u APs) +-%d m in %lu ms", e.cell.valid ? "cell" : "no cell", e.nAps,
         (int)out.acc, (unsigned long)ms);
  else
    LOGW(TAG, "geolocation %s (HTTP %d, %s) in %lu ms", outcomeName(o), http, at.lastError(), (unsigned long)ms);
  return o;
}

bool step(AtChannel& at, bool netOnline, uint32_t noFixSec, Result& out) {
  const Config& c = cfg();
  if (!c.geo_url[0] || !c.geo_after_s || noFixSec < (uint32_t)c.geo_after_s) return false;
  // while the car drives without satellites every minute is a new place (gnss_aid.h)
  bool spdOk;
  const float kmh = obd::speedKmh(&spdOk);
  uint32_t everyS = (uint32_t)c.geo_every_s;
  if (spdOk && kmh >= c.move_kmh && everyS > gnss::Aid::EST_DRIVE_S) everyS = gnss::Aid::EST_DRIVE_S;
  Env e;
  currentEnv(e);
  if (!hasHints(e)) return false;
  // same place as the last answer: it still stands, no request
  if (s_haveAnswer && sameEnvironment(e, s_answerEnv)) {
    out = s_answer;
    return true;
  }
  if (!netOnline || !due(s_sched, e, uptimeS(), everyS)) return false;
  return query(at, e, out) == Outcome::Answered;
}

Outcome queryNow(AtChannel& at, Result& out) {
  Env e;
  currentEnv(e);
  if (!cfg().geo_url[0] || !hasHints(e)) return Outcome::Failed;
  return query(at, e, out);
}

void toJson(JsonObject o) {
  portENTER_CRITICAL(&s_mux);
  auto st = s_st;
  portEXIT_CRITICAL(&s_mux);
  o["geo"] = cfg().geo_url[0] != 0;
  if (!st.asked) return;
  o["geo_res"] = outcomeName(st.last);
  if (st.http) o["geo_http"] = st.http;
  o["geo_age"] = uptimeS() - st.atS;
}

void print(Print& out) {
  portENTER_CRITICAL(&s_mux);
  auto st = s_st;
  portEXIT_CRITICAL(&s_mux);
  const Config& c = cfg();
  if (!c.geo_url[0]) { out.println("Network geolocation: off (geo_url empty)"); return; }
  out.printf("Network geolocation: %s after %ld s without fix, new place every >= %ld s\n", c.geo_url,
             (long)c.geo_after_s, (long)c.geo_every_s);
  if (!st.asked) { out.println("  no query yet"); return; }
  out.printf("  last query %lu s ago: %s (HTTP %d, %lu ms)\n", (unsigned long)(uptimeS() - st.atS),
             outcomeName(st.last), st.http, (unsigned long)st.ms);
}

}  // namespace netloc
