// Host test for services/netloc_core (see run.sh).
#include <stdio.h>
#include <string.h>
#include <ArduinoJson.h>
#include "services/netloc_core.h"

using namespace netloc;
static int fails = 0;
#define CHECK(c)                                                  \
  do {                                                            \
    if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } \
  } while (0)

static wifiloc::Ap ap(uint8_t last, int8_t rssi) {
  wifiloc::Ap a{{0x50, 0xfa, 0x84, 0xaf, 0xc8, last}, rssi, 6};
  return a;
}

static Env env(bool cell, uint32_t cid, std::initializer_list<uint8_t> macs) {
  Env e{};
  if (cell) CHECK(cellFrom("LTE", "470-02", "0x1A2B", cid, -95, e.cell));
  for (uint8_t m : macs) e.aps[e.nAps++] = ap(m, -60 - (int8_t)e.nAps);
  return e;
}

static Parse parse(int status, const char* body, Result& r) { return parseResponse(status, body, strlen(body), r); }

int main() {
  // ---- cellFrom
  Cell c;
  CHECK(cellFrom("LTE", "470-02", "0x1A2B", 12345, -95, c) && c.valid && !strcmp(c.radio, "lte"));
  CHECK(c.mcc == 470 && c.mnc == 2 && c.lac == 0x1A2B && c.cid == 12345 && c.signal == -95);
  CHECK(cellFrom("GSM", "470-01", "1234", 77, 0, c) && !strcmp(c.radio, "gsm") && c.lac == 1234 && c.signal == 0);
  CHECK(cellFrom("WCDMA", "470-03", "0x10", 9, -300, c) && !strcmp(c.radio, "wcdma") && c.signal == 0);
  CHECK(!cellFrom("NO SERVICE", "470-02", "0x1", 1, 0, c) && !c.valid);
  CHECK(!cellFrom("LTE", "", "0x1", 1, 0, c));
  CHECK(!cellFrom("LTE", "470-02", "", 1, 0, c));
  CHECK(!cellFrom("LTE", "470-02", "0xZZ", 1, 0, c));
  CHECK(!cellFrom("LTE", "470-02", "0x1", 0, 0, c));  // cid 0 = unknown

  // ---- hasHints
  CHECK(!hasHints(env(false, 0, {})));
  CHECK(!hasHints(env(false, 0, {1})));  // one AP is not enough
  CHECK(hasHints(env(false, 0, {1, 2})));
  CHECK(hasHints(env(true, 1, {})));

  // ---- buildRequest
  char body[BODY_MAX];
  CHECK(buildRequest(env(false, 0, {}), body, sizeof body) == 0);
  Env full = env(true, 12345, {1, 2, 3});
  size_t n = buildRequest(full, body, sizeof body);
  CHECK(n > 0 && n == strlen(body));
  JsonDocument d;
  CHECK(!deserializeJson(d, body));
  CHECK(d["considerIp"] == false && d["fallbacks"]["ipf"] == false && d["fallbacks"]["lacf"] == true);
  CHECK(d["cellTowers"].size() == 1 && d["cellTowers"][0]["radioType"] == "lte");
  CHECK(d["cellTowers"][0]["mobileCountryCode"] == 470 && d["cellTowers"][0]["mobileNetworkCode"] == 2);
  CHECK(d["cellTowers"][0]["locationAreaCode"] == 0x1A2B && d["cellTowers"][0]["cellId"] == 12345);
  CHECK(d["cellTowers"][0]["signalStrength"] == -95);
  CHECK(d["wifiAccessPoints"].size() == 3 && d["wifiAccessPoints"][0]["macAddress"] == "50:fa:84:af:c8:01");
  CHECK(d["wifiAccessPoints"][1]["signalStrength"] == -61 && d["wifiAccessPoints"][1]["channel"] == 6);
  // one AP only: Wi-Fi omitted (services need >= 2), cell still sent
  CHECK(buildRequest(env(true, 1, {1}), body, sizeof body) > 0);
  d.clear();
  CHECK(!deserializeJson(d, body) && !d["wifiAccessPoints"].is<JsonArray>() && d["cellTowers"].size() == 1);
  // Wi-Fi only: no cellTowers key
  CHECK(buildRequest(env(false, 0, {1, 2}), body, sizeof body) > 0);
  d.clear();
  CHECK(!deserializeJson(d, body) && !d["cellTowers"].is<JsonArray>() && d["wifiAccessPoints"].size() == 2);
  // worst case (cell + 8 APs) fits BODY_MAX; a tiny buffer fails cleanly
  Env big = env(true, 0xFFFFFFF, {1, 2, 3, 4, 5, 6, 7, 8});
  CHECK(buildRequest(big, body, sizeof body) > 0);
  char tiny[40];
  CHECK(buildRequest(big, tiny, sizeof tiny) == 0);

  // ---- parseResponse
  Result r{};
  CHECK(parse(200, "{\"location\":{\"lat\":23.81,\"lng\":90.41},\"accuracy\":35.5}", r) == Parse::Ok);
  CHECK(r.lat > 23.80 && r.lat < 23.82 && r.lon > 90.40 && r.lon < 90.42 && r.acc > 35 && r.acc < 36);
  CHECK(parse(200, "{\"location\":{\"lat\":23,\"lng\":90},\"accuracy\":2}", r) == Parse::Ok && r.acc == ACC_MIN_M);
  CHECK(parse(404, "{\"error\":{\"code\":404,\"message\":\"Not found\"}}", r) == Parse::NotFound);
  CHECK(parse(200, "{\"error\":{\"code\":404}}", r) == Parse::NotFound);
  CHECK(parse(500, "{}", r) == Parse::Bad);
  CHECK(parse(200, "", r) == Parse::Bad);
  CHECK(parse(200, "<html>captive portal</html>", r) == Parse::Bad);
  CHECK(parse(200, "{\"location\":{\"lat\":91,\"lng\":90},\"accuracy\":10}", r) == Parse::Bad);
  CHECK(parse(200, "{\"location\":{\"lat\":0,\"lng\":0},\"accuracy\":10}", r) == Parse::Bad);
  CHECK(parse(200, "{\"location\":{\"lat\":23,\"lng\":90},\"accuracy\":0}", r) == Parse::Bad);
  CHECK(parse(200, "{\"location\":{\"lat\":23,\"lng\":90},\"accuracy\":900000}", r) == Parse::Bad);
  CHECK(parse(200, "{\"location\":{\"lat\":\"23\",\"lng\":90},\"accuracy\":10}", r) == Parse::Bad);
  CHECK(parse(200, "{\"location\":{\"lat\":23,\"lng\":90}}", r) == Parse::Bad);
  char huge[RESP_MAX + 10];
  memset(huge, ' ', sizeof huge - 1);
  huge[sizeof huge - 1] = 0;
  CHECK(parse(200, huge, r) == Parse::Bad);

  // ---- sameEnvironment
  CHECK(sameEnvironment(env(true, 1, {}), env(true, 1, {})));
  CHECK(!sameEnvironment(env(true, 1, {}), env(true, 2, {})));
  CHECK(!sameEnvironment(env(true, 1, {}), env(false, 0, {})));
  CHECK(sameEnvironment(env(true, 1, {1, 2, 3, 4}), env(true, 1, {1, 2, 9, 10})));   // half in common
  CHECK(!sameEnvironment(env(true, 1, {1, 2, 3, 4}), env(true, 1, {1, 8, 9, 10})));  // one of four
  CHECK(!sameEnvironment(env(true, 1, {1, 2}), env(true, 1, {})));                   // Wi-Fi vanished
  CHECK(sameEnvironment(env(true, 1, {1}), env(true, 1, {})));                       // 1 AP = no Wi-Fi
  CHECK(sameEnvironment(env(false, 0, {1, 2, 3}), env(false, 0, {3, 2})));

  // ---- schedule
  CHECK(backoffS(0, 300) == 300 && backoffS(1, 300) == 300 && backoffS(2, 300) == 600);
  CHECK(backoffS(3, 300) == 1200 && backoffS(5, 300) == BACKOFF_MAX_S && backoffS(255, 300) == BACKOFF_MAX_S);
  Schedule s{};
  Env here = env(true, 1, {1, 2, 3}), there = env(true, 2, {7, 8});
  CHECK(!due(s, env(false, 0, {}), 100, 300));  // nothing to ask with
  CHECK(!due(s, here, 100, 0));                 // disabled
  CHECK(due(s, here, 100, 300));                // first query: at once
  record(s, here, 100, Outcome::Answered);
  CHECK(!due(s, here, 100 + 86400, 300));       // parked: never again for the same place
  CHECK(!due(s, there, 200, 300));              // moved, but within everyS
  CHECK(due(s, there, 400, 300));
  record(s, there, 400, Outcome::NotFound);
  CHECK(!due(s, there, 400 + 3599, 300));       // unknown place: retry only hourly
  CHECK(due(s, there, 400 + BACKOFF_MAX_S, 300));
  CHECK(due(s, here, 700, 300));                // another place: normal interval
  record(s, here, 700, Outcome::Failed);
  CHECK(s.fails == 1 && due(s, here, 1000, 300));
  record(s, here, 1000, Outcome::Failed);
  CHECK(s.fails == 2 && !due(s, there, 1500, 300) && due(s, there, 1600, 300));  // backoff for any place
  record(s, here, 1600, Outcome::Answered);
  CHECK(s.fails == 0);
  // under way: a failure never waits longer than 5 min
  CHECK(backoffS(9, 60, DRIVE_BACKOFF_MAX_S) == DRIVE_BACKOFF_MAX_S && backoffS(2, 60, DRIVE_BACKOFF_MAX_S) == 120);
  Schedule f{};
  for (int i = 0; i < 6; i++) record(f, here, 1000, Outcome::Failed);
  CHECK(!due(f, here, 1300, 60) && due(f, here, 1300, 60, DRIVE_BACKOFF_MAX_S));
  // uptime wrap does not stall the schedule
  Schedule w{};
  record(w, here, 0xFFFFFF00u, Outcome::Failed);
  CHECK(due(w, there, 0x00000100u, 300));

  if (fails) { printf("%d FAILED\n", fails); return 1; }
  printf("netloc host test: all passed\n");
  return 0;
}
