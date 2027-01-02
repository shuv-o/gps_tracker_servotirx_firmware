// Pure part of the tracker-side network geolocation - see netloc_core.h.
#include "services/netloc_core.h"
#include <ArduinoJson.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace netloc {

static bool parseUint(const char* s, uint32_t& out) {
  if (!s || !*s) return false;
  char* end = nullptr;
  unsigned long v = strtoul(s, &end, 0);  // "0x1A2B" (A7672 LTE TAC) or decimal
  if (!end || *end) return false;
  out = (uint32_t)v;
  return true;
}

bool cellFrom(const char* rat, const char* mccmnc, const char* tac, uint32_t cid, int rsrp, Cell& out) {
  memset(&out, 0, sizeof out);
  if (!rat || !mccmnc || !tac || !cid) return false;
  const char* radio = strstr(rat, "LTE") ? "lte" : strstr(rat, "WCDMA") ? "wcdma" : strstr(rat, "GSM") ? "gsm" : nullptr;
  if (!radio) return false;
  unsigned mcc = 0, mnc = 0;
  if (sscanf(mccmnc, "%3u-%3u", &mcc, &mnc) != 2 || !mcc || mcc > 999 || mnc > 999) return false;
  uint32_t lac;
  if (!parseUint(tac, lac)) return false;
  strlcpy(out.radio, radio, sizeof out.radio);
  out.mcc = (uint16_t)mcc;
  out.mnc = (uint16_t)mnc;
  out.lac = lac;
  out.cid = cid;
  out.signal = (rsrp < 0 && rsrp > -200) ? (int16_t)rsrp : 0;
  out.valid = true;
  return true;
}

bool hasHints(const Env& e) { return e.cell.valid || e.nAps >= wifiloc::MIN_APS; }

static bool sameCell(const Cell& a, const Cell& b) {
  if (a.valid != b.valid) return false;
  if (!a.valid) return true;
  return a.mcc == b.mcc && a.mnc == b.mnc && a.lac == b.lac && a.cid == b.cid && !strcmp(a.radio, b.radio);
}

bool sameEnvironment(const Env& a, const Env& b) {
  if (!sameCell(a.cell, b.cell)) return false;
  bool wa = a.nAps >= wifiloc::MIN_APS, wb = b.nAps >= wifiloc::MIN_APS;
  if (wa != wb) return false;  // Wi-Fi appeared / vanished: a better (or worse) answer is possible
  if (!wa) return true;
  uint8_t common = 0;
  for (uint8_t i = 0; i < a.nAps; i++)
    for (uint8_t j = 0; j < b.nAps; j++)
      if (!memcmp(a.aps[i].mac, b.aps[j].mac, 6)) { common++; break; }
  uint8_t smaller = a.nAps < b.nAps ? a.nAps : b.nAps;
  return common * 2 >= smaller;
}

size_t buildRequest(const Env& e, char* out, size_t cap) {
  if (!out || !cap || !hasHints(e)) return 0;
  JsonDocument d;
  d["considerIp"] = false;
  JsonObject fb = d["fallbacks"].to<JsonObject>();
  fb["ipf"] = false;   // never an IP-based guess (operator gateway)
  fb["lacf"] = true;   // unknown cell: area (TAC) estimate with a large accuracy is still useful
  if (e.cell.valid) {
    JsonObject c = d["cellTowers"].to<JsonArray>().add<JsonObject>();
    c["radioType"] = e.cell.radio;
    c["mobileCountryCode"] = e.cell.mcc;
    c["mobileNetworkCode"] = e.cell.mnc;
    c["locationAreaCode"] = e.cell.lac;
    c["cellId"] = e.cell.cid;
    if (e.cell.signal) c["signalStrength"] = e.cell.signal;
  }
  if (e.nAps >= wifiloc::MIN_APS) {
    JsonArray a = d["wifiAccessPoints"].to<JsonArray>();
    char mac[18];
    for (uint8_t i = 0; i < e.nAps && i < wifiloc::MAX_APS; i++) {
      JsonObject o = a.add<JsonObject>();
      wifiloc::macStr(e.aps[i].mac, mac, sizeof mac);
      o["macAddress"] = mac;  // copied by ArduinoJson (char* -> duplicated)
      o["signalStrength"] = e.aps[i].rssi;
      if (e.aps[i].ch) o["channel"] = e.aps[i].ch;
    }
  }
  size_t need = measureJson(d);
  if (need + 1 > cap) return 0;
  return serializeJson(d, out, cap);
}

Parse parseResponse(int status, const char* body, size_t len, Result& out) {
  if (status == 404) return Parse::NotFound;
  if (status != 200 || !body || !len || len > RESP_MAX) return Parse::Bad;
  JsonDocument d;
  if (deserializeJson(d, body, len)) return Parse::Bad;
  if (d["error"].is<JsonObject>()) return Parse::NotFound;
  JsonVariant lat = d["location"]["lat"], lng = d["location"]["lng"], acc = d["accuracy"];
  if (!lat.is<double>() || !lng.is<double>() || !acc.is<double>()) return Parse::Bad;
  double la = lat.as<double>(), lo = lng.as<double>(), ac = acc.as<double>();
  if (!isfinite(la) || !isfinite(lo) || !isfinite(ac)) return Parse::Bad;
  if (la < -90 || la > 90 || lo < -180 || lo > 180 || (la == 0 && lo == 0)) return Parse::Bad;
  if (ac <= 0 || ac > ACC_MAX_M) return Parse::Bad;
  out.lat = la;
  out.lon = lo;
  out.acc = ac < ACC_MIN_M ? ACC_MIN_M : (float)ac;
  return Parse::Ok;
}

uint32_t backoffS(uint8_t fails, uint32_t everyS, uint32_t maxS) {
  if (!fails) return everyS;
  uint64_t v = everyS;
  for (uint8_t i = 1; i < fails && v < maxS; i++) v *= 2;
  return v > maxS ? maxS : (uint32_t)v;
}

bool due(const Schedule& s, const Env& now, uint32_t nowS, uint32_t everyS, uint32_t maxBackoffS) {
  if (!everyS || !hasHints(now)) return false;
  if (!s.asked) return true;
  uint32_t since = nowS - s.lastS;
  bool same = sameEnvironment(now, s.lastEnv);
  switch (s.last) {
    case Outcome::Answered: return !same && since >= everyS;
    case Outcome::NotFound: return since >= (same ? BACKOFF_MAX_S : everyS);
    case Outcome::Failed:   return since >= backoffS(s.fails, everyS, maxBackoffS);
  }
  return false;
}

void record(Schedule& s, const Env& env, uint32_t nowS, Outcome o) {
  s.asked = true;
  s.last = o;
  s.lastEnv = env;
  s.lastS = nowS;
  if (o == Outcome::Failed) { if (s.fails < 255) s.fails++; }
  else s.fails = 0;
}

}  // namespace netloc
