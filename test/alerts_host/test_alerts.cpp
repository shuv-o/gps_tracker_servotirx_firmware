// Host test: on-device alert engine (src/services/alerts/alert_engine.cpp), web portal
// docs/ALERTS.md §2-§4.
//
// The engine runs against an in-memory Platform (storage map that survives a simulated
// reboot = a new Engine on the same store) with a fake monotonic clock. Covers config
// validation (every field, limits, size, closed schema, simple polygons), stale rev and
// rev kept across clear, alerts get/clear, geometry (haversine, ray casting), geofence
// debounce + HDOP / source filter + baseline + persistence across reboot, every rule
// (overspeed, idle, ignition, low_voltage, dtc_new, harsh, tow), rate limits (per key,
// per hour, alert_drop), unpaired = no evaluation, factory erase, and the §4 JSON shape.
#include <ArduinoJson.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include <map>
#include <string>

#include "services/alerts/alert_engine.h"

using namespace alerts;

static int g_fail = 0, g_pass = 0;
#define CHECK(cond, what)                                                         \
  do {                                                                            \
    if (cond) { g_pass++; }                                                       \
    else { g_fail++; printf("FAIL  %s  (%s:%d)\n", what, __FILE__, __LINE__); }   \
  } while (0)

struct Fake : Platform {
  std::map<std::string, std::string> store;
  int drops = 0, writes = 0;
  bool failWrites = false;
  std::string logs;
  bool read(const char* k, std::string& out, size_t max) override {
    auto it = store.find(k);
    if (it == store.end() || it->second.size() > max) return false;
    out = it->second;
    return true;
  }
  bool write(const char* k, const void* b, size_t n) override {
    if (failWrites) return false;
    writes++;
    store[k] = std::string((const char*)b, n);
    return true;
  }
  void erase(const char* k) override { store.erase(k); }
  void dropped() override { drops++; }
  void log(int, const char* m) override {
    logs += m;
    logs += "\n";
  }
};

static bool set(Engine& e, const std::string& cfg, std::string* outp = nullptr) {
  std::string out;
  bool ok = e.command("set", cfg, out);
  if (outp) *outp = out;
  return ok;
}
static std::string err(Engine& e, const std::string& cfg) {
  std::string out;
  e.command("set", cfg, out);
  return out;
}

// Dhaka-ish reference: circle "home" r=250 m, square polygon "depot"
static const double HLAT = 23.810331, HLON = 90.412521;
static std::string fullCfg(int rev) {
  char b[1024];
  snprintf(b, sizeof b,
           "{\"v\":1,\"rev\":%d,\"geofences\":["
           "{\"id\":\"home\",\"type\":\"circle\",\"lat\":%.6f,\"lon\":%.6f,\"r\":250,\"on\":\"both\"},"
           "{\"id\":\"depot\",\"type\":\"polygon\",\"pts\":[[23.80,90.41],[23.81,90.41],[23.81,90.42],[23.80,90.42]],"
           "\"on\":\"exit\"}],"
           "\"overspeed\":{\"kmh\":80,\"min_s\":10},\"idle\":{\"min_s\":600},\"ignition\":true,"
           "\"low_voltage\":{\"v\":11.8,\"min_s\":60},\"dtc\":true,\"harsh\":true,\"tow\":true}",
           rev, HLAT, HLON);
  return b;
}

static Sample base(uint32_t mono) {
  Sample s;
  s.mono = mono;
  s.utc = 1795800000ULL + mono;
  s.paired = true;
  return s;
}
static Sample fix(uint32_t mono, double lat, double lon, float hdop = 1.0f, float kmh = 30) {
  Sample s = base(mono);
  s.posValid = s.gnss = true;
  s.lat = lat;
  s.lon = lon;
  s.fixId = (uint32_t)s.utc;
  s.hdop = hdop;
  s.gnssKmh = kmh;
  return s;
}
static int countKind(const Out& o, const char* kind) {
  int n = 0;
  for (auto& a : o) {
    JsonDocument d;
    if (!deserializeJson(d, a) && d["kind"] == kind) n++;
  }
  return n;
}

// ------------------------------------------------------------------ validation
static void testValidation() {
  Fake f;
  Engine e(f);
  e.begin();
  std::string out;
  CHECK(set(e, fullCfg(7), &out) && out == "rev 7", "spec example accepted");
  CHECK(e.command("get", "", out) && out == fullCfg(7), "get returns the stored config");

  CHECK(err(e, "") == "invalid args", "empty args");
  CHECK(err(e, "[1]") == "invalid args", "not an object");
  CHECK(err(e, "{\"v\":1,") == "invalid args", "broken json");
  CHECK(err(e, "{\"v\":2,\"rev\":9}") == "invalid v", "v must be 1");
  CHECK(err(e, "{\"rev\":9}") == "invalid v", "v missing");
  CHECK(err(e, "{\"v\":1}") == "invalid rev", "rev missing");
  CHECK(err(e, "{\"v\":1,\"rev\":-1}") == "invalid rev", "rev negative");
  CHECK(err(e, "{\"v\":1,\"rev\":9.5}") == "invalid rev", "rev not an integer");
  CHECK(err(e, "{\"v\":1,\"rev\":\"9\"}") == "invalid rev", "rev string");
  CHECK(err(e, "{\"v\":1,\"rev\":9,\"foo\":1}") == "invalid field", "unknown field refused (closed v1)");
  // overspeed
  CHECK(err(e, "{\"v\":1,\"rev\":9,\"overspeed\":{\"kmh\":9,\"min_s\":0}}") == "invalid overspeed", "kmh < 10");
  CHECK(err(e, "{\"v\":1,\"rev\":9,\"overspeed\":{\"kmh\":251,\"min_s\":0}}") == "invalid overspeed", "kmh > 250");
  CHECK(err(e, "{\"v\":1,\"rev\":9,\"overspeed\":{\"kmh\":80,\"min_s\":301}}") == "invalid overspeed", "min_s > 300");
  CHECK(err(e, "{\"v\":1,\"rev\":9,\"overspeed\":{\"kmh\":80}}") == "invalid overspeed", "min_s missing");
  CHECK(err(e, "{\"v\":1,\"rev\":9,\"overspeed\":{\"kmh\":80,\"min_s\":1.5}}") == "invalid overspeed", "min_s float");
  CHECK(err(e, "{\"v\":1,\"rev\":9,\"overspeed\":true}") == "invalid overspeed", "overspeed not an object");
  // idle
  CHECK(err(e, "{\"v\":1,\"rev\":9,\"idle\":{\"min_s\":59}}") == "invalid idle", "idle < 60");
  CHECK(err(e, "{\"v\":1,\"rev\":9,\"idle\":{\"min_s\":7201}}") == "invalid idle", "idle > 7200");
  // low voltage
  CHECK(err(e, "{\"v\":1,\"rev\":9,\"low_voltage\":{\"v\":8.9,\"min_s\":60}}") == "invalid low_voltage", "v < 9");
  CHECK(err(e, "{\"v\":1,\"rev\":9,\"low_voltage\":{\"v\":15.1,\"min_s\":60}}") == "invalid low_voltage", "v > 15");
  // flags
  CHECK(err(e, "{\"v\":1,\"rev\":9,\"ignition\":1}") == "invalid ignition", "ignition must be bool");
  CHECK(err(e, "{\"v\":1,\"rev\":9,\"dtc\":\"yes\"}") == "invalid dtc", "dtc must be bool");
  CHECK(err(e, "{\"v\":1,\"rev\":9,\"harsh\":null}") == "invalid harsh", "harsh null");
  CHECK(err(e, "{\"v\":1,\"rev\":9,\"tow\":{}}") == "invalid tow", "tow object");
  // geofences
  auto gf = [](const std::string& fences) { return "{\"v\":1,\"rev\":9,\"geofences\":[" + fences + "]}"; };
  const std::string C = "{\"id\":\"a\",\"type\":\"circle\",\"lat\":23.8,\"lon\":90.4,\"r\":100,\"on\":\"both\"}";
  CHECK(err(e, gf("{\"id\":\"a\",\"type\":\"circle\",\"lat\":23.8,\"lon\":90.4,\"r\":49,\"on\":\"both\"}")) ==
            "invalid geofences", "r < 50");
  CHECK(err(e, gf("{\"id\":\"a\",\"type\":\"circle\",\"lat\":23.8,\"lon\":90.4,\"r\":50001,\"on\":\"both\"}")) ==
            "invalid geofences", "r > 50000");
  CHECK(err(e, gf("{\"id\":\"a\",\"type\":\"circle\",\"lat\":91,\"lon\":90.4,\"r\":100,\"on\":\"both\"}")) ==
            "invalid geofences", "lat > 90");
  CHECK(err(e, gf("{\"id\":\"a\",\"type\":\"circle\",\"lat\":23,\"lon\":-181,\"r\":100,\"on\":\"both\"}")) ==
            "invalid geofences", "lon < -180");
  CHECK(err(e, gf("{\"id\":\"a\",\"type\":\"circle\",\"lat\":23.8,\"lon\":90.4,\"r\":100,\"on\":\"in\"}")) ==
            "invalid geofences", "bad on");
  CHECK(err(e, gf("{\"id\":\"a b\",\"type\":\"circle\",\"lat\":23.8,\"lon\":90.4,\"r\":100,\"on\":\"both\"}")) ==
            "invalid geofences", "id charset");
  CHECK(err(e, gf("{\"id\":\"abcdefghijklmnopq\",\"type\":\"circle\",\"lat\":23.8,\"lon\":90.4,\"r\":100,\"on\":\"both\"}")) ==
            "invalid geofences", "id > 16 chars");
  CHECK(set(e, gf("{\"id\":\"abcdefghijklmnop\",\"type\":\"circle\",\"lat\":23.8,\"lon\":90.4,\"r\":100,\"on\":\"both\"}")),
        "id of 16 chars ok");
  CHECK(err(e, "{\"v\":1,\"rev\":10,\"geofences\":[" + C + "," + C + "]}") == "invalid geofences", "duplicate ids");
  CHECK(err(e, "{\"v\":1,\"rev\":10,\"geofences\":[{\"id\":\"a\",\"type\":\"circle\",\"lat\":23.8,\"lon\":90.4,\"r\":100,"
               "\"on\":\"both\",\"pts\":[]}]}") == "invalid geofences",
        "extra key in a circle");
  CHECK(err(e, "{\"v\":1,\"rev\":10,\"geofences\":[{\"id\":\"a\",\"type\":\"square\",\"on\":\"both\"}]}") ==
            "invalid geofences", "unknown type");
  std::string many;
  for (int i = 0; i < 17; i++) {
    char b[128];
    snprintf(b, sizeof b, "%s{\"id\":\"f%d\",\"type\":\"circle\",\"lat\":23.8,\"lon\":90.4,\"r\":100,\"on\":\"both\"}",
             i ? "," : "", i);
    many += b;
  }
  CHECK(err(e, "{\"v\":1,\"rev\":10,\"geofences\":[" + many + "]}") == "invalid geofences", "17 fences");
  many = many.substr(0, many.rfind(",{"));
  CHECK(set(e, "{\"v\":1,\"rev\":10,\"geofences\":[" + many + "]}"), "16 fences ok");
  auto poly = [](const std::string& pts) {
    return "{\"v\":1,\"rev\":11,\"geofences\":[{\"id\":\"p\",\"type\":\"polygon\",\"pts\":[" + pts + "],\"on\":\"both\"}]}";
  };
  CHECK(err(e, poly("[23.80,90.41],[23.81,90.41]")) == "invalid geofences", "2 points");
  std::string p25;
  for (int i = 0; i < 25; i++) {
    char b[64];
    double a = 2 * M_PI * i / 25;
    snprintf(b, sizeof b, "%s[%.6f,%.6f]", i ? "," : "", 23.8 + 0.01 * sin(a), 90.4 + 0.01 * cos(a));
    p25 += b;
  }
  CHECK(err(e, poly(p25)) == "invalid geofences", "25 points");
  std::string p24 = p25.substr(0, p25.rfind(",["));
  CHECK(set(e, poly(p24)), "24 points ok");
  CHECK(err(e, "{\"v\":1,\"rev\":12,\"geofences\":[{\"id\":\"p\",\"type\":\"polygon\",\"pts\":["
               "[23.80,90.41],[23.81,90.42],[23.81,90.41],[23.80,90.42]],\"on\":\"both\"}]}") == "invalid geofences",
        "self-intersecting (bow tie) refused");
  CHECK(err(e, "{\"v\":1,\"rev\":12,\"geofences\":[{\"id\":\"p\",\"type\":\"polygon\",\"pts\":["
               "[23.80,90.41],[23.81,90.41],[23.82,90.41]],\"on\":\"both\"}]}") == "invalid geofences",
        "collinear (zero area) refused");
  CHECK(err(e, "{\"v\":1,\"rev\":12,\"geofences\":[{\"id\":\"p\",\"type\":\"polygon\",\"pts\":["
               "[23.80,90.41],[23.81,90.41],[23.81,90.41],[23.80,90.42]],\"on\":\"both\"}]}") == "invalid geofences",
        "repeated vertex refused");
  CHECK(err(e, "{\"v\":1,\"rev\":12,\"geofences\":[{\"id\":\"p\",\"type\":\"polygon\",\"pts\":["
               "[10,-179],[11,-179],[11,179]],\"on\":\"both\"}]}") == "invalid geofences",
        "antimeridian-spanning polygon refused");
  CHECK(err(e, "{\"v\":1,\"rev\":12,\"geofences\":[{\"id\":\"p\",\"type\":\"polygon\",\"pts\":["
               "[23.80,90.41],[23.81],[23.80,90.42]],\"on\":\"both\"}]}") == "invalid geofences",
        "malformed point refused");

  // size limit: 4096 accepted, 4097 refused
  std::string pad = "{\"v\":1,\"rev\":20,\"geofences\":[";
  std::string body;
  for (int i = 0; i < 16; i++) {
    char b[160];
    snprintf(b, sizeof b, "%s{\"id\":\"f%02d\",\"type\":\"polygon\",\"pts\":[", i ? "," : "", i);
    body += b;
    for (int k = 0; k < 4; k++) {
      double lat = 23.8 + i * 0.01 + (k == 1 || k == 2 ? 0.005 : 0), lon = 90.4 + (k >= 2 ? 0.005 : 0);
      snprintf(b, sizeof b, "%s[%.6f,%.6f]", k ? "," : "", lat, lon);
      body += b;
    }
    body += "],\"on\":\"both\"}";
  }
  std::string cfg4096 = pad + body + "]}";
  // grow with spaces (valid JSON) up to exactly 4096 / 4097
  std::string ok4096 = cfg4096, bad4097;
  ok4096.insert(1, 4096 - cfg4096.size(), ' ');
  bad4097 = ok4096;
  bad4097.insert(1, " ");
  CHECK(ok4096.size() == 4096 && set(e, ok4096), "4096-byte config accepted");
  bad4097.replace(bad4097.find("\"rev\":20"), 8, "\"rev\":21");
  CHECK(bad4097.size() == 4097 && err(e, bad4097) == "invalid size", "4097-byte config refused");

  // nothing changes on a refused config
  CHECK(e.command("get", "", out) && out == ok4096, "refused set leaves the stored config");
  // storage failure: nothing changes either
  f.failWrites = true;
  CHECK(err(e, fullCfg(30)) == "storage error" && e.rev() == 20, "storage failure: config and rev unchanged");
  f.failWrites = false;
}

static void testRev() {
  Fake f;
  Engine e(f);
  e.begin();
  std::string out;
  CHECK(err(e, "{\"v\":1,\"rev\":0}") == "stale rev", "rev 0 is never newer");
  CHECK(set(e, fullCfg(7)), "rev 7");
  CHECK(err(e, fullCfg(7)) == "stale rev", "same rev refused (replay)");
  CHECK(err(e, fullCfg(6)) == "stale rev", "older rev refused");
  CHECK(e.command("clear", "", out) && out == "cleared", "clear");
  CHECK(e.command("get", "", out) && out == "{}", "get after clear -> {}");
  CHECK(err(e, fullCfg(7)) == "stale rev", "old config cannot be replayed after clear");
  Engine e2(f);
  e2.begin();
  CHECK(e2.rev() == 7 && !e2.hasConfig(), "rev survives reboot after clear");
  CHECK(err(e2, fullCfg(7)) == "stale rev" && set(e2, fullCfg(8)), "rev 8 after reboot");
  // power loss between config and rev write: rev repaired from the stored config
  f.store.erase("rev");
  Engine e3(f);
  e3.begin();
  CHECK(e3.rev() == 8 && err(e3, fullCfg(8)) == "stale rev", "rev repaired from stored config");
  // corrupted stored config is dropped, rev kept
  f.store["cfg"] = "{\"v\":1,\"rev\":8,\"overspeed\":5}";
  Engine e4(f);
  e4.begin();
  CHECK(!e4.hasConfig() && e4.rev() == 8 && !f.store.count("cfg"), "invalid stored config removed");
  // unknown sub command
  CHECK(!e4.command("list", "", out), "unknown sub command");
  // factory erase: everything gone (new owner starts at any rev)
  e4.eraseAll();
  CHECK(e4.rev() == 0 && f.store.empty(), "eraseAll removes config, rev, state");
}

// ------------------------------------------------------------------ geometry
static void testGeometry() {
  double d = haversineM(HLAT, HLON, HLAT + 0.001, HLON);
  CHECK(fabs(d - 111.2) < 0.5, "haversine 0.001 deg lat ~ 111 m");
  CHECK(fabs(haversineM(0, 0, 0, 1) - 111195) < 10, "haversine 1 deg at equator");
  int32_t sq[4][2] = {{23800000, 90410000}, {23810000, 90410000}, {23810000, 90420000}, {23800000, 90420000}};
  CHECK(pointInPolygon(23.805, 90.415, sq, 4), "inside square");
  CHECK(!pointInPolygon(23.815, 90.415, sq, 4) && !pointInPolygon(23.805, 90.405, sq, 4), "outside square");
  int32_t concave[6][2] = {{0, 0}, {0, 3000000}, {3000000, 3000000}, {3000000, 2000000}, {1000000, 2000000},
                           {1000000, 0}};  // L shape
  CHECK(pointInPolygon(0.5, 0.5, concave, 6) && pointInPolygon(2.5, 2.5, concave, 6) &&
            !pointInPolygon(2.0, 1.0, concave, 6),
        "concave (L) polygon");
  CHECK(simplePolygon(concave, 6), "L is simple");
  int32_t bow[4][2] = {{0, 0}, {1000000, 1000000}, {1000000, 0}, {0, 1000000}};
  CHECK(!simplePolygon(bow, 4), "bow tie not simple");
  int32_t spike[4][2] = {{0, 0}, {0, 2000000}, {0, 1000000}, {1000000, 0}};
  CHECK(!simplePolygon(spike, 4), "fold-back spike not simple");
}

// ------------------------------------------------------------------ geofences
static void testGeofences() {
  Fake f;
  Engine e(f);
  e.begin();
  set(e, fullCfg(1));
  Out o;
  const double inLat = HLAT, inLon = HLON, outLat = HLAT + 0.01, outLon = HLON;  // 1.1 km north
  uint32_t t = 100;
  // baseline: first side learned silently (two fixes)
  e.step(fix(t++, outLat, outLon), o);
  e.step(fix(t++, outLat, outLon), o);
  CHECK(o.empty(), "baseline outside: no alert");
  // one fix inside is not enough
  e.step(fix(t++, inLat, inLon), o);
  CHECK(o.empty(), "single fix inside: debounced");
  e.step(fix(t++, outLat, outLon), o);
  e.step(fix(t++, inLat, inLon), o);
  CHECK(o.empty(), "alternating sides: still debounced");
  // same fix id twice is one position
  e.step(fix(t++, outLat, outLon), o);
  Sample same = fix(t, inLat, inLon);
  e.step(same, o);
  same.mono++;
  e.step(same, o);
  CHECK(o.empty(), "a repeated fix id is not a second position");
  // bad hdop / not gnss ignored
  e.step(fix(t + 10, inLat, inLon, 5.1f), o);
  Sample lbs = fix(t + 11, inLat, inLon);
  lbs.gnss = false;
  e.step(lbs, o);
  Sample nohdop = fix(t + 12, inLat, inLon, 0.0f);
  e.step(nohdop, o);
  CHECK(o.empty(), "hdop > 5, non-gnss and unknown hdop positions ignored");
  t += 20;
  e.step(fix(t++, inLat, inLon, 5.0f), o);
  CHECK(countKind(o, "geofence_enter") == 1 && o.size() == 1, "2nd consecutive fix inside -> geofence_enter");
  JsonDocument d;
  deserializeJson(d, o[0]);
  CHECK(d["gf"] == "home" && fabs(d["lat"].as<double>() - inLat) < 1e-6 && d["spd"].as<float>() == 30.0f &&
            d["d"].is<JsonObject>() && d["ts"].as<uint64_t>() == 1795800000ULL + t - 1,
        "alert JSON: ts, kind, gf, lat, lon, spd, d");
  // depot polygon contains home? (23.80-23.81, 90.41-90.42) yes -> depot is on "exit" only, baseline was outside
  // so entering depot gives no alert (on=exit)
  o.clear();
  // reboot while inside: no false enter
  Engine e2(f);
  e2.begin();
  e2.step(fix(t++, inLat, inLon), o);
  e2.step(fix(t++, inLat, inLon), o);
  e2.step(fix(t++, inLat, inLon), o);
  CHECK(o.empty(), "reboot inside a fence: no false enter");
  // leave home (on both) -> exit
  e2.step(fix(t++, outLat, outLon), o);
  e2.step(fix(t++, outLat, outLon), o);
  CHECK(countKind(o, "geofence_exit") == 1, "exit home");
  // polygon "depot" (on exit only): entering is silent, leaving alerts
  o.clear();
  e2.step(fix(t++, 23.805, 90.415), o);
  e2.step(fix(t++, 23.805, 90.415), o);
  CHECK(o.empty(), "depot enter: not configured (on=exit)");
  e2.step(fix(t++, outLat, outLon), o);
  e2.step(fix(t++, outLat, outLon), o);
  JsonDocument dx;
  CHECK(o.size() == 1 && !deserializeJson(dx, o[0]) && dx["kind"] == "geofence_exit" && dx["gf"] == "depot",
        "depot exit (polygon)");
  // a new config resets the fence state (baseline again)
  o.clear();
  set(e2, fullCfg(2));
  e2.step(fix(t++, inLat, inLon), o);
  e2.step(fix(t++, inLat, inLon), o);
  CHECK(o.empty(), "new config: first side is a baseline");
  // writes happen only on transitions
  int w = f.writes;
  for (int i = 0; i < 20; i++) e2.step(fix(t++, inLat, inLon), o);
  CHECK(f.writes == w, "no NVS write while the side does not change");
}

// ------------------------------------------------------------------ rules
static void testRules() {
  Fake f;
  Engine e(f);
  e.begin();
  set(e, fullCfg(1));
  Out o;
  uint32_t t = 1000;
  auto veh = [&](uint32_t mono, bool ign, float obdKmh, float volt = 14.0f, bool ignKnown = true) {
    Sample s = base(mono);
    s.ignKnown = ignKnown;
    s.ign = ign;
    s.obdKmhValid = ign;
    s.obdKmh = obdKmh;
    s.voltValid = ign;
    s.volt = volt;
    return s;
  };
  // ignition: first observation is the baseline, then edges
  e.step(veh(t++, false, 0), o);
  CHECK(o.empty(), "ignition baseline");
  e.step(veh(t++, true, 0), o);
  CHECK(countKind(o, "ignition_on") == 1, "ignition_on");
  e.step(veh(t++, true, 0, 14, false), o);  // unknown in between keeps the previous state
  e.step(veh(t++, true, 0), o);
  CHECK(o.size() == 1, "unknown ignition does not create edges");
  o.clear();

  // overspeed: > 80 for 10 s, peak reported, once per episode
  uint32_t s0 = t;
  for (int i = 0; i < 10; i++) e.step(veh(t++, true, 85 + i), o);
  CHECK(o.empty(), "overspeed: 9 s above is not enough");
  e.step(veh(t++, true, 120), o);
  CHECK(countKind(o, "overspeed") == 1, "overspeed after 10 s");
  JsonDocument d;
  deserializeJson(d, o[0]);
  CHECK(d["d"]["kmh"].as<float>() == 120.0f && d["d"]["limit"].as<float>() == 80.0f && d["spd"].as<float>() == 120.0f,
        "overspeed d.kmh = peak, d.limit");
  for (int i = 0; i < 30; i++) e.step(veh(t++, true, 100), o);
  CHECK(o.size() == 1, "one alert per episode");
  e.step(veh(t++, true, 80), o);  // re-arm
  for (int i = 0; i < 12; i++) e.step(veh(t++, true, 100), o);
  CHECK(o.size() == 1 && f.drops == 1, "second episode within 5 min: rate limited (alert_drop)");
  (void)s0;
  o.clear();

  // idle: ignition on, speed < 3 for 600 s
  for (int i = 0; i < 600; i++) e.step(veh(t++, true, 1), o);
  CHECK(o.empty(), "idle: 599 s");
  e.step(veh(t++, true, 1), o);
  CHECK(countKind(o, "idle") == 1, "idle after 600 s");
  deserializeJson(d, o[0]);
  CHECK(d["d"]["s"].as<int>() == 600, "idle d.s");
  o.clear();

  // low voltage: < 11.8 for 60 s, d.v = lowest
  for (int i = 0; i < 60; i++) e.step(veh(t++, true, 40, i == 30 ? 11.0f : 11.5f), o);
  e.step(veh(t++, true, 40, 11.6f), o);
  CHECK(countKind(o, "low_voltage") == 1, "low_voltage after 60 s");
  deserializeJson(d, o[0]);
  CHECK(fabs(d["d"]["v"].as<float>() - 11.0f) < 0.01 && fabs(d["d"]["limit"].as<float>() - 11.8f) < 0.01,
        "low_voltage d.v = lowest, d.limit");
  o.clear();
  // voltage not available (no OBD) -> not evaluated
  Sample nv = veh(t++, true, 40, 10.0f);
  nv.voltValid = false;
  for (int i = 0; i < 100; i++) { nv.mono = t++; e.step(nv, o); }
  CHECK(countKind(o, "low_voltage") == 0, "no voltage -> no low_voltage");
  o.clear();

  // tow: ignition off, GNSS speed > 10 for >= 60 s
  e.step(veh(t++, false, 0), o);  // ignition_off
  CHECK(countKind(o, "ignition_off") == 1, "ignition_off");
  o.clear();
  auto towS = [&](uint32_t mono, float kmh) {
    Sample s = fix(mono, HLAT + 0.05, HLON, 1.0f, kmh);
    s.ignKnown = true;
    s.ign = false;
    return s;
  };
  for (int i = 0; i < 60; i++) e.step(towS(t++, 25), o);
  CHECK(countKind(o, "tow") == 0, "tow: 59 s");
  e.step(towS(t++, 25), o);
  CHECK(countKind(o, "tow") == 1, "tow after 60 s");
  o.clear();
  // ignition unknown (no OBD) -> no tow
  Engine e2(f);
  e2.begin();
  for (int i = 0; i < 100; i++) {
    Sample s = fix(t++, HLAT + 0.05, HLON, 1.0f, 25);
    e2.step(s, o);
  }
  CHECK(countKind(o, "tow") == 0, "unknown ignition: no tow");

  // harsh
  o.clear();
  Sample s = base(t++);
  e.onHarsh(true, 13.2f, 41, s, o);
  e.onHarsh(false, -15.0f, 30, s, o);
  CHECK(countKind(o, "harsh_accel") == 1 && countKind(o, "harsh_brake") == 1, "harsh accel + brake");
  deserializeJson(d, o[0]);
  CHECK(fabs(d["d"]["kmh_s"].as<float>() - 13.2f) < 0.01 && d["d"]["kmh"].as<float>() == 41.0f, "harsh d");

  // dtc_new: first read baseline, then only new stored codes
  o.clear();
  char c1[2][DTC_LEN] = {"P0301", "P0420"};
  e.onDtcRead(c1, 2, base(t++), o);
  CHECK(o.empty(), "dtc baseline");
  char c2[3][DTC_LEN] = {"P0301", "P0420", "P0171"};
  e.onDtcRead(c2, 3, base(t++), o);
  CHECK(countKind(o, "dtc_new") == 1, "new DTC");
  deserializeJson(d, o[0]);
  CHECK(d["d"]["codes"].size() == 1 && d["d"]["codes"][0] == "P0171", "dtc d.codes = only the new ones");
  o.clear();
  e.onDtcRead(c2, 3, base(t++), o);
  CHECK(o.empty(), "same codes: nothing");
  // baseline survives reboot
  Engine e3(f);
  e3.begin();
  e3.onDtcRead(c2, 3, base(t++), o);
  CHECK(o.empty(), "dtc baseline persisted across reboot");
  char bad[1][DTC_LEN] = {"X\"}{"};
  e3.onDtcRead(bad, 1, base(t++), o);
  CHECK(o.empty(), "malformed codes ignored");

  // rule off -> nothing
  Fake f2;
  Engine off(f2);
  off.begin();
  set(off, "{\"v\":1,\"rev\":1}");
  o.clear();
  off.step(veh(1, false, 0), o);
  off.step(veh(2, true, 200, 9.5f), o);
  for (int i = 3; i < 400; i++) off.step(veh(i, true, 200, 9.5f), o);
  off.onHarsh(true, 20, 50, base(400), o);
  CHECK(o.empty(), "absent rules: no alerts");
}

static std::string cmd(Engine& e, const char* sub, bool* okp = nullptr);
static void testRateAndPairing() {
  Fake f;
  Engine e(f);
  e.begin();
  set(e, "{\"v\":1,\"rev\":1,\"harsh\":true,\"ignition\":true}");
  Out o;
  // per (kind, gf) 5 min
  e.onHarsh(true, 13, 40, base(10), o);
  e.onHarsh(true, 13, 40, base(309), o);
  CHECK(o.size() == 1 && f.drops == 1, "same kind within 5 min dropped");
  e.onHarsh(false, -15, 40, base(309), o);
  CHECK(o.size() == 2, "other kind not limited");
  e.onHarsh(true, 13, 40, base(310), o);
  CHECK(o.size() == 3, "after 5 min allowed");
  // 30 per hour: ignition edges every 5 min alternate kinds -> allowed by key; harsh too
  Fake g;
  Engine h(g);
  h.begin();
  set(h, "{\"v\":1,\"rev\":1,\"harsh\":true,\"ignition\":true,\"geofences\":["
         "{\"id\":\"a\",\"type\":\"circle\",\"lat\":1,\"lon\":1,\"r\":100,\"on\":\"both\"}]}");
  o.clear();
  uint32_t t = 1;
  Sample s = base(t);
  s.ignKnown = true;
  s.ign = false;
  h.step(s, o);
  int raised = 0;
  for (int i = 0; i < 40; i++) {  // 40 events in 53 min, 4 kinds rotating (each every 320 s)
    t += 80;
    Out x;
    if (i % 4 < 2) {
      Sample q = base(t);
      q.ignKnown = true;
      q.ign = (i % 2 == 0);
      h.step(q, x);
    } else {
      h.onHarsh(i % 2 == 0, 13, 40, base(t), x);
    }
    raised += (int)x.size();
  }
  CHECK(raised == 30 && g.drops == 10, "at most 30 alerts per hour, the rest counted as alert_drop");
  {  // the flood must not swallow the alerts about the theft (1.8.6)
    set(h, "{\"v\":1,\"rev\":2,\"harsh\":true,\"power\":true,\"guard\":{\"move_m\":100,\"live_min\":5,\"auto_min\":0}}");
    for (int round = 0; round < 2; round++) {  // armed again at once: told again
      Sample q = base(t + 1 + round * 20);
      q.ignKnown = true;
      q.ign = false;
      Out y;
      h.step(q, y);
      bool ok = false;
      cmd(h, "guard on", &ok);
      q.mono++;
      h.step(q, y);
      q.ign = true;
      q.mono++;
      h.step(q, y);
      CHECK(ok && y.size() == 1 && y[0].find("guard_ignition") != std::string::npos, "guard alert during a flood");
      cmd(h, "guard off", &ok);
    }
    Out y;
    for (int i = 0; i < 12; i++) {
      Sample q = base(t + 50 + i);
      q.vpowKnown = true;
      q.vpow = false;
      h.step(q, y);
    }
    CHECK(y.size() == 1 && y[0].find("power_cut") != std::string::npos, "power cut during a flood");
  }
  Out x;
  t += 3600;
  h.onHarsh(true, 13, 40, base(t), x);
  CHECK(x.size() == 1, "allowed again after the hour");

  // unpaired: nothing evaluated, episodes reset
  Fake u;
  Engine ue(u);
  ue.begin();
  set(ue, fullCfg(1));
  o.clear();
  for (int i = 0; i < 100; i++) {
    Sample q = base(i);
    q.paired = false;
    q.ignKnown = true;
    q.ign = true;
    q.obdKmhValid = true;
    q.obdKmh = 150;
    ue.step(q, o);
    ue.onHarsh(true, 20, 50, q, o);
  }
  CHECK(o.empty(), "unpaired: no alerts");
  // no config: nothing
  Fake n;
  Engine ne(n);
  ne.begin();
  Sample q = base(1);
  q.ignKnown = true;
  q.ign = true;
  ne.step(q, o);
  q.ign = false;
  q.mono = 2;
  ne.step(q, o);
  CHECK(o.empty(), "no config: no alerts");
  // logs never contain fence ids / coordinates
  CHECK(f.logs.find("home") == std::string::npos && u.logs.find("23.81") == std::string::npos,
        "logs carry no fence names or coordinates");
}

// ------------------------------------------------------------------ parked guard (§3.1)
static std::string guardCfg(int rev, int autoMin = 0, int moveM = 150, int liveMin = 10) {
  char b[160];
  snprintf(b, sizeof b, "{\"v\":1,\"rev\":%d,\"guard\":{\"auto_min\":%d,\"move_m\":%d,\"live_min\":%d}}", rev,
           autoMin, moveM, liveMin);
  return b;
}
static std::string cmd(Engine& e, const char* sub, bool* okp) {
  std::string out;
  bool ok = e.command(sub, "", out);
  if (okp) *okp = ok;
  return out;
}
static bool statusHas(Engine& e, const char* key, const char* val) {
  JsonDocument d;
  if (deserializeJson(d, cmd(e, "guard status"))) return false;
  JsonVariantConst v = d[key];
  if (!strcmp(val, "true") || !strcmp(val, "false")) return v.is<bool>() && v.as<bool>() == !strcmp(val, "true");
  return false;
}
// vehicle sample: OBD ignition + optional GNSS fix (speed from GNSS)
static Sample car(uint32_t mono, bool ign, bool withFix = false, double lat = HLAT, double lon = HLON,
                  float kmh = 0, float hdop = 1.0f) {
  Sample s = withFix ? fix(mono, lat, lon, hdop, kmh) : base(mono);
  s.ignKnown = true;
  s.ign = ign;
  return s;
}
static const double M_PER_DEG_LAT = 111195.0;  // haversine metres per degree of latitude

static void testGuard() {
  // --- validation
  {
    Fake f;
    Engine e(f);
    e.begin();
    CHECK(set(e, guardCfg(1)), "guard rule accepted");
    CHECK(err(e, "{\"v\":1,\"rev\":2,\"guard\":true}") == "invalid guard", "guard must be an object");
    CHECK(err(e, guardCfg(2, 1441)) == "invalid guard", "auto_min > 1440");
    CHECK(err(e, guardCfg(2, 0, 49)) == "invalid guard", "move_m < 50");
    CHECK(err(e, guardCfg(2, 0, 5001)) == "invalid guard", "move_m > 5000");
    CHECK(err(e, guardCfg(2, 0, 150, 61)) == "invalid guard", "live_min > 60");
    CHECK(err(e, "{\"v\":1,\"rev\":2,\"guard\":{\"auto_min\":0,\"move_m\":150}}") == "invalid guard",
          "guard fields required");
    CHECK(err(e, "{\"v\":1,\"rev\":2,\"guard\":{\"auto_min\":0,\"move_m\":150,\"live_min\":1,\"x\":1}}") ==
              "invalid guard",
          "guard closed schema");
    CHECK(e.summary().find("guard") != std::string::npos, "summary names the guard rule");
  }
  // --- no rule: cannot arm
  {
    Fake f;
    Engine e(f);
    e.begin();
    bool ok = true;
    CHECK(cmd(e, "guard on", &ok) == "no guard rule" && !ok, "guard on without config");
    set(e, fullCfg(1));
    CHECK(cmd(e, "guard on", &ok) == "no guard rule" && !ok, "guard on without guard rule");
    CHECK(cmd(e, "guard sideways", &ok).find("usage") == 0 && !ok, "unknown guard word");
    CHECK(statusHas(e, "armed", "false"), "status when never armed");
  }
  // --- manual arm, anchor, move trigger, live request
  {
    Fake f;
    Engine e(f);
    e.begin();
    set(e, guardCfg(1, 0, 150, 10));
    Out o;
    uint32_t t = 100;
    e.step(car(t++, false), o);
    CHECK(cmd(e, "guard on") == "armed" && e.guardArmed(), "manual arm");
    CHECK(statusHas(e, "armed", "true") && statusHas(e, "auto", "false") && statusHas(e, "anchor", "false"),
          "status after arming");
    CHECK(f.logs.find("armed") == std::string::npos, "arming is never logged");
    e.step(car(t++, false, true, HLAT, HLON, 0, 9.0f), o);  // bad HDOP: no anchor
    CHECK(statusHas(e, "anchor", "false"), "bad fix is not the parked position");
    e.step(car(t++, false, true), o);
    CHECK(statusHas(e, "anchor", "true"), "first usable fix = parked position");
    e.step(car(t++, false, true, HLAT + 100 / M_PER_DEG_LAT, HLON), o);  // 100 m: inside
    e.step(car(t++, false, true, HLAT + 100 / M_PER_DEG_LAT, HLON), o);
    CHECK(o.empty(), "moving less than move_m is fine (GNSS drift)");
    e.step(car(t++, false, true, HLAT + 300 / M_PER_DEG_LAT, HLON), o);
    CHECK(o.empty(), "one fix away is not enough (debounce)");
    e.step(car(t++, false, true, HLAT + 300 / M_PER_DEG_LAT, HLON), o);
    CHECK(countKind(o, "guard_move") == 1, "guard_move after 2 fixes away");
    {
      JsonDocument d;
      deserializeJson(d, o.back());
      double m = d["d"]["m"].as<double>();
      CHECK(m > 290 && m < 310, "guard_move d.m = distance");
      CHECK(d["lat"].is<double>(), "guard alert carries the position");
    }
    CHECK(e.takeLiveRequest() == 600 && e.takeLiveRequest() == 0, "live request once, live_min minutes");
    o.clear();
    for (int i = 0; i < 5; i++) e.step(car(t++, false, true, HLAT + 600 / M_PER_DEG_LAT, HLON), o);
    CHECK(o.empty(), "guard_move once per armed period");
    JsonDocument d;
    deserializeJson(d, cmd(e, "guard status"));
    CHECK(d["trig"].size() == 1 && d["trig"][0] == "move", "status lists the trigger");
  }
  // --- ignition trigger: not when armed with the engine running; once per period
  {
    Fake f;
    Engine e(f);
    e.begin();
    set(e, guardCfg(1, 0, 150, 0));
    Out o;
    uint32_t t = 100;
    e.step(car(t++, true), o);
    cmd(e, "guard on");
    e.step(car(t++, true), o);
    CHECK(o.empty(), "armed with the ignition on: no alert");
    e.step(car(t++, false), o);
    e.step(car(t++, true), o);
    CHECK(countKind(o, "guard_ignition") == 1, "guard_ignition on the next start");
    CHECK(e.takeLiveRequest() == 0, "live_min 0: no live request");
    e.step(car(t++, false), o);
    e.step(car(t++, true), o);
    CHECK(o.size() == 1, "guard_ignition once per armed period");
    // disarm + re-arm starts a new period
    CHECK(cmd(e, "guard off") == "disarmed" && !e.guardArmed(), "disarm");
    t += KEY_GAP_S;  // past the per-kind rate limit (§3)
    e.step(car(t++, false), o);
    cmd(e, "guard on");
    e.step(car(t++, true), o);
    CHECK(countKind(o, "guard_ignition") == 2, "new armed period triggers again");
  }
  // --- persistence: a reboot (unplug) does not disarm; ignition on after reboot counts
  {
    Fake f;
    {
      Engine e(f);
      e.begin();
      set(e, guardCfg(1));
      Out o;
      e.step(car(100, false, true), o);
      cmd(e, "guard on");
      e.step(car(101, false, true), o);  // anchor
    }
    Engine e2(f);
    e2.begin();
    CHECK(e2.guardArmed() && statusHas(e2, "anchor", "true"), "armed state + position survive a reboot");
    Out o;
    e2.step(car(5, true), o);
    CHECK(countKind(o, "guard_ignition") == 1, "ignition on right after reboot counts");
    // trigger bits persist too
    Engine e3(f);
    e3.begin();
    Out o3;
    e3.step(car(5, true), o3);
    CHECK(o3.empty(), "a trigger raised before the reboot is not repeated");
  }
  // --- auto-arm: standing auto_min minutes; guard off blocks until driven
  {
    Fake f;
    Engine e(f);
    e.begin();
    set(e, guardCfg(1, 1));
    Out o;
    uint32_t t = 1000;
    for (int i = 0; i < 60; i++) e.step(car(t++, false, true), o);  // 59 s standing
    CHECK(!e.guardArmed(), "not armed before auto_min");
    e.step(car(t++, false, true), o);
    CHECK(e.guardArmed() && statusHas(e, "auto", "true"), "auto-armed after auto_min standing");
    CHECK(cmd(e, "guard off") == "disarmed", "owner disarms while parked");
    for (int i = 0; i < 200; i++) e.step(car(t++, false, true), o);
    CHECK(!e.guardArmed(), "stays disarmed while still parked");
    e.step(car(t++, true, true, HLAT, HLON, 0), o);  // driven: ignition on
    for (int i = 0; i < 61; i++) e.step(car(t++, false, true), o);
    CHECK(e.guardArmed(), "auto-arms again after the next drive");
    CHECK(o.empty(), "no alert while the owner drives disarmed");
    // standing is interrupted by movement
    cmd(e, "guard off");
    e.step(car(t++, true), o);
    for (int i = 0; i < 30; i++) e.step(car(t++, false, true), o);
    e.step(car(t++, false, true, HLAT, HLON, 20), o);  // rolling, ignition off
    for (int i = 0; i < 40; i++) e.step(car(t++, false, true), o);
    CHECK(!e.guardArmed(), "a break restarts the standing time");
    // no speed source at all: never auto-arms
    Fake f2;
    Engine e2(f2);
    e2.begin();
    set(e2, guardCfg(1, 1));
    Out o2;
    for (uint32_t i = 0; i < 200; i++) e2.step(base(i), o2);
    CHECK(!e2.guardArmed(), "without OBD or GNSS speed no auto-arming");
  }
  // --- rules without guard, clear, factory erase, unpaired
  {
    Fake f;
    Engine e(f);
    e.begin();
    set(e, guardCfg(1));
    cmd(e, "guard on");
    set(e, guardCfg(2, 5));
    CHECK(e.guardArmed(), "new config with a guard rule keeps the armed state");
    set(e, fullCfg(3));
    CHECK(!e.guardArmed() && !f.store.count("gd"), "config without guard disarms");
    set(e, guardCfg(4));
    cmd(e, "guard on");
    cmd(e, "clear");
    CHECK(!e.guardArmed(), "alerts clear disarms");
    set(e, guardCfg(5));
    cmd(e, "guard on");
    e.eraseAll();
    CHECK(!e.guardArmed() && !f.store.count("gd"), "factory erase disarms");
    set(e, guardCfg(1));
    cmd(e, "guard on");
    Out o;
    Sample s = car(10, false);
    e.step(s, o);
    s = car(11, true);
    s.paired = false;
    e.step(s, o);
    CHECK(o.empty(), "unpaired: nothing evaluated");
  }
}

// ------------------------------------------------------------------ power (§3.2)
static std::string powerCfg(int rev, bool power = true, bool guard = false) {
  char b[200];
  snprintf(b, sizeof b, "{\"v\":1,\"rev\":%d%s%s}", rev, power ? ",\"power\":true" : "",
           guard ? ",\"guard\":{\"auto_min\":0,\"move_m\":150,\"live_min\":5}" : "");
  return b;
}
// sample with a known vehicle supply (and a position, so the alert carries it)
static Sample sup(uint32_t mono, bool present, bool known = true) {
  Sample s = fix(mono, HLAT, HLON, 1.0f, 0);
  s.vpowKnown = known;
  s.vpow = present;
  return s;
}

static void testPower() {
  // --- validation
  {
    Fake f;
    Engine e(f);
    e.begin();
    CHECK(set(e, powerCfg(1)), "power rule accepted");
    CHECK(err(e, "{\"v\":1,\"rev\":2,\"power\":1}") == "invalid power", "power must be a boolean");
    CHECK(e.summary().find("power") != std::string::npos, "summary names the power rule");
  }
  // --- cut after the hold time, once per outage; restored with the duration
  {
    Fake f;
    Engine e(f);
    e.begin();
    set(e, powerCfg(1));
    Out o;
    uint32_t t = 100;
    for (int i = 0; i < 5; i++) e.step(sup(t++, true, false), o);  // supply unknown (chip not probed)
    for (int i = 0; i < 5; i++) e.step(sup(t++, true), o);
    CHECK(o.empty(), "supply present: nothing");
    for (uint32_t i = 0; i < POWER_HOLD_S; i++) e.step(sup(t++, false), o);
    CHECK(o.empty(), "not before the hold time (plug wiggle, cranking dip)");
    e.step(sup(t++, false), o);
    CHECK(countKind(o, "power_cut") == 1, "power_cut after 10 s without supply");
    {
      JsonDocument d;
      deserializeJson(d, o.back());
      CHECK(d["lat"].is<double>(), "power_cut carries the position");
    }
    CHECK(f.store.count("pw") == 1, "cut stored (survives a reboot on battery)");
    o.clear();
    for (int i = 0; i < 400; i++) e.step(sup(t++, false), o);
    CHECK(o.empty(), "power_cut once per outage");
    for (uint32_t i = 0; i < POWER_HOLD_S; i++) e.step(sup(t++, true), o);
    CHECK(o.empty(), "restored needs the hold time too");
    e.step(sup(t++, true), o);
    CHECK(countKind(o, "power_restored") == 1 && !f.store.count("pw"), "power_restored, state cleared");
    {
      JsonDocument d;
      deserializeJson(d, o.back());
      uint32_t secs = d["d"]["s"].as<uint32_t>();
      CHECK(secs == 411, "power_restored d.s = real outage (first sample without -> first with supply)");
    }
    // short outage below the hold time: nothing at all
    o.clear();
    t += KEY_GAP_S;
    for (int i = 0; i < 5; i++) e.step(sup(t++, false), o);
    for (int i = 0; i < 30; i++) e.step(sup(t++, true), o);
    CHECK(o.empty(), "a 5 s dip is not an alert");
  }
  // --- rules arrive late (tracker already on battery): the duration still counts from the loss
  {
    Fake f;
    Engine e(f);
    e.begin();
    Out o;
    for (uint32_t t = 1000; t < 1300; t++) e.step(sup(t, false), o);  // no rules for 5 min
    set(e, powerCfg(1));
    for (uint32_t t = 1300; t < 1320; t++) e.step(sup(t, false), o);
    CHECK(countKind(o, "power_cut") == 1, "late rules: power_cut once they arrive");
    o.clear();
    for (uint32_t t = 1320; t < 1340; t++) e.step(sup(t, true), o);
    JsonDocument d;
    CHECK(countKind(o, "power_restored") == 1 && !deserializeJson(d, o.back()) && d["d"]["s"] == 320,
          "late rules: d.s from the real loss (1000) to the real return (1320)");
  }
  // --- clock unknown at the cut: duration from the uptime (same boot)
  {
    Fake f;
    Engine e(f);
    e.begin();
    set(e, powerCfg(1));
    Out o;
    for (uint32_t t = 50; t < 200; t++) {
      Sample s = sup(t, false);
      s.utc = 0;
      e.step(s, o);
    }
    o.clear();
    for (uint32_t t = 200; t < 215; t++) e.step(sup(t, true), o);
    JsonDocument d;
    CHECK(countKind(o, "power_restored") == 1 && !deserializeJson(d, o.back()) && d["d"]["s"] == 150,
          "no clock at the cut: d.s from the uptime");
  }
  // --- reboot on battery: no second cut, restore still raised; boot on battery cuts once
  {
    Fake f;
    Out o;
    uint32_t t = 100;
    {
      Engine e(f);
      e.begin();
      set(e, powerCfg(1));
      for (int i = 0; i < 12; i++) e.step(sup(t++, false), o);
      CHECK(countKind(o, "power_cut") == 1, "cut before the reboot");
    }
    o.clear();
    Engine e(f);  // reboot: RAM gone, NVS kept
    e.begin();
    t = 5;
    for (int i = 0; i < 30; i++) e.step(sup(t++, false), o);
    CHECK(o.empty(), "no second power_cut after a reboot on battery");
    for (int i = 0; i < 12; i++) e.step(sup(t++, true), o);
    CHECK(countKind(o, "power_restored") == 1, "power_restored after the reboot");
    Fake f2;
    Engine e2(f2);
    e2.begin();
    set(e2, powerCfg(1));
    Out o2;
    for (uint32_t i = 0; i < 12; i++) e2.step(sup(i, false), o2);
    CHECK(countKind(o2, "power_cut") == 1, "starting on battery (nothing raised yet) cuts once");
  }
  // --- no rule: nothing; guard armed: cut + guard trigger + live, without the rule
  {
    Fake f;
    Engine e(f);
    e.begin();
    set(e, powerCfg(1, false, true));
    Out o;
    uint32_t t = 100;
    for (int i = 0; i < 30; i++) e.step(sup(t++, false), o);
    for (int i = 0; i < 30; i++) e.step(sup(t++, true), o);
    CHECK(o.empty() && !f.store.count("pw"), "no power rule, guard disarmed: nothing");
    cmd(e, "guard on");
    for (int i = 0; i < 12; i++) e.step(sup(t++, false), o);
    CHECK(countKind(o, "power_cut") == 1, "guard armed: power_cut without the power rule");
    CHECK(e.takeLiveRequest() == 300, "guard power trigger asks for live_min of live reporting");
    JsonDocument d;
    deserializeJson(d, cmd(e, "guard status"));
    CHECK(d["trig"].size() == 1 && d["trig"][0] == "power", "status lists the power trigger");
    o.clear();
    for (int i = 0; i < 12; i++) e.step(sup(t++, true), o);
    CHECK(countKind(o, "power_restored") == 1, "restored follows a guard cut too");
    t += KEY_GAP_S;
    o.clear();
    for (int i = 0; i < 12; i++) e.step(sup(t++, false), o);
    CHECK(o.empty() && e.takeLiveRequest() == 0, "guard power trigger once per armed period");
  }
  // --- rule on and guard armed: one cut, also the guard trigger
  {
    Fake f;
    Engine e(f);
    e.begin();
    set(e, powerCfg(1, true, true));
    cmd(e, "guard on");
    Out o;
    for (uint32_t i = 0; i < 12; i++) e.step(sup(100 + i, false), o);
    CHECK(countKind(o, "power_cut") == 1 && e.takeLiveRequest() == 300, "one power_cut, live requested");
  }
  // --- clear / erase drop the pending restore; unpaired is not evaluated
  {
    Fake f;
    Engine e(f);
    e.begin();
    set(e, powerCfg(1));
    Out o;
    uint32_t t = 100;
    for (int i = 0; i < 12; i++) e.step(sup(t++, false), o);
    cmd(e, "clear");
    CHECK(!f.store.count("pw"), "clear drops the pending restore");
    set(e, powerCfg(2));
    for (int i = 0; i < 12; i++) e.step(sup(t++, false), o);
    e.eraseAll();
    CHECK(!f.store.count("pw"), "factory erase drops the power state");
    Fake f2;
    Engine e2(f2);
    e2.begin();
    set(e2, powerCfg(1));
    Out o2;
    for (uint32_t i = 0; i < 20; i++) {
      Sample s = sup(i, false);
      s.paired = false;
      e2.step(s, o2);
    }
    CHECK(o2.empty(), "unpaired: no power alerts");
  }
}

int main() {
  testGuard();
  testPower();
  testValidation();
  testRev();
  testGeometry();
  testGeofences();
  testRules();
  testRateAndPairing();
  printf("alerts: %d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
