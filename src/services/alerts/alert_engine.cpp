// On-device alert engine - see alert_engine.h for the business rules (web portal
// docs/ALERTS.md §2-§4).
#include "services/alerts/alert_engine.h"

#include <ArduinoJson.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include <memory>
#include <new>

namespace alerts {

namespace {

constexpr uint8_t STATE_VER = 1;
constexpr const char* K_CFG = "cfg";  // config JSON text (<= 4096 B)
constexpr const char* K_REV = "rev";  // uint64 highest accepted rev (kept across clear)
constexpr const char* K_ST = "st";    // StateRec
constexpr const char* K_GD = "gd";    // GuardRec (parked guard)
constexpr uint8_t GUARD_VER = 1;
constexpr const char* K_PW = "pw";    // PowerRec (power_cut raised, restore pending)
constexpr uint8_t POWER_VER = 1;

typedef std::lock_guard<std::mutex> Guard;

const char* const KIND_NAMES[] = {"geofence_enter", "geofence_exit", "overspeed",  "idle",
                                  "ignition_on",    "ignition_off",  "low_voltage", "dtc_new",
                                  "harsh_accel",    "harsh_brake",   "tow",         "guard_ignition",
                                  "guard_move",     "power_cut",     "power_restored"};
static_assert(sizeof(KIND_NAMES) / sizeof(KIND_NAMES[0]) == (size_t)Kind::Count, "kind names");

// ---------------------------------------------------------------- validation helpers
bool hasOnly(JsonObjectConst o, const char* const* keys, size_t n) {
  for (JsonPairConst kv : o) {
    bool ok = false;
    for (size_t i = 0; i < n && !ok; i++) ok = !strcmp(kv.key().c_str(), keys[i]);
    if (!ok) return false;
  }
  return true;
}

bool num(JsonVariantConst v, double lo, double hi, double& out) {
  if (!v.is<double>() || v.is<bool>()) return false;
  double d = v.as<double>();
  if (!isfinite(d) || d < lo || d > hi) return false;
  out = d;
  return true;
}

bool integer(JsonVariantConst v, long lo, long hi, long& out) {
  if (!v.is<long>() || v.is<bool>()) return false;
  long x = v.as<long>();
  if (x < lo || x > hi) return false;
  out = x;
  return true;
}

bool validFenceId(const char* s) {
  if (!s) return false;
  size_t n = strlen(s);
  if (n < 1 || n > (size_t)MAX_ID) return false;
  for (size_t i = 0; i < n; i++) {
    char c = s[i];
    if (!((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_' || c == '-'))
      return false;
  }
  return true;
}

int32_t micro(double deg) { return (int32_t)llround(deg * 1e6); }

bool latLon(JsonVariantConst la, JsonVariantConst lo, int32_t& lat, int32_t& lon) {
  double a, o;
  if (!num(la, -90, 90, a) || !num(lo, -180, 180, o)) return false;
  lat = micro(a);
  lon = micro(o);
  return true;
}

const char* parseFence(JsonVariantConst v, Fence& f) {
  if (!v.is<JsonObjectConst>()) return "invalid geofences";
  JsonObjectConst o = v.as<JsonObjectConst>();
  memset(&f, 0, sizeof f);
  const char* id = o["id"].as<const char*>();
  if (!o["id"].is<const char*>() || !validFenceId(id)) return "invalid geofences";
  strncpy(f.id, id, MAX_ID);
  const char* on = o["on"].is<const char*>() ? o["on"].as<const char*>() : "";
  if (!strcmp(on, "enter")) f.on = ON_ENTER;
  else if (!strcmp(on, "exit")) f.on = ON_EXIT;
  else if (!strcmp(on, "both")) f.on = ON_BOTH;
  else return "invalid geofences";
  const char* type = o["type"].is<const char*>() ? o["type"].as<const char*>() : "";
  if (!strcmp(type, "circle")) {
    static const char* const K[] = {"id", "type", "lat", "lon", "r", "on"};
    if (!hasOnly(o, K, 6)) return "invalid geofences";
    f.type = FenceType::Circle;
    double r;
    if (!latLon(o["lat"], o["lon"], f.lat, f.lon) || !num(o["r"], 50, 50000, r)) return "invalid geofences";
    f.r = (uint32_t)lround(r);
    return nullptr;
  }
  if (!strcmp(type, "polygon")) {
    static const char* const K[] = {"id", "type", "pts", "on"};
    if (!hasOnly(o, K, 4) || !o["pts"].is<JsonArrayConst>()) return "invalid geofences";
    JsonArrayConst pts = o["pts"].as<JsonArrayConst>();
    if (pts.size() < (size_t)MIN_PTS || pts.size() > (size_t)MAX_PTS) return "invalid geofences";
    f.type = FenceType::Polygon;
    int32_t minLon = INT32_MAX, maxLon = INT32_MIN;
    for (JsonVariantConst p : pts) {
      if (!p.is<JsonArrayConst>() || p.size() != 2 || !latLon(p[0], p[1], f.pts[f.n][0], f.pts[f.n][1]))
        return "invalid geofences";
      if (f.pts[f.n][1] < minLon) minLon = f.pts[f.n][1];
      if (f.pts[f.n][1] > maxLon) maxLon = f.pts[f.n][1];
      f.n++;
    }
    // ray casting in plain lat/lon cannot handle the antimeridian; real fences are small
    if ((int64_t)maxLon - minLon > 180000000LL) return "invalid geofences";
    if (!simplePolygon(f.pts, f.n)) return "invalid geofences";
    return nullptr;
  }
  return "invalid geofences";
}

// exact orientation of (a, b, c): >0 left turn, <0 right, 0 collinear
int orient(const int32_t* a, const int32_t* b, const int32_t* c) {
  int64_t v = ((int64_t)b[0] - a[0]) * ((int64_t)c[1] - a[1]) - ((int64_t)b[1] - a[1]) * ((int64_t)c[0] - a[0]);
  return (v > 0) - (v < 0);
}

bool onSegment(const int32_t* a, const int32_t* b, const int32_t* p) {  // p collinear with a-b
  return p[0] >= (a[0] < b[0] ? a[0] : b[0]) && p[0] <= (a[0] > b[0] ? a[0] : b[0]) &&
         p[1] >= (a[1] < b[1] ? a[1] : b[1]) && p[1] <= (a[1] > b[1] ? a[1] : b[1]);
}

bool segmentsTouch(const int32_t* a, const int32_t* b, const int32_t* c, const int32_t* d) {
  int o1 = orient(a, b, c), o2 = orient(a, b, d), o3 = orient(c, d, a), o4 = orient(c, d, b);
  if (o1 != o2 && o3 != o4) return true;
  return (!o1 && onSegment(a, b, c)) || (!o2 && onSegment(a, b, d)) || (!o3 && onSegment(c, d, a)) ||
         (!o4 && onSegment(c, d, b));
}

}  // namespace

const char* kindName(Kind k) { return (size_t)k < (size_t)Kind::Count ? KIND_NAMES[(size_t)k] : "?"; }

// ------------------------------------------------------------------ geometry
double haversineM(double lat1, double lon1, double lat2, double lon2) {
  const double R = 6371008.8, r = M_PI / 180.0;
  double dLat = (lat2 - lat1) * r, dLon = (lon2 - lon1) * r;
  double a = sin(dLat / 2) * sin(dLat / 2) + cos(lat1 * r) * cos(lat2 * r) * sin(dLon / 2) * sin(dLon / 2);
  if (a > 1) a = 1;
  return 2 * R * asin(sqrt(a));
}

bool pointInPolygon(double lat, double lon, const int32_t (*pts)[2], int n) {
  bool in = false;
  for (int i = 0, j = n - 1; i < n; j = i++) {
    double yi = pts[i][0] / 1e6, xi = pts[i][1] / 1e6, yj = pts[j][0] / 1e6, xj = pts[j][1] / 1e6;
    if ((yi > lat) != (yj > lat) && lon < (xj - xi) * (lat - yi) / (yj - yi) + xi) in = !in;
  }
  return in;
}

bool simplePolygon(const int32_t (*pts)[2], int n) {
  if (n < MIN_PTS || n > MAX_PTS) return false;
  for (int i = 0; i < n; i++)
    for (int j = i + 1; j < n; j++)
      if (pts[i][0] == pts[j][0] && pts[i][1] == pts[j][1]) return false;  // repeated vertex
  int64_t area2 = 0;
  for (int i = 0; i < n; i++) {
    const int32_t* a = pts[i];
    const int32_t* b = pts[(i + 1) % n];
    area2 += (int64_t)a[1] * b[0] - (int64_t)b[1] * a[0];
  }
  if (area2 == 0) return false;
  for (int i = 0; i < n; i++) {
    const int32_t *a = pts[i], *b = pts[(i + 1) % n];
    // neighbour edge (b, c): must not fold back over (a, b)
    const int32_t* c = pts[(i + 2) % n];
    if (!orient(a, b, c) && ((int64_t)(b[0] - a[0]) * (c[0] - b[0]) + (int64_t)(b[1] - a[1]) * (c[1] - b[1])) < 0)
      return false;
    for (int j = i + 2; j < n; j++) {
      if (i == 0 && j == n - 1) continue;  // neighbours through the closing vertex
      if (segmentsTouch(a, b, pts[j], pts[(j + 1) % n])) return false;
    }
  }
  return true;
}

bool insideFence(const Fence& f, double lat, double lon) {
  if (f.type == FenceType::Circle) return haversineM(f.lat / 1e6, f.lon / 1e6, lat, lon) <= f.r;
  return pointInPolygon(lat, lon, f.pts, f.n);
}

// ------------------------------------------------------------------ config (§2.1)
// Config is ~3.7 KB (16 fences x 24 points). "x = Config()" builds a temporary on the
// caller's stack: twice nested from setup() it overflowed the 8 KB Arduino loop task
// (stack canary panic at every boot, 1.1.7 on hardware). Reset from this static instead.
static const Config kEmptyConfig{};
const char* parseConfig(const char* json, size_t len, Config& c) {
  c = kEmptyConfig;
  if (!json || !len || len > MAX_CONFIG_BYTES) return len > MAX_CONFIG_BYTES ? "invalid size" : "invalid args";
  JsonDocument d;
  if (deserializeJson(d, json, len, DeserializationOption::NestingLimit(5)) || !d.is<JsonObjectConst>())
    return "invalid args";
  JsonObjectConst o = d.as<JsonObjectConst>();
  static const char* const TOP[] = {"v",           "rev", "geofences", "overspeed", "idle", "ignition",
                                    "low_voltage", "dtc", "harsh",     "tow",       "guard", "power"};
  if (!hasOnly(o, TOP, sizeof TOP / sizeof TOP[0])) return "invalid field";  // v1 is closed
  if (!o["v"].is<int>() || o["v"].as<int>() != 1 || o["v"].is<bool>()) return "invalid v";
  if (!o["rev"].is<uint64_t>() || o["rev"].is<bool>() || o["rev"].as<uint64_t>() > (1ULL << 53)) return "invalid rev";
  c.rev = o["rev"].as<uint64_t>();

  if (!o["geofences"].isUnbound()) {
    if (!o["geofences"].is<JsonArrayConst>()) return "invalid geofences";
    JsonArrayConst g = o["geofences"].as<JsonArrayConst>();
    if (g.size() > (size_t)MAX_FENCES) return "invalid geofences";
    for (JsonVariantConst f : g) {
      if (const char* e = parseFence(f, c.fences[c.nFences])) return e;
      for (int i = 0; i < c.nFences; i++)
        if (!strcmp(c.fences[i].id, c.fences[c.nFences].id)) return "invalid geofences";  // unique ids
      c.nFences++;
    }
  }
  if (!o["overspeed"].isUnbound()) {
    static const char* const K[] = {"kmh", "min_s"};
    JsonObjectConst s = o["overspeed"].as<JsonObjectConst>();
    double kmh;
    long minS;
    if (!o["overspeed"].is<JsonObjectConst>() || !hasOnly(s, K, 2) || !num(s["kmh"], 10, 250, kmh) ||
        !integer(s["min_s"], 0, 300, minS))
      return "invalid overspeed";
    c.overspeed = true;
    c.osKmh = (float)kmh;
    c.osMinS = (uint16_t)minS;
  }
  if (!o["idle"].isUnbound()) {
    static const char* const K[] = {"min_s"};
    JsonObjectConst s = o["idle"].as<JsonObjectConst>();
    long minS;
    if (!o["idle"].is<JsonObjectConst>() || !hasOnly(s, K, 1) || !integer(s["min_s"], 60, 7200, minS))
      return "invalid idle";
    c.idle = true;
    c.idleMinS = (uint16_t)minS;
  }
  if (!o["low_voltage"].isUnbound()) {
    static const char* const K[] = {"v", "min_s"};
    JsonObjectConst s = o["low_voltage"].as<JsonObjectConst>();
    double v;
    long minS;
    // min_s range is not given by the spec; 0-3600 s (an hour) bounds it like the others
    if (!o["low_voltage"].is<JsonObjectConst>() || !hasOnly(s, K, 2) || !num(s["v"], 9.0, 15.0, v) ||
        !integer(s["min_s"], 0, 3600, minS))
      return "invalid low_voltage";
    c.lowVoltage = true;
    c.lvV = (float)v;
    c.lvMinS = (uint16_t)minS;
  }
  if (!o["guard"].isUnbound()) {
    static const char* const K[] = {"auto_min", "move_m", "live_min"};
    JsonObjectConst s = o["guard"].as<JsonObjectConst>();
    long a, m, l;
    if (!o["guard"].is<JsonObjectConst>() || !hasOnly(s, K, 3) || !integer(s["auto_min"], 0, 1440, a) ||
        !integer(s["move_m"], 50, 5000, m) || !integer(s["live_min"], 0, 60, l))
      return "invalid guard";
    c.guard = true;
    c.gAutoMin = (uint16_t)a;
    c.gMoveM = (uint16_t)m;
    c.gLiveMin = (uint8_t)l;
  }
  struct { const char* key; bool* dst; } FLAGS[] = {
      {"ignition", &c.ignition}, {"dtc", &c.dtc}, {"harsh", &c.harsh}, {"tow", &c.tow}, {"power", &c.power}};
  static const char* const FLAG_ERR[] = {"invalid ignition", "invalid dtc", "invalid harsh", "invalid tow",
                                         "invalid power"};
  for (size_t i = 0; i < 5; i++) {
    JsonVariantConst v = o[FLAGS[i].key];
    if (v.isUnbound()) continue;
    if (!v.is<bool>()) return FLAG_ERR[i];
    *FLAGS[i].dst = v.as<bool>();
  }
  return nullptr;
}

// ------------------------------------------------------------------ engine
void Engine::logf(int lvl, const char* fmt, ...) {
  char b[96];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(b, sizeof b, fmt, ap);
  va_end(ap);
  _p.log(lvl, b);
}

void Engine::resetEpisodes() {
  _osOn = _osFired = _idleOn = _idleFired = _lvOn = _lvFired = _towOn = _towFired = false;
  memset(_candN, 0, sizeof _candN);
}

void Engine::resetState() {
  memset(&_st, 0, sizeof _st);
  _st.ver = STATE_VER;
  _st.rev = _cfg.rev;
  memset(_cand, 0, sizeof _cand);
  memset(_candN, 0, sizeof _candN);
  _haveFix = false;
  _nSlots = 0;  // a new config starts with fresh per-key limits (the hourly cap stays)
  resetEpisodes();
}

void Engine::saveState() {
  if (!_p.write(K_ST, &_st, sizeof _st)) logf(2, "alert state not saved");
}

void Engine::begin() {
  Guard g(_mtx);
  std::string s;
  _maxRev = 0;
  if (_p.read(K_REV, s, sizeof(uint64_t)) && s.size() == sizeof(uint64_t)) memcpy(&_maxRev, s.data(), sizeof _maxRev);
  _has = false;
  _cfg = kEmptyConfig;
  _json.clear();
  if (_p.read(K_CFG, s, MAX_CONFIG_BYTES)) {
    const char* err = parseConfig(s.data(), s.size(), _cfg);
    if (err) {
      _cfg = kEmptyConfig;
      _p.erase(K_CFG);
      logf(1, "stored alert config invalid (%s) - removed", err);
    } else {
      _has = true;
      _json = s;
      // the config write may have completed without the rev write (power loss)
      if (_cfg.rev > _maxRev) {
        _maxRev = _cfg.rev;
        _p.write(K_REV, &_maxRev, sizeof _maxRev);
      }
    }
  }
  resetState();
  if (_has && _p.read(K_ST, s, sizeof(StateRec)) && s.size() == sizeof(StateRec)) {
    StateRec r;
    memcpy(&r, s.data(), sizeof r);
    if (r.ver == STATE_VER && r.rev == _cfg.rev && r.nDtc <= MAX_DTC) _st = r;  // else: learn again
  }
  memset(&_gd, 0, sizeof _gd);
  if (_p.read(K_GD, s, sizeof(GuardRec)) && s.size() == sizeof(GuardRec)) {
    GuardRec r;
    memcpy(&r, s.data(), sizeof r);
    if (r.ver == GUARD_VER) _gd = r;
  }
  if (_gd.armed && !(_has && _cfg.guard)) disarm(false);  // rule gone: nothing to guard
  memset(&_pw, 0, sizeof _pw);
  if (_p.read(K_PW, s, sizeof(PowerRec)) && s.size() == sizeof(PowerRec)) {
    PowerRec r;
    memcpy(&r, s.data(), sizeof r);
    if (r.ver == POWER_VER) _pw = r;
  }
  logf(3, "alerts: %s, rev %llu", _has ? "configured" : "none", (unsigned long long)_maxRev);
}

bool Engine::command(const std::string& sub, const std::string& args, std::string& out) {
  Guard g(_mtx);
  if (sub.compare(0, 5, "guard") == 0 && (sub.size() == 5 || sub[5] == ' ')) {
    bool ok = false;
    out = guardCommand(sub, ok);
    return ok;
  }
  if (sub == "get") {
    out = _has ? _json : "{}";
    return true;
  }
  if (sub == "clear") {
    _has = false;
    _cfg = kEmptyConfig;
    _json.clear();
    _p.erase(K_CFG);
    _p.erase(K_ST);
    resetState();
    if (_gd.armed) disarm(false);
    memset(&_pw, 0, sizeof _pw);  // no rules: no power_restored either
    _pwLossValid = false;
    _p.erase(K_PW);
    out = "cleared";
    logf(3, "alert config cleared (rev %llu kept)", (unsigned long long)_maxRev);
    return true;
  }
  if (sub != "set") {
    out = "usage: alerts set|get|clear|guard on|off|status (E2EE, config in args)";
    return false;
  }
  if (args.size() > MAX_CONFIG_BYTES) {
    out = "invalid size";
    return false;
  }
  std::unique_ptr<Config> c(new (std::nothrow) Config());
  if (!c) {
    out = "no memory";
    return false;
  }
  if (const char* err = parseConfig(args.data(), args.size(), *c)) {
    out = err;
    logf(2, "alert config refused: %s", err);
    return false;
  }
  if (c->rev <= _maxRev) {
    out = "stale rev";
    logf(2, "alert config refused: stale rev");
    return false;
  }
  // config first, then rev: begin() repairs a missing rev from the stored config
  if (!_p.write(K_CFG, args.data(), args.size())) {
    out = "storage error";
    logf(1, "alert config not saved");
    return false;
  }
  _maxRev = c->rev;
  _p.write(K_REV, &_maxRev, sizeof _maxRev);
  _cfg = *c;
  _json = args;
  _has = true;
  resetState();
  _p.erase(K_ST);
  if (!_cfg.guard && _gd.armed) disarm(false);  // the new rules have no guard
  char b[32];
  snprintf(b, sizeof b, "rev %llu", (unsigned long long)_maxRev);
  out = b;
  logf(3, "alert config rev %llu stored (%u fences)", (unsigned long long)_maxRev, (unsigned)_cfg.nFences);
  return true;
}

void Engine::eraseAll() {
  Guard g(_mtx);
  _p.erase(K_CFG);
  _p.erase(K_REV);
  _p.erase(K_ST);
  _p.erase(K_GD);
  _p.erase(K_PW);
  memset(&_gd, 0, sizeof _gd);
  memset(&_pw, 0, sizeof _pw);
  _pwLossValid = false;
  _autoBlocked = _standOn = false;
  _liveReq = 0;
  _has = false;
  _maxRev = 0;
  _cfg = kEmptyConfig;
  _json.clear();
  resetState();
  _hourN = _hourHead = 0;
}

bool Engine::hasConfig() {
  Guard g(_mtx);
  return _has;
}

uint64_t Engine::rev() {
  Guard g(_mtx);
  return _maxRev;
}

uint32_t Engine::takeLiveRequest() {
  Guard g(_mtx);
  uint32_t r = _liveReq;
  _liveReq = 0;
  return r;
}

bool Engine::guardArmed() {
  Guard g(_mtx);
  return _gd.armed;
}

// ------------------------------------------------------------------ parked guard (§3.1)
void Engine::saveGuard() {
  _gd.ver = GUARD_VER;
  if (!_p.write(K_GD, &_gd, sizeof _gd)) logf(2, "guard state not saved");
}

void Engine::arm(bool autoArmed) {
  memset(&_gd, 0, sizeof _gd);
  _gd.armed = 1;
  _gd.autoArmed = autoArmed ? 1 : 0;
  _gd.since = _lastUtc;
  _ignAtArm = _ignPrevKnown && _ignPrev;  // armed with the engine running: not a trigger
  _gCandN = 0;
  saveGuard();  // never logged: the armed state tells when the owner left the car
}

void Engine::disarm(bool manual) {
  memset(&_gd, 0, sizeof _gd);
  _gCandN = 0;
  _p.erase(K_GD);
  if (manual) _autoBlocked = true;  // stay disarmed until the vehicle is driven
}

std::string Engine::guardCommand(const std::string& sub, bool& ok) {
  std::string w = sub.size() > 6 ? sub.substr(6) : "";
  while (!w.empty() && w.back() == ' ') w.pop_back();
  ok = true;
  if (w == "on") {
    if (!_has || !_cfg.guard) {
      ok = false;
      return "no guard rule";
    }
    if (!_gd.armed) arm(false);
    return "armed";
  }
  if (w == "off") {
    disarm(true);
    return "disarmed";
  }
  if (w == "status" || w.empty()) {
    char trig[40] = "";
    static const char* const TRIG[] = {"ignition", "move", "power"};
    for (int i = 0; i < 3; i++) {
      if (!(_gd.trig & (1 << i))) continue;
      size_t n = strlen(trig);
      snprintf(trig + n, sizeof trig - n, "%s\"%s\"", n ? "," : "", TRIG[i]);
    }
    char b[180];
    snprintf(b, sizeof b, "{\"armed\":%s,\"auto\":%s,\"since\":%llu,\"anchor\":%s,\"trig\":[%s]}",
             _gd.armed ? "true" : "false", _gd.autoArmed ? "true" : "false", (unsigned long long)_gd.since,
             _gd.anchor ? "true" : "false", trig);
    return b;
  }
  ok = false;
  return "usage: alerts guard on|off|status";
}

void Engine::guardStep(const Sample& s, bool newFix, bool spdValid, float spd, Out& out) {
  const Config& c = _cfg;
  const bool ignOn = s.ignKnown && s.ign;
  // standing / driven - the vehicle's own signals, not the tracker's power state
  if (ignOn || (spdValid && spd > TOW_KMH)) _autoBlocked = false;
  const bool standing = !ignOn && spdValid && spd < IDLE_KMH;
  if (standing) {
    if (!_standOn) { _standOn = true; _standSince = s.mono; }
  } else {
    _standOn = false;
  }
  if (!_gd.armed && c.gAutoMin && _standOn && !_autoBlocked && s.mono - _standSince >= (uint32_t)c.gAutoMin * 60u)
    arm(true);
  if (!_gd.armed) return;

  const uint32_t liveS = (uint32_t)c.gLiveMin * 60u;
  // parked position: first usable fix after arming
  if (newFix && s.hdop > 0 && s.hdop <= MAX_HDOP) {
    if (!_gd.anchor) {
      _gd.anchor = 1;
      _gd.lat = micro(s.lat);
      _gd.lon = micro(s.lon);
      _gCandN = 0;
      saveGuard();
    } else if (!(_gd.trig & 2)) {
      double m = haversineM(_gd.lat / 1e6, _gd.lon / 1e6, s.lat, s.lon);
      if (m > c.gMoveM) {
        if (++_gCandN >= DEBOUNCE_FIXES) {
          _gd.trig |= 2;
          saveGuard();
          char d[32];
          snprintf(d, sizeof d, "{\"m\":%.0f}", m);
          raise(Kind::GuardMove, -1, s, d, out);
          if (liveS) _liveReq = liveS;
        }
      } else {
        _gCandN = 0;
      }
    }
  }
  if (!ignOn) _ignAtArm = false;  // once off, a later "on" counts
  if (ignOn && !_ignAtArm && !(_gd.trig & 1)) {
    _gd.trig |= 1;
    saveGuard();
    raise(Kind::GuardIgnition, -1, s, nullptr, out);
    if (liveS) _liveReq = liveS;
  }
}

// ------------------------------------------------------------------ power (§3.2)
// Supply runs are tracked on every sample - paired or not, rules or not - so an alert can
// say when the supply really went and came back, even if the rules arrived later. Before
// the OBD task has probed the CAN chip the supply is unknown and nothing is tracked.
void Engine::powerTrack(const Sample& s) {
  if (!s.vpowKnown) {
    _pwOffRun = _pwOnRun = false;
    return;
  }
  if (!s.vpow) {
    _pwOnRun = false;
    if (!_pwOffRun) { _pwOffRun = true; _pwOffSince = s.mono; }
  } else {
    _pwOffRun = false;
    if (!_pwOnRun) { _pwOnRun = true; _pwOnSince = s.mono; }
  }
}

// Supply absent for POWER_HOLD_S -> power_cut (power rule, or guard armed: a guard trigger
// with live reporting); back for POWER_HOLD_S after a cut -> power_restored with d.s = the
// real outage: from the first sample without supply to the first sample with it again
// (wall clock, stored with the cut so it survives a reboot; uptime if the clock was unknown).
void Engine::powerStep(const Sample& s, Out& out) {
  const Config& c = _cfg;
  if (_pwOffRun) {
    if (s.mono - _pwOffSince < POWER_HOLD_S) return;
    const bool guardTrig = c.guard && _gd.armed && !(_gd.trig & 4);
    if (_pw.cut && !guardTrig) return;  // already reported for this outage
    if (!c.power && !guardTrig) return;
    if (!_pw.cut) {
      _pw.ver = POWER_VER;
      _pw.cut = 1;
      _pw.since = s.utc ? s.utc - (s.mono - _pwOffSince) : 0;  // when the supply went
      _pwLossMono = _pwOffSince;
      _pwLossValid = true;
      if (!_p.write(K_PW, &_pw, sizeof _pw)) logf(2, "power state not saved");
      raise(Kind::PowerCut, -1, s, nullptr, out);
    }
    if (guardTrig) {
      _gd.trig |= 4;
      saveGuard();
      if (c.gLiveMin) _liveReq = (uint32_t)c.gLiveMin * 60u;
    }
    return;
  }
  if (!_pwOnRun || !_pw.cut || s.mono - _pwOnSince < POWER_HOLD_S) return;
  const uint64_t back = s.utc ? s.utc - (s.mono - _pwOnSince) : 0;  // when it came back
  uint64_t secs = 0;
  if (_pw.since && back > _pw.since) secs = back - _pw.since;
  else if (_pwLossValid && _pwOnSince >= _pwLossMono) secs = _pwOnSince - _pwLossMono;  // same boot
  memset(&_pw, 0, sizeof _pw);
  _p.erase(K_PW);
  _pwLossValid = false;
  char d[32];
  snprintf(d, sizeof d, "{\"s\":%llu}", (unsigned long long)secs);
  raise(Kind::PowerRestored, -1, s, d, out);
}

std::string Engine::summary() {
  Guard g(_mtx);
  char b[200];
  if (!_has) {
    snprintf(b, sizeof b, "alerts: none (last rev %llu)", (unsigned long long)_maxRev);
    return b;
  }
  snprintf(b, sizeof b, "alerts: rev %llu, %u geofences, rules:%s%s%s%s%s%s%s%s%s", (unsigned long long)_cfg.rev,
           (unsigned)_cfg.nFences, _cfg.overspeed ? " overspeed" : "", _cfg.idle ? " idle" : "",
           _cfg.ignition ? " ignition" : "", _cfg.lowVoltage ? " low_voltage" : "", _cfg.dtc ? " dtc" : "",
           _cfg.harsh ? " harsh" : "", _cfg.tow ? " tow" : "", _cfg.guard ? " guard" : "",
           _cfg.power ? " power" : "");
  return b;
}

// Rate limit (§3): one per (kind, gf) per 5 min, 30 per rolling hour. Only allowed alerts
// are recorded, so a drop never extends a limit. Guard triggers are free of both (once per armed
// period by themselves) and the power alerts of the hourly one: a flood of other alerts, which a
// thief may even cause, must not swallow the ones about the theft.
bool Engine::allow(Kind k, int gf, uint32_t mono) {
  if (k == Kind::GuardMove || k == Kind::GuardIgnition) return true;
  const bool power = k == Kind::PowerCut || k == Kind::PowerRestored;
  int slot = -1;
  for (int i = 0; i < _nSlots; i++)
    if (_slots[i].kind == (uint8_t)k && _slots[i].gf == gf) slot = i;
  if (slot >= 0 && mono - _slots[slot].at < KEY_GAP_S) return false;
  if (!power && _hourN == HOUR_MAX && mono - _hour[_hourHead] < HOUR_S) return false;
  if (slot < 0) {
    if (_nSlots < SLOTS) slot = _nSlots++;
    else {  // cannot happen with <= 41 keys; reuse the oldest slot
      slot = 0;
      for (int i = 1; i < SLOTS; i++)
        if (_slots[i].at < _slots[slot].at) slot = i;
    }
    _slots[slot].kind = (uint8_t)k;
    _slots[slot].gf = (int8_t)gf;
  }
  _slots[slot].at = mono;
  if (power) return true;
  if (_hourN < HOUR_MAX) _hour[(_hourHead + _hourN++) % HOUR_MAX] = mono;
  else {
    _hour[_hourHead] = mono;
    _hourHead = (_hourHead + 1) % HOUR_MAX;
  }
  return true;
}

// §4 record: {"ts","kind"[,"gf"][,"lat","lon"][,"spd"],"d":{...}}. Fence ids and DTC codes
// are validated character sets, so no JSON escaping is needed.
void Engine::raise(Kind k, int gf, const Sample& s, const char* d, Out& out) {
  if (!allow(k, gf, s.mono)) {
    _p.dropped();
    logf(2, "alert %s dropped (rate limit)", kindName(k));
    return;
  }
  char b[512];
  int n = snprintf(b, sizeof b, "{\"ts\":%llu,\"kind\":\"%s\"", (unsigned long long)s.utc, kindName(k));
  if (gf >= 0 && gf < _cfg.nFences) n += snprintf(b + n, sizeof b - n, ",\"gf\":\"%s\"", _cfg.fences[gf].id);
  if (s.posValid) n += snprintf(b + n, sizeof b - n, ",\"lat\":%.6f,\"lon\":%.6f", s.lat, s.lon);
  if (s.obdKmhValid) n += snprintf(b + n, sizeof b - n, ",\"spd\":%.1f", s.obdKmh);
  else if (s.gnss) n += snprintf(b + n, sizeof b - n, ",\"spd\":%.1f", s.gnssKmh);
  n += snprintf(b + n, sizeof b - n, ",\"d\":%s}", d && *d ? d : "{}");
  if (n <= 0 || (size_t)n >= sizeof b) {
    logf(1, "alert %s too large", kindName(k));
    return;
  }
  out.emplace_back(b, (size_t)n);
  logf(3, "alert %s raised", kindName(k));  // kind only: fence, place, speed are E2EE-class
}

void Engine::step(const Sample& s, Out& out) {
  Guard g(_mtx);
  powerTrack(s);  // always: the supply's history does not depend on rules or pairing
  if (!s.paired || !_has) {
    resetEpisodes();
    return;
  }
  const Config& c = _cfg;
  char d[96];
  if (s.utc) _lastUtc = s.utc;

  // --- geofences: new GNSS fix with usable HDOP, 2 consecutive fixes per side change
  bool newFix = s.gnss && (!_haveFix || s.fixId != _lastFix);
  if (newFix) {
    _haveFix = true;
    _lastFix = s.fixId;
  }
  if (newFix && s.hdop > 0 && s.hdop <= MAX_HDOP) {
    bool dirty = false;
    for (int i = 0; i < c.nFences; i++) {
      uint8_t side = insideFence(c.fences[i], s.lat, s.lon) ? 2 : 1;
      if (side == _st.side[i]) { _candN[i] = 0; continue; }
      if (_cand[i] == side && _candN[i]) _candN[i]++;
      else { _cand[i] = side; _candN[i] = 1; }
      if (_candN[i] < DEBOUNCE_FIXES) continue;
      uint8_t old = _st.side[i];
      _st.side[i] = side;
      _candN[i] = 0;
      dirty = true;
      if (!old) continue;  // first side after a new config: baseline, no alert
      bool enter = side == 2;
      if (c.fences[i].on & (enter ? ON_ENTER : ON_EXIT))
        raise(enter ? Kind::GeofenceEnter : Kind::GeofenceExit, i, s, nullptr, out);
    }
    if (dirty) saveState();  // only on transitions: NVS wear stays low
  }

  // --- speed: OBD when available, else GNSS
  bool spdValid = s.obdKmhValid || s.gnss;
  float spd = s.obdKmhValid ? s.obdKmh : s.gnssKmh;

  // --- overspeed: above kmh continuously for min_s; d.kmh = peak of the episode
  if (c.overspeed && spdValid && spd > c.osKmh) {
    if (!_osOn) { _osOn = true; _osFired = false; _osSince = s.mono; _osPeak = spd; }
    if (spd > _osPeak) _osPeak = spd;
    if (!_osFired && s.mono - _osSince >= c.osMinS) {
      _osFired = true;
      snprintf(d, sizeof d, "{\"kmh\":%.1f,\"limit\":%.1f}", _osPeak, c.osKmh);
      raise(Kind::Overspeed, -1, s, d, out);
    }
  } else {
    _osOn = false;
  }

  // --- idle: ignition on, speed < 3 km/h continuously for min_s
  if (c.idle && s.ignKnown && s.ign && spdValid && spd < IDLE_KMH) {
    if (!_idleOn) { _idleOn = true; _idleFired = false; _idleSince = s.mono; }
    if (!_idleFired && s.mono - _idleSince >= c.idleMinS) {
      _idleFired = true;
      snprintf(d, sizeof d, "{\"s\":%lu}", (unsigned long)(s.mono - _idleSince));
      raise(Kind::Idle, -1, s, d, out);
    }
  } else {
    _idleOn = false;
  }

  // --- ignition edges (the first observation is the baseline)
  if (s.ignKnown) {
    if (_ignPrevKnown && s.ign != _ignPrev && c.ignition)
      raise(s.ign ? Kind::IgnitionOn : Kind::IgnitionOff, -1, s, nullptr, out);
    _ignPrev = s.ign;
    _ignPrevKnown = true;
  }

  // --- low voltage: below v continuously for min_s; d.v = lowest value of the episode
  if (c.lowVoltage && s.voltValid && s.volt < c.lvV) {
    if (!_lvOn) { _lvOn = true; _lvFired = false; _lvSince = s.mono; _lvMin = s.volt; }
    if (s.volt < _lvMin) _lvMin = s.volt;
    if (!_lvFired && s.mono - _lvSince >= c.lvMinS) {
      _lvFired = true;
      snprintf(d, sizeof d, "{\"v\":%.2f,\"limit\":%.2f}", _lvMin, c.lvV);
      raise(Kind::LowVoltage, -1, s, d, out);
    }
  } else {
    _lvOn = false;
  }

  // --- parked guard (§3.1) - before the ignition baseline below is updated
  if (c.guard) guardStep(s, newFix, spdValid, spd, out);

  // --- power: unplugged / supply back (§3.2), after the guard so an arming this second counts
  powerStep(s, out);

  // --- tow: GNSS speed > 10 km/h for >= 60 s while the ignition is (known to be) off
  if (c.tow && s.ignKnown && !s.ign && s.gnss && s.gnssKmh > TOW_KMH) {
    if (!_towOn) { _towOn = true; _towFired = false; _towSince = s.mono; }
    if (!_towFired && s.mono - _towSince >= TOW_MIN_S) {
      _towFired = true;
      raise(Kind::Tow, -1, s, nullptr, out);
    }
  } else {
    _towOn = false;
  }
}

void Engine::onHarsh(bool accel, float kmhS, float kmh, const Sample& s, Out& out) {
  Guard g(_mtx);
  if (!s.paired || !_has || !_cfg.harsh || !isfinite(kmhS) || !isfinite(kmh)) return;
  char d[64];
  snprintf(d, sizeof d, "{\"kmh_s\":%.1f,\"kmh\":%.1f}", kmhS, kmh);
  raise(accel ? Kind::HarshAccel : Kind::HarshBrake, -1, s, d, out);
}

void Engine::onDtcRead(const char (*codes)[DTC_LEN], int n, const Sample& s, Out& out) {
  Guard g(_mtx);
  if (!s.paired || !_has || !_cfg.dtc) return;
  if (n < 0) n = 0;
  if (n > MAX_DTC) n = MAX_DTC;
  // only well-formed codes ("P0301": letter + 4 hex digits) - keeps the JSON safe
  char cur[MAX_DTC][DTC_LEN];
  int m = 0;
  for (int i = 0; i < n; i++) {
    const char* x = codes[i];
    bool ok = strnlen(x, DTC_LEN) == 5 && strchr("PCBU", x[0]);
    for (int k = 1; ok && k < 5; k++) ok = (x[k] >= '0' && x[k] <= '9') || (x[k] >= 'A' && x[k] <= 'F');
    if (ok) memcpy(cur[m++], x, DTC_LEN);
  }
  char d[MAX_DTC * 8 + 16];
  int len = snprintf(d, sizeof d, "{\"codes\":[");
  int fresh = 0;
  if (_st.dtcValid) {
    for (int i = 0; i < m; i++) {
      bool known = false;
      for (int j = 0; j < _st.nDtc && !known; j++) known = !strncmp(cur[i], _st.dtc[j], DTC_LEN);
      if (known) continue;
      len += snprintf(d + len, sizeof d - len, "%s\"%s\"", fresh ? "," : "", cur[i]);
      fresh++;
    }
  }
  snprintf(d + len, sizeof d - len, "]}");
  // the baseline follows the car: a code that is cleared and comes back is new again
  bool changed = !_st.dtcValid || _st.nDtc != m || memcmp(_st.dtc, cur, (size_t)m * DTC_LEN);
  if (changed) {
    _st.dtcValid = 1;
    _st.nDtc = (uint8_t)m;
    memset(_st.dtc, 0, sizeof _st.dtc);
    memcpy(_st.dtc, cur, (size_t)m * DTC_LEN);
    saveState();
  }
  if (fresh) raise(Kind::DtcNew, -1, s, d, out);
}

}  // namespace alerts
