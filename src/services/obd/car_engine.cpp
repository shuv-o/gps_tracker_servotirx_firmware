#include "services/obd/car_engine.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include <memory>
#include <new>

#include "services/e2ee/e2ee_crypto.h"

namespace car {

// ------------------------------------------------------------------ parse (§3)
// Upper-case hex of min..max digits; returns the digit count, 0 = invalid.
static int hexField(JsonVariantConst v, int min, int max, uint32_t& out) {
  const char* s = v.as<const char*>();
  if (!s) return 0;
  int n = 0;
  out = 0;
  for (; s[n]; n++) {
    char c = s[n];
    int d = c >= '0' && c <= '9' ? c - '0' : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1;
    if (d < 0 || n >= max) return 0;
    out = out << 4 | (uint32_t)d;
  }
  return n >= min ? n : 0;
}

static bool known(JsonObjectConst o, const char* const* keys, int n) {
  for (JsonPairConst kv : o) {
    bool ok = false;
    for (int i = 0; i < n && !ok; i++) ok = !strcmp(kv.key().c_str(), keys[i]);
    if (!ok) return false;
  }
  return true;
}
template <int N>
static bool known(JsonObjectConst o, const char* const (&keys)[N]) { return known(o, keys, N); }

static bool present(JsonObjectConst o, const char* k) { return !o[k].isUnbound(); }

static bool intField(JsonObjectConst o, const char* k, int lo, int hi, int def, int& out) {
  if (!present(o, k)) { out = def; return def >= lo; }
  JsonVariantConst v = o[k];
  if (v.is<bool>() || !v.is<int>()) return false;
  out = v.as<int>();
  return out >= lo && out <= hi;
}

static bool numField(JsonObjectConst o, const char* k, float def, float& out, bool* has = nullptr) {
  bool p = present(o, k);
  if (has) *has = p;
  if (!p) { out = def; return true; }
  JsonVariantConst v = o[k];
  if (v.is<bool>() || !v.is<double>()) return false;
  double d = v.as<double>();
  if (!(fabs(d) <= 1e9)) return false;
  out = (float)d;
  return true;
}

static bool flagField(JsonObjectConst o, const char* k, bool& out) {
  out = false;
  if (!present(o, k)) return true;
  if (!o[k].is<bool>()) return false;
  out = o[k].as<bool>();
  return true;
}

static bool word(const char* s, size_t max, bool key) {
  size_t n = s ? strlen(s) : 0;
  if (!n || n > max || (key && !(s[0] >= 'a' && s[0] <= 'z'))) return false;
  for (size_t i = 0; i < n; i++)
    if (!((s[i] >= 'a' && s[i] <= 'z') || (s[i] >= '0' && s[i] <= '9') || s[i] == (key ? '_' : '-'))) return false;
  return true;
}

// §2 rule 3: diagnostic addresses only, never an ordinary vehicle message.
static const char* address(JsonObjectConst o, Request& r) {
  int n = hexField(o["tx"], 3, 8, r.tx);
  bool ext = n == 8;
  if (ext ? (r.tx & 0xFFFF00FF) != 0x18DA00F1 : (n != 3 || r.tx > 0x7FF || r.tx == 0x7DF || (r.tx < 0x700 && r.tx != 0x6F1)))
    return "invalid tx";
  n = hexField(o["rx"], 3, 8, r.rx);
  if (ext ? (n != 8 || r.rx != (0x18DAF100 | (r.tx >> 8 & 0xFF)))
          : (n != 3 || r.rx < 0x600 || r.rx > 0x7FF || r.rx == 0x7DF || r.rx == r.tx))
    return "invalid rx";
  return nullptr;
}

// §2 rule 1: plain reads only. This is the safety gate - keep it a list of what is allowed.
static bool question(JsonVariantConst v, Request& r) {
  uint32_t q;
  int n = hexField(v, 4, 6, q);
  if (n == 4 && (q >> 8 == 0x01 || q >> 8 == 0x21)) {
    r.qn = 2;
    r.q[0] = q >> 8;
    r.q[1] = q & 0xFF;
    return true;
  }
  if (n == 6 && q >> 16 == 0x22) {
    r.qn = 3;
    r.q[0] = 0x22;
    r.q[1] = q >> 8 & 0xFF;
    r.q[2] = q & 0xFF;
    return true;
  }
  return false;
}

static const char* signal(JsonVariantConst v, Profile& p) {
  static const char* const KEYS[] = {"k", "b", "n", "le", "sg", "m", "d", "a", "lo", "hi"};
  JsonObjectConst o = v.as<JsonObjectConst>();
  if (o.isNull()) return "invalid s";
  if (!known(o, KEYS)) return "invalid field";
  Signal& s = p.sig[p.nSig];
  const char* k = o["k"].as<const char*>();
  if (!word(k, sizeof s.key - 1, true)) return "invalid k";
  for (int i = 0; i < p.nSig; i++)
    if (!strcmp(p.sig[i].key, k)) return "invalid k";
  strcpy(s.key, k);
  int x;
  if (!intField(o, "b", 0, 2047, 0, x)) return "invalid b";
  s.bit = x;
  if (!intField(o, "n", 1, 32, 8, x)) return "invalid n";
  s.bits = x;
  if (!flagField(o, "le", s.le)) return "invalid le";
  if (!flagField(o, "sg", s.sg)) return "invalid sg";
  if (s.le && (s.bit % 8 || s.bits % 8)) return "invalid le";
  if (!numField(o, "m", 1, s.mul)) return "invalid m";
  if (!numField(o, "d", 1, s.div) || s.div == 0) return "invalid d";
  if (!numField(o, "a", 0, s.add)) return "invalid a";
  if (!numField(o, "lo", 0, s.lo, &s.hasLo)) return "invalid lo";
  if (!numField(o, "hi", 0, s.hi, &s.hasHi) || (s.hasLo && s.hasHi && s.lo > s.hi)) return "invalid hi";
  s.flag = s.bits == 1 && !s.sg && s.mul == 1 && s.div == 1 && s.add == 0;
  p.nSig++;
  return nullptr;
}

static const char* request(JsonVariantConst v, Profile& p) {
  static const char* const KEYS[] = {"tx", "rx", "x", "y", "q", "e", "s"};
  JsonObjectConst o = v.as<JsonObjectConst>();
  if (o.isNull()) return "invalid req";
  if (!known(o, KEYS)) return "invalid field";
  Request& r = p.req[p.nReq];
  if (const char* e = address(o, r)) return e;
  uint32_t h = 0;
  r.hasX = present(o, "x");
  if (r.hasX && hexField(o["x"], 2, 2, h) != 2) return "invalid x";
  r.x = r.y = h;
  if (present(o, "y")) {
    if (!r.hasX || hexField(o["y"], 2, 2, h) != 2) return "invalid y";
    r.y = h;
  }
  if (!question(o["q"], r)) return "invalid q";
  int x;
  if (!intField(o, "e", 2, 300, 10, x)) return "invalid e";
  r.every = x;
  JsonArrayConst a = o["s"].as<JsonArrayConst>();
  if (a.isNull() || !a.size() || a.size() > (size_t)MAX_SIG_REQ || p.nSig + a.size() > (size_t)MAX_SIG)
    return "invalid s";
  r.first = p.nSig;
  r.n = a.size();
  for (JsonVariantConst s : a)
    if (const char* e = signal(s, p)) return e;
  p.nReq++;
  return nullptr;
}

const char* parse(const char* text, size_t len, Profile& p) {
  static const char* const KEYS[] = {"v", "id", "rev", "req"};
  if (!len || len > MAX_BYTES) return "invalid size";
  JsonDocument doc;
  if (deserializeJson(doc, text, len)) return "invalid json";
  JsonObjectConst o = doc.as<JsonObjectConst>();
  if (o.isNull()) return "invalid json";
  if (!known(o, KEYS)) return "invalid field";
  memset(&p, 0, sizeof p);
  int x;
  if (!intField(o, "v", 1, 1, 0, x)) return "invalid v";
  const char* id = o["id"].as<const char*>();
  if (!word(id, sizeof p.id - 1, false)) return "invalid id";
  strcpy(p.id, id);
  if (!intField(o, "rev", 1, 65535, 0, x)) return "invalid rev";
  p.rev = x;
  JsonArrayConst a = o["req"].as<JsonArrayConst>();
  if (a.isNull() || !a.size() || a.size() > (size_t)MAX_REQ) return "invalid req";
  for (JsonVariantConst r : a)
    if (const char* e = request(r, p)) return e;
  return nullptr;
}

// ------------------------------------------------------------------ decode
bool rawValue(const Signal& s, const uint8_t* d, size_t len, int64_t& raw) {
  if ((size_t)s.bit + s.bits > len * 8) return false;
  uint64_t v = 0;
  if (s.le) {
    for (int i = s.bits / 8 - 1; i >= 0; i--) v = v << 8 | d[s.bit / 8 + i];
  } else {
    for (int i = 0; i < s.bits; i++) {
      int b = s.bit + i;
      v = v << 1 | (d[b / 8] >> (7 - b % 8) & 1);
    }
  }
  raw = (int64_t)v;
  if (s.sg && (v >> (s.bits - 1) & 1)) raw -= (int64_t)1 << s.bits;
  return true;
}

bool decode(const Request& r, const Signal& s, const uint8_t* resp, int len, char (&out)[24]) {
  if (len < r.qn || resp[0] != r.q[0] + 0x40 || memcmp(resp + 1, r.q + 1, r.qn - 1)) return false;
  int64_t raw;
  if (!rawValue(s, resp + r.qn, len - r.qn, raw)) return false;
  if (s.flag) {
    if ((s.hasLo && raw < s.lo) || (s.hasHi && raw > s.hi)) return false;
    snprintf(out, sizeof out, "%d", (int)raw);
    return true;
  }
  double v = (double)raw * s.mul / s.div + s.add;
  // limits are stored as float: compare as float, so a limit that is reached still counts
  if ((s.hasLo && (float)v < s.lo) || (s.hasHi && (float)v > s.hi)) return false;
  if (fabs(v) >= 1e15) return false;  // would not fit; no real value is that large
  snprintf(out, sizeof out, "%.2f", v);
  return true;
}

// ------------------------------------------------------------------ engine (§4)
static const uint8_t NO_CAR[CAR_LEN] = {0};

void Engine::resetLocked() {
  _listened = false;
  memset(_rs, 0, sizeof _rs);
  memset(_val, 0, sizeof _val);
}

bool Engine::otherLocked() const {
  return _has && memcmp(_rec.car, NO_CAR, CAR_LEN) && memcmp(_car, NO_CAR, CAR_LEN) && memcmp(_rec.car, _car, CAR_LEN);
}

const char* Engine::stateLocked() const {
  if (otherLocked()) return "other_car";
  for (int i = 0; i < _prof.nReq; i++)
    if (_rs[i].st == St::Wait) return "testing";
  return "ready";
}

void Engine::begin() {
  std::lock_guard<std::mutex> l(_m);
  Record r{};
  if (!_p.load(r)) return;
  // a damaged file or a withdrawn key: better no profile than a wrong one
  if (!_p.verify((const uint8_t*)r.text.data(), r.text.size(), r.sig) || parse(r.text.data(), r.text.size(), _prof)) {
    _p.erase();
    return;
  }
  _rec = r;
  _has = true;
  _gen++;
  resetLocked();
}

bool Engine::active() {
  std::lock_guard<std::mutex> l(_m);
  return _has;
}

void Engine::erase() {
  std::lock_guard<std::mutex> l(_m);
  _p.erase();
  if (_has) _gen++;
  _has = false;
  _rec = Record{};
  memset(&_prof, 0, sizeof _prof);
  resetLocked();
}

std::string Engine::describeLocked() const {
  JsonDocument d;
  d["id"] = _prof.id;
  d["rev"] = _prof.rev;
  d["st"] = stateLocked();
  JsonArray a = d["req"].to<JsonArray>();
  for (int i = 0; i < _prof.nReq; i++) {
    const Request& r = _prof.req[i];
    JsonObject o = a.add<JsonObject>();
    char h[12];
    snprintf(h, sizeof h, "%lX", (unsigned long)r.tx);
    o["tx"] = h;
    int n = 0;
    for (int b = 0; b < r.qn; b++) n += snprintf(h + n, sizeof h - n, "%02X", r.q[b]);
    o["q"] = h;
    o["st"] = _rs[i].st == St::Ok ? "ok" : _rs[i].st == St::No ? "no" : "wait";
  }
  std::string s;
  serializeJson(d, s);
  return s;
}

bool Engine::command(const std::string& sub, const std::string& args, std::string& out) {
  if (sub == "set") {
    // everything that can fail or take long (signature ~ms) runs before the lock is taken
    Record r{};
    e2ee::crypto::Bytes text;
    {
      JsonDocument doc;
      if (args.empty() || deserializeJson(doc, args)) { out = "invalid args"; return false; }
      JsonObjectConst o = doc.as<JsonObjectConst>();
      const char *p = o["p"].as<const char*>(), *sig = o["sig"].as<const char*>();
      if (o.size() != 2 || !p || !sig || !e2ee::crypto::b64uDecode(p, text) ||
          !e2ee::crypto::b64uDecodeFixed(sig, r.sig, SIG_LEN)) {
        out = "invalid args";
        return false;
      }
    }
    if (text.empty() || text.size() > MAX_BYTES) { out = "invalid size"; return false; }
    if (!_p.verify(text.data(), text.size(), r.sig)) { out = "bad signature"; return false; }
    r.text.assign((const char*)text.data(), text.size());
    std::unique_ptr<Profile> np(new (std::nothrow) Profile());
    if (!np) { out = "out of memory"; return false; }
    if (const char* e = parse(r.text.data(), r.text.size(), *np)) { out = e; return false; }
    std::lock_guard<std::mutex> l(_m);
    memcpy(r.car, _car, CAR_LEN);  // zero = bound by the next VIN
    if (!_p.save(r)) { out = "storage error"; return false; }
    _rec = r;
    _prof = *np;
    _has = true;
    _gen++;
    resetLocked();
    char b[72];
    snprintf(b, sizeof b, "set %s rev %u", _prof.id, _prof.rev);
    out = b;
    return true;
  }
  if (sub == "clear") {
    erase();
    out = "cleared";
    return true;
  }
  std::lock_guard<std::mutex> l(_m);
  if (sub == "get") {
    out = _has ? describeLocked() : "{}";
    return true;
  }
  if (sub == "test") {
    if (!_has) { out = "no profile"; return false; }
    resetLocked();
    out = "testing";
    return true;
  }
  out = "usage: car set|get|test|clear";
  return false;
}

void Engine::drive() {
  std::lock_guard<std::mutex> l(_m);
  resetLocked();
}

void Engine::setCar(const uint8_t id[CAR_LEN]) {
  std::lock_guard<std::mutex> l(_m);
  memcpy(_car, id, CAR_LEN);
  if (!_has || !memcmp(_car, NO_CAR, CAR_LEN) || memcmp(_rec.car, NO_CAR, CAR_LEN)) return;
  Record r = _rec;
  memcpy(r.car, _car, CAR_LEN);
  if (_p.save(r)) _rec = r;  // not saved: tried again with the next VIN read
}

uint32_t Engine::generation() {
  std::lock_guard<std::mutex> l(_m);
  return _gen;
}

int Engine::answerIds(uint32_t* ids, int max) {
  std::lock_guard<std::mutex> l(_m);
  return idsLocked(true, ids, max);
}

int Engine::requestIds(uint32_t* ids, int max) {
  std::lock_guard<std::mutex> l(_m);
  return idsLocked(false, ids, max);
}

bool Engine::mustListen() {
  std::lock_guard<std::mutex> l(_m);
  return _has && !_listened && !otherLocked();
}

void Engine::listened(uint32_t gen, const uint32_t* used, int n) {
  std::lock_guard<std::mutex> l(_m);
  if (gen != _gen) return;  // another profile meanwhile: listen again for its ids
  for (int i = 0; i < _prof.nReq; i++)
    for (int k = 0; k < n; k++)
      if (_prof.req[i].tx == used[k]) _rs[i].st = St::No;
  _listened = true;
}

void Engine::suspend() {
  std::lock_guard<std::mutex> l(_m);
  for (int i = 0; i < _prof.nReq; i++) _rs[i].st = St::No;
  memset(_val, 0, sizeof _val);
}

int Engine::idsLocked(bool answers, uint32_t* ids, int max) const {
  int n = 0;
  for (int i = 0; _has && i < _prof.nReq; i++) {
    uint32_t id = answers ? _prof.req[i].rx : _prof.req[i].tx;
    bool dup = id > 0x7FF;
    for (int k = 0; k < n; k++) dup |= ids[k] == id;
    if (!dup && n < max) ids[n++] = id;
  }
  return n;
}

// token = generation (24 bit) | index
bool Engine::next(uint32_t now, bool standing, Request& r, uint32_t& token) {
  std::lock_guard<std::mutex> l(_m);
  if (!_has || !_listened || otherLocked() || (_askedAny && now - _lastAsk < GAP_MS)) return false;
  for (int i = 0; i < _prof.nReq; i++) {
    const ReqState& s = _rs[i];
    if (s.st == St::No || (s.asked && (int32_t)(now - s.next) < 0)) continue;
    if (s.st == St::Wait && !standing) continue;
    r = _prof.req[i];
    token = _gen << 8 | i;
    return true;
  }
  return false;
}

bool Engine::result(uint32_t token, const uint8_t* resp, int len, bool refused, uint32_t now) {
  std::lock_guard<std::mutex> l(_m);
  _lastAsk = now;
  _askedAny = true;
  int i = token & 0xFF;
  if (!_has || token >> 8 != (_gen & 0xFFFFFF) || i >= _prof.nReq) return false;
  const char* before = stateLocked();
  const Request& r = _prof.req[i];
  ReqState& s = _rs[i];
  if (s.st == St::No) return false;  // suspended meanwhile
  bool any = false;
  for (int k = r.first; len > 0 && k < r.first + r.n; k++) {
    char v[24];
    if (!decode(r, _prof.sig[k], resp, len, v)) continue;
    memcpy(_val[k].v, v, sizeof v);
    _val[k].ms = now;
    _val[k].set = any = true;
  }
  s.asked = true;
  if (any) {
    s.st = St::Ok;
    s.fail = 0;
    s.next = now + r.every * 1000UL;
  } else {
    bool ok = s.st == St::Ok;
    s.fail++;
    s.next = now + (ok ? r.every * 1000UL : RETRY_MS);
    if (s.fail >= (ok ? LOST : TRIES) || (refused && !ok)) s.st = St::No;
  }
  return strcmp(before, stateLocked()) != 0;
}

void Engine::obdJson(JsonObject o, uint32_t now) {
  std::lock_guard<std::mutex> l(_m);
  if (!_has || otherLocked()) return;
  JsonObject v;
  for (int i = 0; i < _prof.nReq; i++) {
    const Request& r = _prof.req[i];
    for (int k = r.first; k < r.first + r.n; k++) {
      if (!_val[k].set || now - _val[k].ms > (3UL * r.every + 2) * 1000UL) continue;
      if (v.isNull()) {
        JsonObject c = o["car"].to<JsonObject>();
        c["id"] = (const char*)_prof.id;  // const char*: copied
        v = c["v"].to<JsonObject>();
      }
      v[(const char*)_prof.sig[k].key] = (const char*)_val[k].v;  // copied: the document outlives the lock
    }
  }
}

void Engine::infoJson(JsonObject o) {
  std::lock_guard<std::mutex> l(_m);
  if (!_has) return;
  JsonObject c = o["car"].to<JsonObject>();
  c["id"] = (const char*)_prof.id;  // const char*: copied
  c["rev"] = _prof.rev;
  c["st"] = stateLocked();
  JsonArray a = c["ok"].to<JsonArray>();
  for (int i = 0; i < _prof.nReq; i++)
    for (int k = 0; _rs[i].st == St::Ok && k < _prof.req[i].n; k++) a.add((const char*)_prof.sig[_prof.req[i].first + k].key);
}

std::string Engine::summary() {
  std::lock_guard<std::mutex> l(_m);
  if (!_has) return "car profile: none";
  int n[3] = {0, 0, 0};
  for (int i = 0; i < _prof.nReq; i++) n[(int)_rs[i].st]++;
  char b[96];
  snprintf(b, sizeof b, "car profile: %s, questions %d working, %d waiting for a test, %d not answered", stateLocked(),
           n[1], n[0], n[2]);
  return b;
}

}  // namespace car
