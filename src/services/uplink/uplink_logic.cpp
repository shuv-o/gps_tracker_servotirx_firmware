// Rules of the known-Wi-Fi way to the server - see uplink_logic.h.
#include "services/uplink/uplink_logic.h"

#include <ArduinoJson.h>
#include <stdio.h>
#include <string.h>

namespace uplink {

const char* stateName(NetState s) {
  switch (s) {
    case NetState::New: return "new";
    case NetState::Ok: return "ok";
    case NetState::Unseen: return "unseen";
    case NetState::Password: return "password";
    case NetState::Failed: return "failed";
    case NetState::NoInternet: return "no_internet";
  }
  return "?";
}

bool Net::operator==(const Net& o) const { return !strcmp(ssid, o.ssid) && !strcmp(psk, o.psk); }

void Config::wipe() {
  volatile char* p = reinterpret_cast<volatile char*>(nets);
  for (size_t i = 0; i < sizeof nets; i++) p[i] = 0;
  set = on = false;
  n = 0;
  org[0] = 0;
}

// ---------------------------------------------------------------- settings
static bool keyIn(const char* k, const char* const* list, size_t n) {
  for (size_t i = 0; i < n; i++)
    if (!strcmp(k, list[i])) return true;
  return false;
}

static bool text(const char* s, size_t min, size_t max, bool ascii) {
  const size_t n = strlen(s);
  if (n < min || n > max) return false;
  for (size_t i = 0; i < n; i++) {
    const unsigned char c = (unsigned char)s[i];
    if (c < 0x20 || c == 0x7F || (ascii && c > 0x7E)) return false;
  }
  return true;
}

// One network; without "psk" the stored password of the same name in `old`.
static bool parseNet(JsonVariantConst e, const char* const* keys, size_t nKeys, const Config& old, Net& n, std::string& err) {
  if (!e.is<JsonObjectConst>()) { err = "a network must be an object"; return false; }
  for (JsonPairConst kv : e.as<JsonObjectConst>())
    if (!keyIn(kv.key().c_str(), keys, nKeys)) { err = "unknown setting"; return false; }
  const char* ssid = e["ssid"].as<const char*>();
  // an embedded NUL would cut the name short: compare with the real length
  if (!ssid || e["ssid"].as<JsonString>().size() != strlen(ssid) || !text(ssid, 1, SSID_CAP - 1, false)) {
    err = "network name must be 1-32 bytes";
    return false;
  }
  const char* psk = nullptr;
  if (e["psk"].isNull()) {
    for (size_t i = 0; i < old.n; i++)
      if (!strcmp(old.nets[i].ssid, ssid)) psk = old.nets[i].psk;
    if (!psk) { err = "a new network needs its password"; return false; }
  } else {
    psk = e["psk"].as<const char*>();
    // Open networks are refused: anyone can put up one with the same name.
    if (!psk || e["psk"].as<JsonString>().size() != strlen(psk) || !text(psk, 8, PSK_CAP - 1, true)) {
      err = "Wi-Fi password must be 8-63 characters";
      return false;
    }
  }
  snprintf(n.ssid, sizeof n.ssid, "%s", ssid);
  snprintf(n.psk, sizeof n.psk, "%s", psk);
  return true;
}

bool parseConfig(const char* json, size_t len, const Config& old, const char* org, Config& out, std::string& err) {
  out.wipe();
  JsonDocument d;
  if (deserializeJson(d, json, len) || !d.is<JsonObject>()) { err = "settings must be a JSON object"; return false; }
  static const char* const KEYS[] = {"v", "on", "nets"};
  static const char* const NET_KEYS[] = {"ssid", "psk"};
  for (JsonPairConst kv : d.as<JsonObjectConst>())
    if (!keyIn(kv.key().c_str(), KEYS, 3)) { err = "unknown setting"; return false; }
  if (!d["v"].isNull() && d["v"].as<int>() != 1) { err = "unsupported version"; return false; }
  if (!d["on"].is<bool>()) { err = "on must be true or false"; return false; }
  if (!d["nets"].is<JsonArrayConst>()) { err = "nets must be a list"; return false; }
  if (d["nets"].size() > MAX_NETS) { err = "at most 5 networks"; return false; }
  Config c;
  for (JsonVariantConst e : d["nets"].as<JsonArrayConst>()) {
    Net n;
    if (!parseNet(e, NET_KEYS, 2, old, n, err)) return false;
    for (size_t i = 0; i < c.n; i++)
      if (!strcmp(c.nets[i].ssid, n.ssid)) { err = "the same network twice"; return false; }
    c.nets[c.n++] = n;
  }
  c.on = d["on"].as<bool>();
  if (c.on && !c.n) { err = "add a network first"; return false; }
  c.set = true;
  snprintf(c.org, sizeof c.org, "%s", org);
  out = c;
  c.wipe();
  return true;
}

bool parseTry(const char* json, size_t len, const Config& saved, Net& out, std::string& err) {
  static const char* const KEYS[] = {"v", "ssid", "psk"};
  JsonDocument d;
  if (deserializeJson(d, json, len) || !d.is<JsonObject>()) { err = "settings must be a JSON object"; return false; }
  if (!d["v"].isNull() && d["v"].as<int>() != 1) { err = "unsupported version"; return false; }
  if (!parseNet(d.as<JsonVariantConst>(), KEYS, 3, Config(), out, err)) return false;
  bool known = false;
  for (size_t i = 0; i < saved.n; i++) known |= !strcmp(saved.nets[i].ssid, out.ssid);
  if (known || saved.n < MAX_NETS) return true;
  err = "at most 5 networks";
  return false;
}

size_t addNet(Config& c, const Net& n, const char* org) {
  if (!c.set || strcmp(c.org, org)) {
    c.wipe();
    snprintf(c.org, sizeof c.org, "%s", org);
  }
  size_t i = 0;
  while (i < c.n && strcmp(c.nets[i].ssid, n.ssid)) i++;
  if (i == c.n) {
    if (c.n == MAX_NETS) i = MAX_NETS - 1;  // refused by parseTry; never past the end
    else c.n++;
  }
  c.nets[i] = n;
  c.set = c.on = true;
  return i;
}

// Whole and valid UTF-8 without control characters: goes into JSON and back unchanged.
static bool goodName(const char* s) {
  if (!text(s, 1, SSID_CAP - 1, false)) return false;
  for (const unsigned char* p = (const unsigned char*)s; *p;) {
    const int more = *p < 0x80 ? 0 : *p >= 0xC2 && *p < 0xE0 ? 1 : (*p & 0xF0) == 0xE0 ? 2 : *p >= 0xF0 && *p < 0xF5 ? 3 : -1;
    if (more < 0) return false;
    if ((*p == 0xE0 && p[1] < 0xA0) || (*p == 0xED && p[1] > 0x9F) || (*p == 0xF0 && p[1] < 0x90) ||
        (*p == 0xF4 && p[1] > 0x8F)) return false;
    p++;
    for (int i = 0; i < more; i++, p++)
      if ((*p & 0xC0) != 0x80) return false;
  }
  return true;
}

void addSeen(Seen* list, size_t& n, const char* ssid, int rssi, Kind kind) {
  if (!goodName(ssid)) return;
  if (rssi > -1) rssi = -1;
  if (rssi < -127) rssi = -127;
  auto better = [](Kind k, int r, const Seen& o) {
    return (k == Kind::Psk) != (o.kind == Kind::Psk) ? k == Kind::Psk : r > o.rssi;
  };
  for (size_t i = 0; i < n; i++) {
    if (strcmp(list[i].ssid, ssid)) continue;
    if (!better(kind, rssi, list[i])) return;
    memmove(list + i, list + i + 1, (--n - i) * sizeof *list);  // put in again at its new place
    break;
  }
  size_t at = 0;
  while (at < n && !better(kind, rssi, list[at])) at++;  // usable ones first, then by signal
  if (at >= MAX_SEEN) return;
  if (n == MAX_SEEN) n--;
  memmove(list + at + 1, list + at, (n - at) * sizeof *list);
  n++;
  snprintf(list[at].ssid, sizeof list[at].ssid, "%s", ssid);
  list[at].rssi = (int8_t)rssi;
  list[at].kind = kind;
}

void seenJson(const Seen* list, size_t n, std::string& out) {
  out += '[';
  for (size_t i = 0; i < n; i++) {
    out += i ? ",{\"ssid\":" : "{\"ssid\":";
    jsonStr(out, list[i].ssid);
    out += ",\"rssi\":" + std::to_string((int)list[i].rssi);
    if (list[i].kind != Kind::Psk)
      out += list[i].kind == Kind::Open ? ",\"no\":\"open\"" : list[i].kind == Kind::Old ? ",\"no\":\"old\"" : ",\"no\":\"login\"";
    out += '}';
  }
  out += ']';
}

void jsonStr(std::string& o, const char* s) {
  o += '"';
  for (; *s; s++) {
    const unsigned char c = (unsigned char)*s;
    if (c == '"' || c == '\\') { o += '\\'; o += (char)c; }
    else if (c < 0x20) { char b[8]; snprintf(b, sizeof b, "\\u%04x", c); o += b; }
    else o += (char)c;
  }
  o += '"';
}

void configJson(const Config& c, bool secrets, const NetState* st, std::string& out) {
  out.reserve(512);  // no copies of the passwords left behind by growing
  out = c.on ? "{\"v\":1,\"on\":true,\"nets\":[" : "{\"v\":1,\"on\":false,\"nets\":[";
  for (size_t i = 0; i < c.n; i++) {
    out += i ? ",{\"ssid\":" : "{\"ssid\":";
    jsonStr(out, c.nets[i].ssid);
    if (secrets) { out += ",\"psk\":"; jsonStr(out, c.nets[i].psk); }
    else if (st) { out += ",\"st\":\""; out += stateName(st[i]); out += '"'; }
    out += '}';
  }
  out += "]}";
}

// ---------------------------------------------------------------- policy
uint32_t Policy::scanPauseS(uint8_t tries, bool driving, bool battery) {
  if (battery) return 900;
  uint32_t s = 15u << (tries < 5 ? tries : 5);
  const uint32_t max = driving ? 60 : 300;
  return s < max ? s : max;
}
uint32_t Policy::netPauseS(uint8_t fails) {
  uint32_t s = 120u << (fails > 1 ? (fails < 5 ? fails - 1 : 4) : 0);
  return s < 1800 ? s : 1800;
}
uint32_t Policy::trialPauseS(uint8_t tries) {
  uint32_t s = 600u << (tries < 3 ? tries : 3);
  return s < 3600 ? s : 3600;
}

void Policy::begin(uint32_t now) {
  *this = Policy();
  _downAt = _since = _nextScan = now;
}

void Policy::networks(size_t n, uint32_t now) {
  _n = n < MAX_NETS ? n : MAX_NETS;
  for (auto& p : _net) p = PerNet();
  _testing = _trying = _tryOn = false;
  _scans = 0;
  _nextScan = now;
  if (_st != St::Idle) idle(now, true);  // the network in use may be the one that was removed
}

void Policy::test(uint32_t now) {
  if (!_n) return;
  _testing = true;
  _testEnd = now + TEST_MS;
  for (auto& p : _net) p.tested = false, p.fails = 0;
  _scans = 0;
  _nextScan = now;
  if (_st == St::Joined && _wanted) _net[_pick].tested = _net[_pick].st == NetState::Ok;
}

void Policy::tryNew(uint32_t now) {
  if (_tryOn) idle(now, true);  // the one before is given up
  _net[CAND] = PerNet();
  _trying = true;
  _tryOn = false;
  _tryAt = now + TRY_DELAY_MS;
  _tryEnd = now + TRY_MS;
}

void Policy::tryDone(uint32_t now, NetState st) {
  _net[CAND].st = st;
  const bool on = _tryOn;
  _trying = _tryOn = false;
  if (on) idle(now, true);  // back to a saved network, if one is needed
}

void Policy::tryOk(uint32_t now, size_t slot, size_t n) {
  if (!tryJoined() || slot >= n || n > MAX_NETS) return;
  _n = n;
  _pick = slot;  // stays joined: it may be the way to the server from now on
  _net[slot] = PerNet();
  _net[slot].st = _net[CAND].st = NetState::Ok;
  _net[slot].tested = true;
  _trying = _tryOn = false;
  _serverFails = 0;
  _nextTrial = now + trialPauseS(_trials) * 1000u;
}

bool Policy::usable(size_t i, uint32_t now) const {
  const PerNet& p = _net[i];
  if (_testing && !p.tested) return true;
  if (!_wanted) return false;
  return !p.fails || passed(now, p.until);
}

const NetState* Policy::results(NetState (&out)[MAX_NETS]) const {
  for (size_t i = 0; i < MAX_NETS; i++) out[i] = _net[i].st;
  return out;
}

void Policy::idle(uint32_t now, bool soon) {
  _st = St::Idle;
  _since = now;
  _trial = false;
  _serverFails = 0;
  if (soon) _nextScan = now, _scans = 0;
}

bool Policy::step(const In& in) {
  const uint32_t now = in.now;
  if (in.mobile != _mobile) {
    _mobile = in.mobile;
    (_mobile ? _upAt : _downAt) = now;
    if (!_mobile && _trial) trialFailed(now);  // it did not last: back to the Wi-Fi at once
  }
  if (_testing && passed(now, _testEnd)) _testing = false;
  const bool was = _wanted;
  // joined: keep it until mobile data has proven itself; otherwise wait before looking
  if (_mobile) _wanted = _wanted && _st == St::Joined && !passed(now, _upAt + HOLD_MS);
  else _wanted = _wanted || passed(now, _downAt + AFTER_MS);
  if (_wanted && !was) _scans = 0, _nextScan = now;

  if (_trying && (!in.mayTry || passed(now, _tryEnd))) tryDone(now, NetState::Failed);
  if (_trying && !_tryOn && passed(now, _tryAt)) {
    _tryOn = true;
    _testing = false;
    if (_st != St::Idle) idle(now, true);
    _scans = 0;
    _nextScan = now + 1000;  // the radio leaves the network it is in first
    return false;
  }
  if (!_tryOn && (!in.allowed || !_n)) {
    if (_st != St::Idle) idle(now, true);
    return false;
  }
  switch (_st) {
    case St::Idle:
      if (!(_wanted || _testing || _tryOn) || in.radioBusy || !passed(now, _nextScan)) return false;
      _st = St::Scanning;
      _since = now;
      _nextScan = now + scanPauseS(_testing ? 0 : _scans, in.driving, in.battery && !_testing && !_tryOn) * 1000u;
      if (_scans < 8) _scans++;
      return true;
    case St::Scanning:
      if (now - _since > SCAN_MS) idle(now, false);
      return false;
    case St::Joining:
      if (now - _since > JOIN_MS) netFailed(now, NetState::Failed);
      return false;
    case St::Joined:
      if (_tryOn || _wanted || (_testing && !_net[_pick].tested)) return false;
      _trials = 0;
      idle(now, _testing);
      return false;
  }
  return false;
}

void Policy::scanFailed(uint32_t now) {
  if (_st != St::Scanning) return;
  idle(now, false);
  if (_tryOn) _nextScan = now + 2000;
}

void Policy::scanned(uint32_t now, const int* rssi) {
  if (_st != St::Scanning) return;
  if (_tryOn) {
    if (rssi[CAND] == 0 || rssi[CAND] < MIN_RSSI) {
      if (_scans >= TRY_LOOKS) return tryDone(now, NetState::Unseen);
      idle(now, false);
      _nextScan = now + 2000;
      return;
    }
    _pick = CAND;
    _st = St::Joining;
    _since = now;
    return;
  }
  int best = -1;
  for (size_t i = 0; i < _n; i++) {
    if (rssi[i] == 0 || rssi[i] < MIN_RSSI) {
      if (_testing && !_net[i].tested && _scans >= 2) {  // two looks: one passive scan misses some
        _net[i].tested = true;
        if (_net[i].st == NetState::New) _net[i].st = NetState::Unseen;
      }
      continue;
    }
    if (!usable(i, now)) continue;
    if (best < 0 || rssi[i] > rssi[best]) best = (int)i;
  }
  if (best < 0) {
    bool left = false;
    for (size_t i = 0; i < _n; i++) left |= !_net[i].tested;
    if (!left) _testing = false;
    idle(now, false);
    if (_testing) _nextScan = now + 2000;
    return;
  }
  _pick = (size_t)best;
  _st = St::Joining;
  _since = now;
}

void Policy::joined(uint32_t now) {
  if (_st != St::Joining) return;
  _st = St::Joined;
  _since = now;
  _serverFails = 0;
  _nextTrial = now + trialPauseS(_trials) * 1000u;
}

void Policy::netFailed(uint32_t now, NetState st) {
  if (_tryOn) return tryDone(now, st);
  PerNet& p = _net[_pick];
  p.st = st;
  p.tested = true;
  if (p.fails < 250) p.fails++;
  p.until = now + netPauseS(p.fails) * 1000u;
  idle(now, _testing);  // checking: the next one at once
  if (!_testing) _nextScan = now + 5000;  // maybe another saved network is here
}

void Policy::joinFailed(uint32_t now, bool password) {
  if (_st == St::Joining) netFailed(now, password ? NetState::Password : NetState::Failed);
}

void Policy::lost(uint32_t now) {
  if (_st == St::Joining) joinFailed(now, false);
  else if (_st == St::Joined) _tryOn ? tryDone(now, NetState::Failed) : idle(now, true);
}

void Policy::serverUp(uint32_t now) {
  if (_st != St::Joined || _tryOn) return;  // a tried network ends with tryOk
  PerNet& p = _net[_pick];
  p = PerNet();
  p.st = NetState::Ok;
  p.tested = true;
  _serverFails = 0;
  _nextTrial = now + trialPauseS(_trials) * 1000u;
}

void Policy::serverFailed(uint32_t now) {
  if (_st != St::Joined) return;
  if (++_serverFails < (_tryOn ? 2 : checkOnly() ? 1 : SERVER_TRIES)) return;
  netFailed(now, NetState::NoInternet);
}

bool Policy::trialDue(uint32_t now, bool lte) const { return useWifi() && lte && passed(now, _nextTrial); }

void Policy::trialStart(uint32_t now) {
  _trial = true;
  _trialEnd = now + TRIAL_MS;
}

void Policy::trialFailed(uint32_t now) {
  _trial = false;
  if (_trials < 8) _trials++;
  _nextTrial = now + trialPauseS(_trials) * 1000u;
}

}  // namespace uplink
