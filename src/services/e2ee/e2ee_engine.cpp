// E2EE tracker engine - see e2ee_engine.h for the business rules. Mirrors the TRACKER
// role of tools/virtual_tracker.py in the web portal repo.
#include "services/e2ee/e2ee_engine.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "services/cmd_class.h"

namespace e2ee {

using namespace crypto;
using namespace proto;
typedef std::lock_guard<std::recursive_mutex> Guard;

static const uint8_t ID_VER = 1, PIN_VER = 1, DEK_VER = 1;

std::string base32(const uint8_t* p, size_t n) {
  static const char A[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZ234567";
  std::string s;
  uint32_t buf = 0;
  int bits = 0;
  for (size_t i = 0; i < n; i++) {
    buf = (buf << 8) | p[i];
    bits += 8;
    while (bits >= 5) {
      s += A[(buf >> (bits - 5)) & 31];
      bits -= 5;
    }
  }
  if (bits) s += A[(buf << (5 - bits)) & 31];
  return s;
}

static bool isImei(const std::string& s) {
  if (s.size() != 15) return false;
  for (char c : s)
    if (c < '0' || c > '9') return false;
  return true;
}

static void idHash(const std::string& id, uint8_t h[8]) {
  uint8_t d[32];
  sha256((const uint8_t*)id.data(), id.size(), d);
  memcpy(h, d, 8);
}

void Engine::logf(int lvl, const char* fmt, ...) {
  char b[200];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(b, sizeof b, fmt, ap);
  va_end(ap);
  _p.log(lvl, b);
}

// ------------------------------------------------------------------ identity
bool Engine::createIdentity() {
  rec::Identity id{};
  KeyPair dk, ds;
  bool ok = generateKeyPair(dk) && generateKeyPair(ds);
  if (ok) {
    id.ver = ID_VER;
    memcpy(id.dk, dk.d, 32);
    memcpy(id.ds, ds.d, 32);
    randomBytes(id.pc, sizeof id.pc);
    ok = _p.save("id", &id, sizeof id) && _p.save("id2", &id, sizeof id);
    memcpy(_dkPub, dk.pub, 65);
    memcpy(_dsPub, ds.pub, 65);
  }
  dk.wipe();
  ds.wipe();
  wipe(&id, sizeof id);
  if (ok) logf(3, "device identity created (DK, DS, pairing code)");
  else logf(1, "cannot create/store device identity");
  return ok;
}

// Private material is only read for the operation that needs it; callers wipe.
bool Engine::loadIdentity(KeyPair* dk, KeyPair* ds, uint8_t* pc) {
  rec::Identity id;
  bool ok = (_p.load("id", &id, sizeof id) && id.ver == ID_VER) ||
            (_p.load("id2", &id, sizeof id) && id.ver == ID_VER);
  KeyPair a, b;
  ok = ok && keyPairFromScalar(id.dk, a) && keyPairFromScalar(id.ds, b);
  if (ok) {
    if (dk) *dk = a;
    if (ds) *ds = b;
    if (pc) memcpy(pc, id.pc, 16);
  }
  a.wipe();
  b.wipe();
  wipe(&id, sizeof id);
  return ok;
}

// Two copies since 1.8.4 (flash can be damaged by a supply collapse while writing): the one
// that still reads repairs the other. Trackers from before get their second copy here.
void Engine::repairIdentity() {
  rec::Identity a, b;
  const bool okA = _p.load("id", &a, sizeof a) && a.ver == ID_VER;
  const bool okB = _p.load("id2", &b, sizeof b) && b.ver == ID_VER;
  if (okA && (!okB || memcmp(&a, &b, sizeof a))) {
    if (!_p.save("id2", &a, sizeof a)) logf(1, "device identity: second copy not stored");
  } else if (!okA && okB) {
    logf(1, "device identity damaged - restored from its second copy");
    _p.save("id", &b, sizeof b);
  }
  wipe(&a, sizeof a);
  wipe(&b, sizeof b);
}

bool Engine::begin() {
  Guard g(_mtx);
  KeyPair dk, ds;
  repairIdentity();
  if (loadIdentity(&dk, &ds, nullptr)) {
    memcpy(_dkPub, dk.pub, 65);
    memcpy(_dsPub, ds.pub, 65);
    dk.wipe();
    ds.wipe();
  } else {
    // Never replace the identity of a paired tracker: the owner's keys and the printed label
    // belong to the old one. Unreadable now may be readable at the next start; car data is
    // withheld meanwhile. Only `e2ee factory-reset confirm` (USB) gives it a new one.
    if (_p.load("pin", &_pin, sizeof _pin) && _pin.ver == PIN_VER) {
      memset(&_pin, 0, sizeof _pin);
      logf(1, "device identity unreadable on a paired tracker - keys kept as they are, no new identity");
      return false;
    }
    memset(&_pin, 0, sizeof _pin);
    if (!createIdentity()) return false;
  }
  char imei[20] = "";
  if (_p.load("imei", imei, sizeof imei)) {
    imei[19] = 0;
    _imei = imei;
  }
  _paired = _p.load("pin", &_pin, sizeof _pin) && _pin.ver == PIN_VER;
  if (!_paired) memset(&_pin, 0, sizeof _pin);
  _pinImei = _paired ? std::string(_pin.imei) : std::string();
  // replay ring
  memset(_seen, 0, sizeof _seen);
  _seenN = 0;
  if (_p.load("seen_n", &_seenN, sizeof _seenN)) {
    for (int k = 0; k < SEEN_IDS / SEEN_CHUNK; k++) {
      char key[8];
      snprintf(key, sizeof key, "seen%d", k);
      _p.load(key, _seen[k * SEEN_CHUNK], SEEN_CHUNK * 8);
    }
  }
  if (!_p.load("cmd_ts", &_cmdTs, sizeof _cmdTs)) _cmdTs = 0;
  // pairing attempts: the count survives reboots, the window restarts at boot
  if (!_p.load("patt", &_pairCount, sizeof _pairCount)) _pairCount = 0;
  _pairWinStart = _p.uptimeS();
  // DEKs of the previous run: re-announce those the offline buffer may still reference
  if (!_p.load("deks", &_deks, sizeof _deks) || _deks.ver != DEK_VER) memset(&_deks, 0, sizeof _deks);
  _deks.ver = DEK_VER;
  _cur = -1;
  _gen = 0;
  for (auto& d : _deks.r)
    if (d.used && d.gen >= _gen) _gen = d.gen + 1;
  if (_p.bufferEmpty() || !_paired) {
    bool any = false;
    for (auto& d : _deks.r) any |= d.used;
    if (any) {
      wipe(&_deks, sizeof _deks);
      _deks.ver = DEK_VER;
      saveDeks();
    }
  } else {
    for (auto& d : _deks.r)
      if (d.used && !strcmp(d.grp, _pin.grp) && d.epoch == _pin.epoch) announce(d);
  }
  _needRotate = _paired;
  _ready = true;
  logf(3, "e2ee %s", _paired ? "paired" : "not paired - car data withheld until pairing");
  return true;
}

void Engine::setImei(const std::string& imei) {
  Guard g(_mtx);
  if (!isImei(imei) || imei == _imei) return;
  _imei = imei;
  char b[20] = "";
  strncpy(b, imei.c_str(), sizeof b - 1);
  _p.save("imei", b, sizeof b);
  if (_paired && imei != _pinImei) logf(1, "modem IMEI differs from the IMEI paired with - re-pairing needed");
}

const std::string& Engine::cryptoImei() { return _paired ? _pinImei : _imei; }

bool Engine::paired() {
  Guard g(_mtx);
  return _paired;
}

// ------------------------------------------------------------------ local link (§14)
bool Engine::localPins(local::Pins& out) {
  Guard g(_mtx);
  out = local::Pins();
  if (!_ready || !_paired) return true;  // valid answer: not paired
  out.paired = true;
  out.imei = _pinImei;
  out.grp = _pin.grp;
  out.epoch = _pin.epoch;
  out.osv = _pin.osv;
  memcpy(out.gks, _pin.gks, 65);
  memcpy(out.os, _pin.os, 65);
  return true;
}

bool Engine::signDs(const uint8_t* msg, size_t len, uint8_t sig[64]) {
  Guard g(_mtx);
  KeyPair ds;
  if (!_ready || !loadIdentity(nullptr, &ds, nullptr)) return false;
  bool ok = crypto::sign(ds.d, msg, len, sig);
  ds.wipe();
  return ok;
}

// ------------------------------------------------------------------ DEKs (§7.1)
void Engine::saveDeks() { _p.save("deks", &_deks, sizeof _deks); }

bool Engine::announce(const rec::Dek& d) {
  KeyPair ds;
  if (!loadIdentity(nullptr, &ds, nullptr)) return false;
  KeyAnnouncement ka;
  bool ok = makeKeyAnnouncement(cryptoImei(), d.grp, d.epoch, _pin.gke, d.dek, d.kid, _p.now(), ds, ka);
  ds.wipe();
  if (!ok) { logf(1, "key announcement failed"); return false; }
  _p.publish("keyx", keyxJson(cryptoImei(), ka), 1, true, true);
  _p.count(Ctr::Keyx);
  return true;
}

bool Engine::rotate() {
  if (!_paired || cryptoImei().empty()) return false;
  int slot = -1;
  for (int i = 0; i < KEPT_DEKS; i++)
    if (!_deks.r[i].used) { slot = i; break; }
  if (slot < 0) {  // evict the oldest non-current DEK
    for (int i = 0; i < KEPT_DEKS; i++)
      if (i != _cur && (slot < 0 || _deks.r[i].gen < _deks.r[slot].gen)) slot = i;
  }
  rec::Dek d{};
  d.used = 1;
  randomBytes(d.dek, 32);
  randomBytes(d.kid, 8);
  strlcpy(d.grp, _pin.grp, sizeof d.grp);
  d.epoch = _pin.epoch;
  d.gen = _gen++;
  if (!announce(d)) { wipe(&d, sizeof d); return false; }
  wipe(&_deks.r[slot], sizeof(rec::Dek));
  _deks.r[slot] = d;
  wipe(&d, sizeof d);
  _cur = slot;
  _dekBornS = _p.uptimeS();
  _needRotate = false;
  saveDeks();
  logf(3, "new DEK announced (epoch %llu)", (unsigned long long)_pin.epoch);
  return true;
}

bool Engine::dekDue() {
  return _needRotate || _cur < 0 || _deks.r[_cur].seq >= DEK_MAX_MSGS || _p.uptimeS() - _dekBornS >= DEK_MAX_AGE_S;
}

bool Engine::seal(const char* type, const char* payload, size_t len, uint8_t qos, bool retain, bool persist) {
  Guard g(_mtx);
  if (!_ready || !_paired) { _p.count(Ctr::Withheld); return false; }
  if (len > maxPlaintext(type)) {
    logf(2, "%s payload too large to seal (%u B)", type, (unsigned)len);
    _p.count(Ctr::Withheld);
    return false;
  }
  if (dekDue() && !rotate()) { _p.count(Ctr::Withheld); return false; }
  rec::Dek& d = _deks.r[_cur];
  d.seq++;
  std::string env;
  if (!sealEnvelope(d.dek, cryptoImei(), type, d.kid, d.seq, payload, len, env)) {
    _p.count(Ctr::Withheld);
    return false;
  }
  if (d.seq % 1024 == 0) saveDeks();  // sequence checkpoint
  std::string topic = std::string("e2e/") + type;
  bool ok = _p.publish(topic.c_str(), env, qos, retain, persist);
  if (ok) _p.count(Ctr::Sealed);
  return ok;
}

void Engine::tick() {
  Guard g(_mtx);
  if (!_ready) return;
  if (_paired && dekDue()) rotate();
  bool old = false;
  for (int i = 0; i < KEPT_DEKS; i++) old |= _deks.r[i].used && i != _cur;
  if (old && _p.bufferEmpty()) {  // offline buffer flushed: old DEKs are no longer needed
    for (int i = 0; i < KEPT_DEKS; i++)
      if (i != _cur) wipe(&_deks.r[i], sizeof(rec::Dek));
    saveDeks();
  }
}

// ------------------------------------------------------------------ pairing (§4)
const char* Engine::onPair(const char* json, size_t len, std::string* respOut) {
  const char* err = nullptr;
  {
    Guard g(_mtx);
    if (!_ready) return "not ready";
    if (_paired) return "already paired";
    uint32_t up = _p.uptimeS();
    if (up - _pairWinStart >= PAIR_WINDOW_S) { _pairWinStart = up; _pairCount = 0; }
    if (_pairCount >= (uint32_t)PAIR_MAX_ATTEMPTS) { _p.count(Ctr::PairFail); return "rate limited"; }
    _pairCount++;
    _p.save("patt", &_pairCount, sizeof _pairCount);
    if (!isImei(_imei)) { _p.count(Ctr::PairFail); return "imei unknown"; }

    JsonDocument doc;
    PairRequest r;
    if (deserializeJson(doc, json, len)) err = "json";
    else err = parsePairRequest(doc.as<JsonVariantConst>(), r);
    if (err) { _p.count(Ctr::PairFail); return err; }

    KeyPair dk, ds;
    uint8_t pc[16], pk[32];
    if (!loadIdentity(&dk, &ds, pc)) { _p.count(Ctr::PairFail); return "identity"; }
    err = checkPairRequest(r, _imei, pc, sizeof pc, dk.pub, ds.pub, pk);
    wipe(pc, sizeof pc);
    dk.wipe();
    if (err) { ds.wipe(); _p.count(Ctr::PairFail); return err; }

    rec::Pin pin{};
    pin.ver = PIN_VER;
    strncpy(pin.imei, _imei.c_str(), sizeof pin.imei - 1);
    strncpy(pin.org, r.org.c_str(), sizeof pin.org - 1);
    strncpy(pin.grp, r.bundle.grp.c_str(), sizeof pin.grp - 1);
    memcpy(pin.os, r.osPub, 65);
    memcpy(pin.gke, r.bundle.gke, 65);
    memcpy(pin.gks, r.bundle.gks, 65);
    pin.epoch = r.bundle.epoch;
    pin.osv = r.osv;  // pinned org key version: later osrotate must be newer (§6.5)
    std::string resp;
    bool ok = _p.save("pin", &pin, sizeof pin) &&
              buildPairResponse(pk, ds, _imei, r.nc, r.bundle.sig, nullptr, resp);
    wipe(pk, sizeof pk);
    ds.wipe();
    if (!ok) { _p.count(Ctr::PairFail); return "storage"; }
    forgetEpochs();  // a new start proven by the label code; its groups may count from 1 again
    _pin = pin;
    _pinImei = _imei;
    _paired = true;
    _needRotate = true;
    _cur = -1;
    _pairCount = 0;
    _p.save("patt", &_pairCount, sizeof _pairCount);
    _p.publish("pair/resp", resp, 1, false, true);
    if (respOut) *respOut = resp;
    _p.count(Ctr::PairOk);
    logf(3, "PAIRED (group epoch %llu)", (unsigned long long)pin.epoch);
  }
  _p.stateChanged(true);  // privacy on, info published (may already announce the DEK)
  Guard g(_mtx);
  if (_needRotate) rotate();
  return nullptr;
}

// ------------------------------------------------------------------ keyupdate (§6.2)
// Signed bundles stay valid for ever, so the server could bring back the keys of a member who
// was removed by moving the tracker to another group and back with an old bundle.
static bool loadEpochs(Platform& p, rec::Epochs& e) {
  if (p.load("eps", &e, sizeof e) && e.ver == 1) return true;
  memset(&e, 0, sizeof e);
  e.ver = 1;
  return false;
}
void Engine::forgetEpochs() {
  if (_p.remove("eps")) return;
  rec::Epochs none{};
  _p.save("eps", &none, sizeof none);
}
bool Engine::epochOld(const std::string& grp, uint64_t epoch) {
  rec::Epochs e;
  loadEpochs(_p, e);
  uint8_t h[8];
  idHash(grp, h);
  for (auto& x : e.g)
    if (x.epoch && !memcmp(x.grp, h, 8)) return epoch < x.epoch;
  return false;
}
void Engine::noteEpoch(const std::string& grp, uint64_t epoch) {
  rec::Epochs e;
  loadEpochs(_p, e);
  uint8_t h[8];
  idHash(grp, h);
  constexpr int N = sizeof e.g / sizeof e.g[0];
  int at = 0;
  while (at < N - 1 && (!e.g[at].epoch || memcmp(e.g[at].grp, h, 8))) at++;  // its place, else the oldest
  if (e.g[at].epoch && !memcmp(e.g[at].grp, h, 8) && e.g[at].epoch > epoch) epoch = e.g[at].epoch;
  for (; at > 0; at--) e.g[at] = e.g[at - 1];
  memcpy(e.g[0].grp, h, 8);
  e.g[0].epoch = epoch;
  if (!_p.save("eps", &e, sizeof e)) logf(1, "group epochs not saved");
}

const char* Engine::onKeyUpdate(const char* bundleJson, std::string& out) {
  {
    Guard g(_mtx);
    const char* err = nullptr;
    Bundle b;
    JsonDocument doc;
    if (!_paired) err = "not paired";
    else if (deserializeJson(doc, bundleJson)) err = "bundle json";
    else err = parseBundle(doc.as<JsonVariantConst>(), b);
    if (!err && b.org != _pin.org) err = "bundle for another organization";
    if (!err && !verifyBundle(b, _pin.os)) err = "bundle signature";
    bool sameGroup = !err && b.grp == _pin.grp;
    if (!err && sameGroup && b.epoch <= _pin.epoch) err = "epoch not newer (rollback refused)";
    if (!err && !sameGroup && epochOld(b.grp, b.epoch)) err = "older epoch of a known group (rollback refused)";
    if (err) {
      _p.count(Ctr::BundleRej);
      out = err;
      return err;
    }
    rec::Pin pin = _pin;
    if (sameGroup) {
      memcpy(pin.prevGks, _pin.gks, 65);
      pin.prevEpoch = _pin.epoch;
      pin.hasPrev = 1;
    } else {
      memset(pin.prevGks, 0, 65);
      pin.prevEpoch = 0;
      pin.hasPrev = 0;
      memset(pin.grp, 0, sizeof pin.grp);
      strncpy(pin.grp, b.grp.c_str(), sizeof pin.grp - 1);
    }
    memcpy(pin.gke, b.gke, 65);
    memcpy(pin.gks, b.gks, 65);
    pin.epoch = b.epoch;
    noteEpoch(_pin.grp, _pin.epoch);  // the one it leaves too: older firmware kept no record
    noteEpoch(b.grp, b.epoch);
    if (!_p.save("pin", &pin, sizeof pin)) { out = "storage"; return "storage"; }
    _pin = pin;
    _needRotate = true;
    _p.count(Ctr::BundleOk);
    out = "epoch " + std::to_string((unsigned long long)b.epoch);
    logf(3, "keyupdate accepted: %s group, epoch %llu", sameGroup ? "same" : "new", (unsigned long long)b.epoch);
  }
  _p.stateChanged(true);
  Guard g(_mtx);
  if (_needRotate) rotate();
  return nullptr;
}

// ------------------------------------------------------------------ OS rotation (§6.3)
const char* Engine::onOsRotate(const char* json, std::string& out) {
  Guard g(_mtx);
  const char* err = nullptr;
  OsRotate r;
  JsonDocument doc;
  if (!_paired) err = "not paired";
  else if (deserializeJson(doc, json)) err = "json";
  else err = parseOsRotate(doc.as<JsonVariantConst>(), r);
  if (!err && r.org != _pin.org) err = "another organization";
  if (!err && r.osv <= _pin.osv) err = "version not newer";
  if (!err && !verifyOsRotate(r, _pin.os)) err = "rotation signature";
  if (err) { _p.count(Ctr::BundleRej); out = err; return err; }
  rec::Pin pin = _pin;
  memcpy(pin.os, r.osPub, 65);
  pin.osv = r.osv;
  if (!_p.save("pin", &pin, sizeof pin)) { out = "storage"; return "storage"; }
  _pin = pin;
  out = "org key version " + std::to_string((unsigned long long)r.osv);
  logf(3, "org signing key rotated to version %llu", (unsigned long long)r.osv);
  return nullptr;
}

// ------------------------------------------------------------------ commands (§8)
bool Engine::seen(const uint8_t h[8]) {
  uint32_t n = _seenN < (uint32_t)SEEN_IDS ? _seenN : SEEN_IDS;
  for (uint32_t i = 0; i < n; i++)
    if (!memcmp(_seen[i], h, 8)) return true;
  return false;
}

void Engine::remember(const uint8_t h[8]) {
  uint32_t slot = _seenN % SEEN_IDS;
  memcpy(_seen[slot], h, 8);
  _seenN++;
  char key[8];
  int k = slot / SEEN_CHUNK;
  snprintf(key, sizeof key, "seen%d", k);
  _p.save(key, _seen[k * SEEN_CHUNK], SEEN_CHUNK * 8);
  _p.save("seen_n", &_seenN, sizeof _seenN);
}

const char* Engine::onCmdEnvelope(const char* json, size_t len, const CmdExec& exec) {
  CmdPlain p;
  bool orgSigner = false;
  {
    Guard g(_mtx);
    const char* err = nullptr;
    CmdEnvelope env;
    JsonDocument doc;
    if (!_paired) err = "not paired";
    else if (deserializeJson(doc, json, len)) err = "json";
    else err = parseCmdEnvelope(doc.as<JsonVariantConst>(), env);
    if (!err && env.imei != _pinImei) err = "imei mismatch";
    if (!err) {
      orgSigner = env.signer == "org";
      bool sigOk = orgSigner ? verifyCmdEnvelope(env, _pin.os)
                             : ((env.epoch == _pin.epoch && verifyCmdEnvelope(env, _pin.gks)) ||
                                (_pin.hasPrev && env.epoch == _pin.prevEpoch && verifyCmdEnvelope(env, _pin.prevGks)));
      if (!sigOk) err = "signature";
    }
    if (!err) {
      KeyPair dk;
      Bytes plain;
      if (!loadIdentity(&dk, nullptr, nullptr)) err = "identity";
      else if (!unwrapCmd(env, dk, plain)) err = "unwrap";
      dk.wipe();
      if (!err) err = parseCmdPlain(plain, p);
      wipe(plain);
      if (!err && p.id != env.id) err = "id mismatch";
    }
    if (!err) {
      uint64_t now = _p.now();
      if (now) err = checkCmdWindow(p, now);
      else if (p.exp < p.ts || p.exp - p.ts > CMD_MAX_TTL_S) err = "validity too long";  // clock unknown
      else if (p.exp < _cmdTs) err = "expired";  // older than a command that was already carried out
    }
    uint8_t h[8] = {0};
    if (!err) {
      idHash(p.id, h);
      if (seen(h)) err = "replayed";
    }
    if (err) {
      _p.count(Ctr::CmdRej);
      logf(2, "e2e command rejected: %s", err);
      return err;
    }
    remember(h);  // before execution: a crash while executing must not allow a replay
    if (_p.now() && p.ts > _cmdTs) {  // checked against a real clock
      _cmdTs = p.ts;
      _p.save("cmd_ts", &_cmdTs, sizeof _cmdTs);
    }
  }
  // class check + execution outside the lock (commands may block, e.g. OTA)
  cmdclass::Cls cls = cmdclass::classify(p.cmd.c_str());
  bool allowed = cmdclass::allowedE2e(cls, orgSigner);
  std::string out;
  bool ok = false;
  if (!allowed) out = std::string("refused: ") + cmdclass::name(cls) + " command needs signer org";
  else ok = exec(p.id, p.cmd, p.args, out);
  if (out.size() > MAX_CMD_OUT) out.resize(MAX_CMD_OUT);
  _p.count(allowed ? Ctr::CmdOk : Ctr::CmdRej);
  JsonDocument r;
  r["id"] = p.id;
  r["cmd"] = p.cmd;
  r["ok"] = ok;
  r["out"] = out;
  r["ts"] = _p.now();
  std::string s;
  serializeJson(r, s);
  seal("cmdresp", s.data(), s.size(), 1, false, true);
  wipe(s);
  wipe(out);
  wipe(p.cmd);
  wipe(p.args);
  return allowed ? nullptr : "signer not allowed for this command";
}

// ------------------------------------------------------------------ state / console
void Engine::infoJson(JsonObject o) {
  Guard g(_mtx);
  o["v"] = VERSION;
  o["dk"] = b64u(_dkPub, 65);
  o["ds"] = b64u(_dsPub, 65);
  o["paired"] = _paired;
  o["grp"] = _paired ? _pin.grp : "";
  o["ep"] = _paired ? _pin.epoch : 0;
  // pinned org signing key version: lets the portal re-send missed rotations (§6.5)
  o["osv"] = _paired ? _pin.osv : 0;
}

bool Engine::pairingCode(std::string& out) {
  Guard g(_mtx);
  uint8_t pc[16];
  if (!isImei(_imei) || !loadIdentity(nullptr, nullptr, pc)) return false;
  std::string b = base32(pc, sizeof pc);
  wipe(pc, sizeof pc);
  out = "SVX1:" + _imei + ":" + b;
  wipe(b);
  return true;
}

bool Engine::claimKey(uint8_t pk[32], std::string& imei) {
  Guard g(_mtx);
  uint8_t pc[16];
  if (!_ready || _paired || !isImei(_imei) || !loadIdentity(nullptr, nullptr, pc)) return false;
  pairingKey(pc, sizeof pc, _imei, pk);
  wipe(pc, sizeof pc);
  imei = _imei;
  return true;
}

std::string Engine::describe() {
  Guard g(_mtx);
  char b[256];
  std::string s;
  snprintf(b, sizeof b, "E2EE v%d  %s  imei %s\n", VERSION, _paired ? "PAIRED" : "not paired",
           _imei.empty() ? "(unknown)" : _imei.c_str());
  s += b;
  s += "  DK " + b64u(_dkPub, 65) + "\n  DS " + b64u(_dsPub, 65) + "\n";
  if (_paired) {
    snprintf(b, sizeof b, "  org %s\n  group %s epoch %llu%s  org key v%llu\n", _pin.org, _pin.grp,
             (unsigned long long)_pin.epoch, _pin.hasPrev ? " (+previous)" : "", (unsigned long long)_pin.osv);
    s += b;
    s += "  os_pub " + b64u(_pin.os, 65) + "\n";
    if (_cur >= 0) {
      snprintf(b, sizeof b, "  DEK kid %s seq %llu age %lu s\n", b64u(_deks.r[_cur].kid, 8).c_str(),
               (unsigned long long)_deks.r[_cur].seq, (unsigned long)(_p.uptimeS() - _dekBornS));
      s += b;
    } else {
      s += "  DEK not announced yet\n";
    }
  }
  snprintf(b, sizeof b, "  kept DEKs %d  commands seen %lu  pairing attempts %lu/%d per hour\n", testKeptDeks(),
           (unsigned long)_seenN, (unsigned long)_pairCount, PAIR_MAX_ATTEMPTS);
  s += b;
  return s;
}

void Engine::wipeState() {
  wipe(&_deks, sizeof _deks);
  _deks.ver = DEK_VER;
  wipe(&_pin, sizeof _pin);
  memset(_seen, 0, sizeof _seen);
  _seenN = 0;
  _cmdTs = 0;
  _pairCount = 0;
  _cur = -1;
  _paired = false;
  _needRotate = false;
  _pinImei.clear();
}

std::string Engine::pinnedOrg() {
  Guard g(_mtx);
  return _paired ? std::string(_pin.org) : std::string();
}

bool Engine::factoryReset() {
  bool ok;
  {
    Guard g(_mtx);
    _p.eraseAll();
    wipeState();
    ok = createIdentity();
    if (!_imei.empty()) {
      char b[20] = "";
      strncpy(b, _imei.c_str(), sizeof b - 1);
      _p.save("imei", b, sizeof b);
    }
    logf(2, "E2EE factory reset: keys, pins and DEKs erased, new identity %s", ok ? "created" : "FAILED");
  }
  _p.stateChanged(false);
  return ok;
}

bool Engine::release(const char* id, std::string& err, bool byGroup) {
  {
    Guard g(_mtx);
    if (!id || !*id || strlen(id) >= sizeof _pin.org) { err = "args"; return false; }
    if (!_paired) { err = "unpaired"; return false; }
    // constant-time compare is not needed (both ids are public); exact match is
    if (strcmp(byGroup ? _pin.grp : _pin.org, id) != 0) { err = byGroup ? "grp" : "org"; return false; }
    // only the owner's records; "id" (DK, DS, PC) and "imei" stay - the label stays valid
    forgetEpochs();
    for (const char* key : {"pin", "deks", "patt"}) {
      if (!_p.remove(key)) {
        // platform without remove(): an all-zero record fails its version check at boot
        static const uint8_t zero[sizeof(rec::Deks) > sizeof(rec::Pin) ? sizeof(rec::Deks) : sizeof(rec::Pin)] = {0};
        size_t n = !strcmp(key, "pin") ? sizeof(rec::Pin) : !strcmp(key, "deks") ? sizeof(rec::Deks) : sizeof _pairCount;
        _p.save(key, zero, n);
      }
    }
    wipe(&_deks, sizeof _deks);
    _deks.ver = DEK_VER;
    wipe(&_pin, sizeof _pin);
    _pairCount = 0;
    _cur = -1;
    _paired = false;
    _needRotate = false;
    _pinImei.clear();
    logf(2, "E2EE released by the server: owner forgotten, identity kept (same pairing code)");
  }
  _p.stateChanged(false);
  return true;
}

void Engine::testSetSeq(uint64_t s) {
  Guard g(_mtx);
  if (_cur >= 0) _deks.r[_cur].seq = s;
}

bool Engine::testCurrentDek(uint8_t dek[32], uint8_t kid[8]) {
  Guard g(_mtx);
  if (_cur < 0) return false;
  memcpy(dek, _deks.r[_cur].dek, 32);
  memcpy(kid, _deks.r[_cur].kid, 8);
  return true;
}

int Engine::testKeptDeks() {
  Guard g(_mtx);
  int n = 0;
  for (auto& d : _deks.r) n += d.used;
  return n;
}

}  // namespace e2ee
