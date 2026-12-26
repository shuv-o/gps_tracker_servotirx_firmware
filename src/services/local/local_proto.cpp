// Local link protocol core - see local_proto.h and web portal docs/E2EE_PROTOCOL.md §14.
#include "services/local/local_proto.h"

#include <string.h>

namespace local {

namespace c = e2ee::crypto;

static const char* L_HELLO = "svx-local-hello-v1";
static const char* L_AUTH = "svx-local-auth-v1";
static const char* L_KEYS = "svx-local-keys-v1";
static const char* L_FRAME = "svx-local-frame-v1";
static const char* L_ADV = "svx-local-adv-v1";
static const char* L_CLAIM = "svx-local-claim-v1";

const char* roleName(Role r) {
  switch (r) {
    case Role::Member: return "member";
    case Role::Admin: return "admin";
    default: return "none";
  }
}

// ---------------------------------------------------------------- frames

bool FrameReader::push(const uint8_t* p, size_t n) {
  if (_bad) return false;
  // never hold more than one maximal frame plus its header
  if (_buf.size() + n > MAX_FRAME + 2 + MAX_FRAME) {
    _bad = true;
    return false;
  }
  _buf.insert(_buf.end(), p, p + n);
  if (_buf.size() >= 2) {
    size_t len = ((size_t)_buf[0] << 8) | _buf[1];
    if (len == 0 || len > MAX_FRAME) {
      _bad = true;
      return false;
    }
  }
  return true;
}

bool FrameReader::next(Bytes& body) {
  if (_bad || _buf.size() < 2) return false;
  size_t len = ((size_t)_buf[0] << 8) | _buf[1];
  if (len == 0 || len > MAX_FRAME) {
    _bad = true;
    return false;
  }
  if (_buf.size() < 2 + len) return false;
  body.assign(_buf.begin() + 2, _buf.begin() + 2 + len);
  _buf.erase(_buf.begin(), _buf.begin() + 2 + len);
  if (_buf.size() >= 2) {  // validate the next header early
    size_t l2 = ((size_t)_buf[0] << 8) | _buf[1];
    if (l2 == 0 || l2 > MAX_FRAME) _bad = true;
  }
  return true;
}

void FrameReader::reset() {
  c::wipe(_buf);
  _buf.clear();
  _bad = false;
}

bool frame(const uint8_t* body, size_t len, Bytes& out) {
  if (len == 0 || len > MAX_FRAME) return false;
  out.resize(2 + len);
  out[0] = (uint8_t)(len >> 8);
  out[1] = (uint8_t)len;
  memcpy(out.data() + 2, body, len);
  return true;
}

static void nonceFor(uint64_t ctr, uint8_t n[12]) {
  memset(n, 0, 4);
  for (int i = 0; i < 8; i++) n[4 + i] = (uint8_t)(ctr >> (56 - 8 * i));
}

// ---------------------------------------------------------------- session

Session::~Session() {
  wipeKeys();
  _rd.reset();
}

void Session::wipeKeys() {
  c::wipe(_kSend, sizeof _kSend);
  c::wipe(_kRecv, sizeof _kRecv);
  if (_haveDe) _de.wipe();
  _haveDe = false;
}

void Session::testInject(const c::KeyPair& de, const uint8_t nd[16]) {
  _de = de;
  memcpy(_nd, nd, 16);
  _haveDe = _injected = true;
}

void Session::testKeys(uint8_t a2t[32], uint8_t t2a[32]) const {
  memcpy(a2t, _kRecv, 32);  // tracker receives a2t
  memcpy(t2a, _kSend, 32);
}

void Session::close(const char* reason) {
  if (_st == St::Closed) return;
  _st = St::Closed;
  _reason = reason ? reason : "closed";
  wipeKeys();
  _rd.reset();
}

bool Session::fail(const char* errForPeer, const char* reason) {
  if (errForPeer && _st != St::Ready && _st != St::Closed) {
    char j[48];
    snprintf(j, sizeof j, "{\"t\":\"err\",\"e\":\"%s\"}", errForPeer);
    sendPlain(j);
  }
  close(reason);
  return false;
}

bool Session::sendPlain(const char* json) {
  size_t n = strlen(json);
  if (n + 1 > MAX_FRAME) return false;
  Bytes body(n + 1), out;
  body[0] = 0x00;
  memcpy(body.data() + 1, json, n);
  return frame(body.data(), body.size(), out) && _write(out.data(), out.size());
}

bool Session::send(const char* json, size_t len) {
  if (_st != St::Ready || len > MAX_SEALED_PLAINTEXT) return false;
  uint8_t n[12];
  nonceFor(_ctrSend, n);
  c::Tlv aad(L_FRAME);
  aad.str("t2a");
  Bytes ct;
  if (!c::aeadEncrypt(_kSend, n, (const uint8_t*)json, len, aad.data(), aad.size(), ct)) return false;
  Bytes body(1 + ct.size()), out;
  body[0] = 0x01;
  memcpy(body.data() + 1, ct.data(), ct.size());
  if (!frame(body.data(), body.size(), out)) return false;
  _ctrSend++;
  if (!_write(out.data(), out.size())) {
    close("io");
    return false;
  }
  return true;
}

bool Session::feed(const uint8_t* p, size_t n, const OnMessage& onMsg) {
  if (_st == St::Closed) return false;
  if (_st == St::Done) return true;  // answered a pairing request: wait for the close
  if (!_rd.push(p, n)) return fail(nullptr, "frame");
  Bytes body;
  while (_st != St::Closed && _st != St::Done && _rd.next(body)) {
    if (!onBody(body, onMsg)) return false;
  }
  if (_rd.bad()) return fail(nullptr, "frame");
  return _st != St::Closed;
}

bool Session::onBody(const Bytes& body, const OnMessage& onMsg) {
  if (_st == St::Ready) {
    const bool piece = body[0] == 0x02 && _onPiece;
    if ((body[0] != 0x01 && !piece) || body.size() < 1 + c::TAG_LEN) return fail(nullptr, "proto");
    uint8_t n[12];
    nonceFor(_ctrRecv, n);
    c::Tlv aad(L_FRAME);
    aad.str(piece ? "a2t-fw" : "a2t");
    Bytes pt;
    if (!c::aeadDecrypt(_kRecv, n, body.data() + 1, body.size() - 1, aad.data(), aad.size(), pt))
      return fail(nullptr, "aead");
    _ctrRecv++;
    if (piece) {
      if (pt.size() < 5) return fail(nullptr, "proto");
      const uint32_t at = (uint32_t)pt[0] << 24 | (uint32_t)pt[1] << 16 | (uint32_t)pt[2] << 8 | pt[3];
      _onPiece(at, pt.data() + 4, pt.size() - 4);
      return _st != St::Closed;
    }
    std::string s((const char*)pt.data(), pt.size());
    c::wipe(pt);
    onMsg(s);
    c::wipe(s);
    return _st != St::Closed;
  }
  if (body[0] != 0x00) return fail("proto", "proto");
  JsonDocument doc;
  if (deserializeJson(doc, (const char*)body.data() + 1, body.size() - 1) || !doc.is<JsonObjectConst>())
    return fail("proto", "proto");
  JsonObjectConst o = doc.as<JsonObjectConst>();
  const char* t = o["t"] | "";
  if (_st == St::WaitHello && !strcmp(t, "hello")) return onHello(o);
  if (_st == St::WaitHello && !strcmp(t, "pair")) return onPair(o);
  if (_st == St::WaitAuth && !strcmp(t, "auth")) return onAuth(o);
  return fail("proto", "proto");
}

// strict JSON integer in u64 range (no bool / float / string) - E2EE_PROTOCOL §2
// (ArduinoJson 7: is<uint64_t>() is false for bools, floats and strings; same rule as e2ee_proto.cpp)
static bool jsonU64(JsonVariantConst v, uint64_t& out) {
  if (!v.is<uint64_t>()) return false;
  out = v.as<uint64_t>();
  return true;
}

bool Session::onHello(JsonObjectConst o) {
  uint64_t v = 0;
  if (!jsonU64(o["v"], v) || v != 1) return fail("version", "version");
  const char* ae = o["ae"] | "";
  const char* nc = o["nc"] | "";
  if (!c::b64uDecodeFixed(ae, _ae, 65) || !c::validPublic(_ae, 65) || !c::b64uDecodeFixed(nc, _nc, 16))
    return fail("proto", "proto");
  if (!_id.pins(_pins) || !_pins.paired) return fail("unpaired", "unpaired");
  if (!_haveDe) {
    if (!c::generateKeyPair(_de)) return fail("busy", "rng");
    c::randomBytes(_nd, sizeof _nd);
    _haveDe = true;
  }
  c::Tlv m(L_HELLO);
  m.str(_pins.imei).str(_pins.grp).u64(_pins.epoch).bytes(_ae, 65).bytes(_nc, 16).bytes(_de.pub, 65).bytes(_nd, 16);
  uint8_t sig[64];
  if (m.bad() || !_id.signDs(m.data(), m.size(), sig)) return fail("busy", "sign");
  JsonDocument r;
  r["t"] = "hello";
  r["v"] = 1;
  r["imei"] = _pins.imei;
  r["grp"] = _pins.grp;
  r["ep"] = _pins.epoch;
  r["de"] = c::b64u(_de.pub, 65);
  r["nd"] = c::b64u(_nd, 16);
  r["sig"] = c::b64u(sig, 64);
  std::string s;
  serializeJson(r, s);
  if (!sendPlain(s.c_str())) {
    close("io");
    return false;
  }
  _st = St::WaitAuth;
  return true;
}

bool Session::onAuth(JsonObjectConst o) {
  const char* signer = o["signer"] | "";
  bool org = !strcmp(signer, "org");
  if (!org && strcmp(signer, "group")) return fail("auth", "auth");
  uint64_t ep = 0;
  uint8_t sig[64];
  if (!jsonU64(o["ep"], ep) || !c::b64uDecodeFixed(o["sig"] | "", sig, 64)) return fail("auth", "auth");
  // group: only the CURRENT epoch (a removed member still holds the previous one);
  // org: only the pinned OS version.
  if (org ? ep != _pins.osv : ep != _pins.epoch) return fail("auth", "auth");
  c::Tlv m(L_AUTH);
  m.str(_pins.imei).str(_pins.grp).str(signer).u64(ep).bytes(_ae, 65).bytes(_nc, 16).bytes(_de.pub, 65).bytes(_nd, 16);
  if (m.bad() || !c::verify(org ? _pins.os : _pins.gks, m.data(), m.size(), sig)) return fail("auth", "auth");

  uint8_t z[32], okm[64];
  if (!c::ecdh(_de.d, _ae, z)) return fail("auth", "ecdh");
  uint8_t salt[32];
  memcpy(salt, _nc, 16);
  memcpy(salt + 16, _nd, 16);
  c::Tlv info(L_KEYS);
  info.str(_pins.imei).bytes(_ae, 65).bytes(_de.pub, 65);
  bool ok = c::hkdf(z, 32, salt, 32, info.data(), info.size(), okm, 64);
  c::wipe(z, sizeof z);
  if (!ok) return fail("auth", "hkdf");
  memcpy(_kRecv, okm, 32);       // k_a2t
  memcpy(_kSend, okm + 32, 32);  // k_t2a
  c::wipe(okm, sizeof okm);
  _de.wipe();
  _haveDe = false;
  _ctrSend = _ctrRecv = 0;
  _role = org ? Role::Admin : Role::Member;
  _st = St::Ready;
  _justReady = true;
  return true;
}

// ---------------------------------------------------------------- pairing (§14.7)

const char* pairErrorCode(const char* r) {
  if (!r) return "proto";
  if (!strcmp(r, "already paired")) return "paired";
  if (!strcmp(r, "rate limited")) return "rate";
  // wrong label / tracker / bundle: one code, the tracker does not say which (§14.7)
  if (!strcmp(r, "mac") || !strcmp(r, "imei mismatch") || !strcmp(r, "bundle org") ||
      !strcmp(r, "bundle signature"))
    return "auth";
  if (!strcmp(r, "not ready") || !strcmp(r, "imei unknown") || !strcmp(r, "identity") ||
      !strcmp(r, "storage") || !strcmp(r, "unsupported"))
    return "busy";
  return "proto";
}

bool Session::onPair(JsonObjectConst o) {
  uint64_t v = 0;
  if (!jsonU64(o["v"], v) || v != 1) return fail("version", "version");
  JsonVariantConst req = o["req"];
  if (!req.is<JsonObjectConst>()) return fail("proto", "proto");
  Pins pins;
  if (_id.pins(pins) && pins.paired) return fail("paired", "paired");
  std::string reqJson, resp;
  serializeJson(req, reqJson);
  const char* err = _id.pair(reqJson.data(), reqJson.size(), resp);
  if (err) {
    const char* code = pairErrorCode(err);
    return fail(code, code);
  }
  // resp is the engine's own compact JSON object: embed it as is
  std::string m = "{\"t\":\"pair\",\"v\":1,\"resp\":" + resp + "}";
  if (!sendPlain(m.c_str())) {
    close("io");  // paired anyway: the PairResponse also goes out over MQTT (§4.2)
    return false;
  }
  _st = St::Done;
  _reason = "done";
  return true;
}

bool signRelay(Identity& id, const std::string& imei, const char* batch, size_t len, uint8_t sig[64]) {
  c::Tlv m("svx-relay-v1");
  m.str(imei).bytes((const uint8_t*)batch, len);
  return id.signDs(m.data(), m.size(), sig);
}

void claimTag(const uint8_t pk[32], const std::string& imei, uint8_t tag[8]) {
  c::Tlv m(L_CLAIM);
  m.str(imei);
  uint8_t mac[32];
  c::hmacSha256(pk, 32, m.data(), m.size(), mac);
  memcpy(tag, mac, 8);
  c::wipe(mac, sizeof mac);
}

// ---------------------------------------------------------------- advertising

bool advKey(const Pins& p, uint8_t key[32]) {
  if (!p.paired) return false;
  c::Tlv info(L_ADV);
  info.str(p.grp).u64(p.epoch);
  return !info.bad() &&
         c::hkdf(p.gks, 65, (const uint8_t*)p.imei.data(), p.imei.size(), info.data(), info.size(), key, 32);
}

void advTag(const uint8_t key[32], uint64_t slot, uint8_t tag[8]) {
  uint8_t s[8], mac[32];
  for (int i = 0; i < 8; i++) s[i] = (uint8_t)(slot >> (56 - 8 * i));
  c::hmacSha256(key, 32, s, 8, mac);
  memcpy(tag, mac, 8);
}

}  // namespace local
