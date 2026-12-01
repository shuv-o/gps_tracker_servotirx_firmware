// E2EE protocol messages (tracker role) - see e2ee_proto.h. Mirrors protocol.py.
#include "services/e2ee/e2ee_proto.h"

#include <string.h>

namespace e2ee {
namespace proto {

using namespace crypto;

// ------------------------------------------------------------------ JSON helpers
bool validId(const char* s) {
  if (!s) return false;
  size_t n = strlen(s);
  if (!n || n > MAX_ID_LEN) return false;
  for (size_t i = 0; i < n; i++)
    if (s[i] < 0x21 || s[i] > 0x7E || s[i] == '"' || s[i] == '\\') return false;
  return true;
}

static bool getId(JsonVariantConst o, const char* key, std::string& out) {
  const char* s = o[key].as<const char*>();
  if (!validId(s)) return false;
  out = s;
  return true;
}

static bool getU64(JsonVariantConst o, const char* key, uint64_t& out) {
  JsonVariantConst x = o[key];
  if (!x.is<uint64_t>()) return false;
  out = x.as<uint64_t>();
  return true;
}

static bool getFixed(JsonVariantConst o, const char* key, uint8_t* out, size_t n) {
  return b64uDecodeFixed(o[key].as<const char*>(), out, n);
}

static bool getPub(JsonVariantConst o, const char* key, uint8_t out[PUB_LEN]) {
  return getFixed(o, key, out, PUB_LEN) && validPublic(out, PUB_LEN);
}

static bool versionOk(JsonVariantConst o) { return o["v"].is<int>() && o["v"].as<int>() == VERSION; }

static void putWrapped(JsonObject o, const Wrapped& w) {
  o["e"] = b64u(w.e, PUB_LEN);
  o["n"] = b64u(w.n, NONCE_LEN);
  o["c"] = b64u(w.c);
}

Err parseWrapped(JsonVariantConst v, Wrapped& w, size_t maxC) {
  if (!v.is<JsonObjectConst>()) return "wrapped missing";
  if (!getPub(v, "e", w.e)) return "wrapped.e invalid";
  if (!getFixed(v, "n", w.n, NONCE_LEN)) return "wrapped.n invalid";
  const char* c = v["c"].as<const char*>();
  if (!c || strlen(c) > (maxC * 4 + 2) / 3 + 1 || !b64uDecode(c, w.c) || w.c.size() < TAG_LEN) return "wrapped.c invalid";
  return nullptr;
}

// ------------------------------------------------------------------ §6.2 bundle
Err parseBundle(JsonVariantConst v, Bundle& b) {
  if (!v.is<JsonObjectConst>()) return "bundle missing";
  if (!versionOk(v)) return "bundle version";
  if (!getId(v, "org", b.org) || !getId(v, "grp", b.grp)) return "bundle ids";
  if (!getU64(v, "epoch", b.epoch) || !getU64(v, "issued_at", b.issuedAt)) return "bundle epoch/issued_at";
  if (!getPub(v, "gke_pub", b.gke) || !getPub(v, "gks_pub", b.gks)) return "bundle keys";
  if (!getFixed(v, "sig", b.sig, SIG_LEN)) return "bundle sig";
  return nullptr;
}

Bytes bundleMsg(const Bundle& b) {
  Tlv t("svx-bundle-v1");
  t.str(b.org).str(b.grp).u64(b.epoch).bytes(b.gke, PUB_LEN).bytes(b.gks, PUB_LEN).u64(b.issuedAt);
  return t.buf();
}

bool verifyBundle(const Bundle& b, const uint8_t osPub[PUB_LEN]) {
  Bytes m = bundleMsg(b);
  return verify(osPub, m.data(), m.size(), b.sig);
}

// ------------------------------------------------------------------ §6.3 OS rotation
Err parseOsRotate(JsonVariantConst v, OsRotate& r) {
  if (!versionOk(v)) return "version";
  if (!getId(v, "org", r.org)) return "org";
  if (!getU64(v, "osv", r.osv)) return "osv";
  if (!getPub(v, "os_pub", r.osPub)) return "os_pub";
  if (!getFixed(v, "sig", r.sig, SIG_LEN)) return "sig";
  return nullptr;
}

Bytes osRotateMsg(const std::string& org, uint64_t nextVersion, const uint8_t nextPub[PUB_LEN]) {
  Tlv t("svx-os-rotate-v1");
  t.str(org).u64(nextVersion).bytes(nextPub, PUB_LEN);
  return t.buf();
}

bool verifyOsRotate(const OsRotate& r, const uint8_t currentOsPub[PUB_LEN]) {
  Bytes m = osRotateMsg(r.org, r.osv, r.osPub);
  return verify(currentOsPub, m.data(), m.size(), r.sig);
}

// ------------------------------------------------------------------ §4 pairing
void pairingKey(const uint8_t* pc, size_t pcLen, const std::string& imei, uint8_t pk[32]) {
  static const char SALT[] = "svx-pair-salt-v1";
  Tlv info("svx-pair-v1");
  info.str(imei);
  hkdf(pc, pcLen, (const uint8_t*)SALT, sizeof SALT - 1, info.data(), info.size(), pk, 32);
}

void pairRequestMac(const uint8_t pk[32], const std::string& imei, const uint8_t dkPub[PUB_LEN],
                    const uint8_t dsPub[PUB_LEN], const std::string& org, const uint8_t osPub[PUB_LEN],
                    const uint8_t bundleSig[SIG_LEN], const uint8_t nc[PAIR_NONCE_LEN], uint8_t out[32]) {
  Tlv t("svx-pair-req-v1");
  t.str(imei).bytes(dkPub, PUB_LEN).bytes(dsPub, PUB_LEN).str(org).bytes(osPub, PUB_LEN).bytes(bundleSig, SIG_LEN)
      .bytes(nc, PAIR_NONCE_LEN);
  hmacSha256(pk, 32, t.data(), t.size(), out);
}

Bytes pairResponseMsg(const std::string& imei, const uint8_t nc[PAIR_NONCE_LEN], const uint8_t nd[PAIR_NONCE_LEN],
                      const uint8_t bundleSig[SIG_LEN]) {
  Tlv t("svx-pair-resp-v1");
  t.str(imei).bytes(nc, PAIR_NONCE_LEN).bytes(nd, PAIR_NONCE_LEN).bytes(bundleSig, SIG_LEN);
  return t.buf();
}

Err parsePairRequest(JsonVariantConst v, PairRequest& r) {
  if (!v.is<JsonObjectConst>()) return "not an object";
  if (!versionOk(v)) return "version";
  if (!getId(v, "imei", r.imei) || !getId(v, "org", r.org)) return "ids";
  if (!getPub(v, "os_pub", r.osPub)) return "os_pub";
  if (Err e = parseBundle(v["bundle"], r.bundle)) return e;
  if (!getFixed(v, "nc", r.nc, PAIR_NONCE_LEN)) return "nc";
  if (!getFixed(v, "mac", r.mac, 32)) return "mac";
  r.osv = 1;
  if (!v["osv"].isNull() && (!getU64(v, "osv", r.osv) || r.osv < 1 || r.osv > 1000000)) return "osv";
  return nullptr;
}

Err checkPairRequest(const PairRequest& r, const std::string& ownImei, const uint8_t* pc, size_t pcLen,
                     const uint8_t dkPub[PUB_LEN], const uint8_t dsPub[PUB_LEN], uint8_t pk[32]) {
  if (r.imei != ownImei) return "imei mismatch";
  pairingKey(pc, pcLen, ownImei, pk);
  uint8_t mac[32];
  pairRequestMac(pk, ownImei, dkPub, dsPub, r.org, r.osPub, r.bundle.sig, r.nc, mac);
  bool macOk = ctEqual(mac, r.mac, 32);
  wipe(mac, sizeof mac);
  if (!macOk) { wipe(pk, 32); return "mac"; }
  if (r.bundle.org != r.org) { wipe(pk, 32); return "bundle org"; }
  if (!verifyBundle(r.bundle, r.osPub)) { wipe(pk, 32); return "bundle signature"; }
  return nullptr;
}

bool buildPairResponse(const uint8_t pk[32], const KeyPair& ds, const std::string& imei,
                       const uint8_t nc[PAIR_NONCE_LEN], const uint8_t bundleSig[SIG_LEN], const uint8_t* nd,
                       std::string& json, uint8_t ndOut[PAIR_NONCE_LEN]) {
  uint8_t n[PAIR_NONCE_LEN];
  if (nd) memcpy(n, nd, sizeof n);
  else randomBytes(n, sizeof n);
  Bytes m = pairResponseMsg(imei, nc, n, bundleSig);
  uint8_t mac[32], sig[SIG_LEN];
  hmacSha256(pk, 32, m.data(), m.size(), mac);
  if (!sign(ds.d, m.data(), m.size(), sig)) return false;
  JsonDocument d;
  d["v"] = VERSION;
  d["imei"] = imei;
  d["nd"] = b64u(n, sizeof n);
  d["mac"] = b64u(mac, sizeof mac);
  d["sig"] = b64u(sig, sizeof sig);
  json.clear();
  serializeJson(d, json);
  if (ndOut) memcpy(ndOut, n, sizeof n);
  return true;
}

// ------------------------------------------------------------------ §7.1 key announcement
Tlv dekContext(const std::string& imei, const std::string& grp, uint64_t epoch, const uint8_t kid[KID_LEN]) {
  Tlv t("svx-wrap-v1");
  t.str("dek").str(imei).str(grp).u64(epoch).bytes(kid, KID_LEN);
  return t;
}

Bytes keyxMsg(const std::string& imei, const std::string& grp, uint64_t epoch, const uint8_t kid[KID_LEN],
              const Wrapped& w, uint64_t ts) {
  Tlv t("svx-keyx-v1");
  t.str(imei).str(grp).u64(epoch).bytes(kid, KID_LEN).bytes(w.e, PUB_LEN).bytes(w.n, NONCE_LEN).bytes(w.c).u64(ts);
  return t.buf();
}

bool makeKeyAnnouncement(const std::string& imei, const std::string& grp, uint64_t epoch,
                         const uint8_t gkePub[PUB_LEN], const uint8_t dek[32], const uint8_t kid[KID_LEN],
                         uint64_t ts, const KeyPair& ds, KeyAnnouncement& out, const KeyPair* eph,
                         const uint8_t* nonce) {
  out.grp = grp;
  out.epoch = epoch;
  out.ts = ts;
  memcpy(out.kid, kid, KID_LEN);
  if (!wrap(gkePub, dek, 32, dekContext(imei, grp, epoch, kid), out.w, eph, nonce)) return false;
  Bytes m = keyxMsg(imei, grp, epoch, kid, out.w, ts);
  return sign(ds.d, m.data(), m.size(), out.sig);
}

std::string keyxJson(const std::string& imei, const KeyAnnouncement& k) {
  JsonDocument d;
  d["v"] = VERSION;
  d["imei"] = imei;
  d["grp"] = k.grp;
  d["epoch"] = k.epoch;
  d["kid"] = b64u(k.kid, KID_LEN);
  putWrapped(d["wrapped"].to<JsonObject>(), k.w);
  d["ts"] = k.ts;
  d["sig"] = b64u(k.sig, SIG_LEN);
  std::string s;
  serializeJson(d, s);
  return s;
}

// ------------------------------------------------------------------ §7.2 data envelope
Bytes dataAad(const std::string& imei, const char* type, const uint8_t kid[KID_LEN], uint64_t seq) {
  Tlv t("svx-data-v1");
  t.str(imei).str(type).bytes(kid, KID_LEN).u64(seq);
  return t.buf();
}

bool sealEnvelope(const uint8_t dek[32], const std::string& imei, const char* type, const uint8_t kid[KID_LEN],
                  uint64_t seq, const char* payload, size_t len, std::string& json, const uint8_t* nonce) {
  uint8_t n[NONCE_LEN];
  if (nonce) memcpy(n, nonce, sizeof n);
  else randomBytes(n, sizeof n);
  Bytes aad = dataAad(imei, type, kid, seq), ct;
  if (!aeadEncrypt(dek, n, (const uint8_t*)payload, len, aad.data(), aad.size(), ct)) return false;
  // hand-built (fixed field order, no escaping needed: all values are b64u / integers)
  std::string c = b64u(ct);
  json.clear();
  json.reserve(c.size() + 80);
  char head[96];
  snprintf(head, sizeof head, "{\"v\":%d,\"kid\":\"%s\",\"s\":%llu,\"n\":\"%s\",\"c\":\"", VERSION,
           b64u(kid, KID_LEN).c_str(), (unsigned long long)seq, b64u(n, sizeof n).c_str());
  json += head;
  json += c;
  json += "\"}";
  return true;
}

bool openEnvelope(const uint8_t dek[32], const std::string& imei, const char* type, JsonVariantConst env,
                  Bytes& plaintext) {
  plaintext.clear();
  if (!versionOk(env)) return false;
  uint8_t kid[KID_LEN], n[NONCE_LEN];
  uint64_t seq;
  Bytes c;
  if (!getFixed(env, "kid", kid, KID_LEN) || !getU64(env, "s", seq) || !getFixed(env, "n", n, NONCE_LEN) ||
      !b64uDecode(env["c"].as<const char*>(), c))
    return false;
  Bytes aad = dataAad(imei, type, kid, seq);
  return aeadDecrypt(dek, n, c.data(), c.size(), aad.data(), aad.size(), plaintext);
}

// ------------------------------------------------------------------ §8 commands
Err parseCmdEnvelope(JsonVariantConst v, CmdEnvelope& c) {
  if (!v.is<JsonObjectConst>()) return "not an object";
  if (!versionOk(v)) return "version";
  if (!getId(v, "imei", c.imei) || !getId(v, "id", c.id)) return "ids";
  const char* signer = v["signer"].as<const char*>();
  if (!signer || (strcmp(signer, "group") && strcmp(signer, "org"))) return "signer";
  c.signer = signer;
  if (!getU64(v, "epoch", c.epoch)) return "epoch";
  if (Err e = parseWrapped(v["wrapped"], c.w, MAX_CMD_CIPHERTEXT)) return e;
  if (!getFixed(v, "sig", c.sig, SIG_LEN)) return "sig";
  return nullptr;
}

Tlv cmdContext(const std::string& imei, const std::string& id) {
  Tlv t("svx-wrap-v1");
  t.str("cmd").str(imei).str(id);
  return t;
}

Bytes cmdMsg(const std::string& imei, const std::string& id, const std::string& signer, uint64_t epochOrOsv,
             const Wrapped& w) {
  Tlv t("svx-cmd-v1");
  t.str(imei).str(id).str(signer).u64(epochOrOsv).bytes(w.e, PUB_LEN).bytes(w.n, NONCE_LEN).bytes(w.c);
  return t.buf();
}

bool verifyCmdEnvelope(const CmdEnvelope& c, const uint8_t signerPub[PUB_LEN]) {
  Bytes m = cmdMsg(c.imei, c.id, c.signer, c.epoch, c.w);
  return verify(signerPub, m.data(), m.size(), c.sig);
}

bool unwrapCmd(const CmdEnvelope& c, const KeyPair& dk, Bytes& plaintext) {
  return unwrap(dk, c.w, cmdContext(c.imei, c.id), plaintext);
}

Err parseCmdPlain(const Bytes& pt, CmdPlain& p) {
  JsonDocument d;
  if (deserializeJson(d, (const char*)pt.data(), pt.size())) return "plaintext json";
  if (!getId(d.as<JsonVariantConst>(), "id", p.id)) return "plaintext id";
  const char* cmd = d["cmd"].as<const char*>();
  if (!cmd || !*cmd || strlen(cmd) > 255) return "plaintext cmd";
  p.cmd = cmd;
  if (!getU64(d.as<JsonVariantConst>(), "ts", p.ts) || !getU64(d.as<JsonVariantConst>(), "exp", p.exp))
    return "plaintext ts/exp";
  p.args.clear();
  if (d["args"].is<JsonObjectConst>() && d["args"].size()) serializeJson(d["args"], p.args);
  return nullptr;
}

Err checkCmdWindow(const CmdPlain& p, uint64_t now) {
  if (!now) return "clock unknown";
  if (p.ts > now + CMD_SKEW_S) return "issued in the future";
  if (now > p.exp) return "expired";
  if (p.exp < p.ts || p.exp - p.ts > CMD_MAX_TTL_S) return "validity too long";
  return nullptr;
}

}  // namespace proto
}  // namespace e2ee
