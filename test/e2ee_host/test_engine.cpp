// Host test: E2EE tracker engine (src/services/e2ee/e2ee_engine.cpp) at handler level.
//
// The engine runs against an in-memory Platform (storage map, captured publishes,
// settable clock / uptime / buffer state) and a small "client" that does what the
// portal and the browser do: build PairRequests, bundles and CmdEnvelopes with the
// vector keys (org_os, group_gke/gks, device_dk/ds, pairing code of
// docs/e2ee-test-vectors.json), verify key announcements under DS, unwrap DEKs with GKe
// and open envelopes. Covers pairing (MAC, substitution, rate limit, persistence),
// keyupdate (rollback, foreign org, new group), DEK rotation triggers + kept DEKs,
// sealing / withholding, E2EE commands (signers, previous epoch, class check, time
// window, clock unknown, replay incl. after reboot), OS rotation, factory reset, the
// pairing-code label, the command classifier and the log sanitizer.
#include <ArduinoJson.h>

#include <fstream>
#include <map>
#include <sstream>
#include <stdio.h>
#include <string>
#include <vector>

#include "core/privacy.h"
#include "services/cmd_class.h"
#include "services/e2ee/e2ee_crypto.h"
#include "services/e2ee/e2ee_engine.h"
#include "services/e2ee/e2ee_proto.h"

using namespace e2ee;
using namespace e2ee::crypto;
using namespace e2ee::proto;

static int g_fail = 0, g_pass = 0;
#define CHECK(cond, what)                                                         \
  do {                                                                            \
    if (cond) { g_pass++; }                                                       \
    else { g_fail++; printf("FAIL  %s  (%s:%d)\n", what, __FILE__, __LINE__); }   \
  } while (0)

static Bytes hex(const char* s) {
  Bytes b;
  for (size_t i = 0; s[i] && s[i + 1]; i += 2) {
    char t[3] = {s[i], s[i + 1], 0};
    b.push_back((uint8_t)strtoul(t, nullptr, 16));
  }
  return b;
}
static JsonDocument V;
static KeyPair key(const char* name) {
  KeyPair kp;
  Bytes d = hex(V["keys"][name]["scalar"].as<const char*>());
  if (d.size() != 32 || !keyPairFromScalar(d.data(), kp)) { printf("bad key %s\n", name); exit(2); }
  return kp;
}

// ------------------------------------------------------------------ fake platform
struct Msg {
  std::string suffix, payload;
  uint8_t qos;
  bool retain, persist;
};

struct Fake : Platform {
  std::map<std::string, Bytes> store;
  std::vector<Msg> out;
  uint64_t clock = 0;
  uint32_t up = 0;
  bool empty = true;
  int cnt[9] = {0};
  int changes = 0;
  bool lastPaired = false;
  Engine* eng = nullptr;
  bool sealInfoOnChange = false;

  bool load(const char* k, void* buf, size_t len) override {
    auto it = store.find(k);
    if (it == store.end() || it->second.size() != len) return false;
    memcpy(buf, it->second.data(), len);
    return true;
  }
  bool save(const char* k, const void* buf, size_t len) override {
    store[k] = Bytes((const uint8_t*)buf, (const uint8_t*)buf + len);
    return true;
  }
  void eraseAll() override { store.clear(); }
  bool canRemove = true;  // false: a platform without remove() (zero-record fallback)
  bool remove(const char* k) override {
    if (!canRemove) return false;
    store.erase(k);
    return true;
  }
  bool publish(const char* s, const std::string& p, uint8_t q, bool r, bool per) override {
    out.push_back({s, p, q, r, per});
    return true;
  }
  uint64_t now() override { return clock; }
  uint32_t uptimeS() override { return up; }
  bool bufferEmpty() override { return empty; }
  void count(Ctr c) override { cnt[(int)c]++; }
  void log(int, const char* m) override {
    if (getenv("E2EE_VERBOSE")) printf("  log: %s\n", m);
  }
  void stateChanged(bool p) override {
    changes++;
    lastPaired = p;
    out.push_back({"info", "", 1, true, false});
    if (sealInfoOnChange && eng && p) eng->seal("info", "{\"vin\":\"WVWZZZ1KZAW000001\"}", 30, 1, false, false);
  }
  int count(const char* suffix) const {
    int n = 0;
    for (auto& m : out) n += m.suffix == suffix;
    return n;
  }
  const Msg* last(const char* suffix) const {
    for (auto it = out.rbegin(); it != out.rend(); ++it)
      if (it->suffix == suffix) return &*it;
    return nullptr;
  }
};

// ------------------------------------------------------------------ fake client
static std::string IMEI, ORG, GRP;

struct GroupKeys {
  std::string grp;
  uint64_t epoch;
  KeyPair gke, gks;
};

struct Client {
  uint8_t dsPub[65];
  std::vector<GroupKeys> groups;
  std::map<std::string, Bytes> deks;            // kid b64u -> DEK
  std::map<std::string, uint64_t> lastSeq;      // replay detection per kid
  int badKeyx = 0;

  // keyx: signature under DS, then unwrap with the GKe of its (grp, epoch)
  bool ingestKeyx(const Msg& m) {
    JsonDocument d;
    if (deserializeJson(d, m.payload)) return false;
    uint8_t kid[8], sig[64];
    Wrapped w;
    if (d["v"] != 1 || d["imei"] != IMEI || !b64uDecodeFixed(d["kid"], kid, 8) || parseWrapped(d["wrapped"], w) ||
        !b64uDecodeFixed(d["sig"], sig, 64) || !d["epoch"].is<uint64_t>() || !d["ts"].is<uint64_t>())
      return false;
    std::string grp = d["grp"].as<std::string>();
    uint64_t epoch = d["epoch"], ts = d["ts"];
    Bytes msg = keyxMsg(IMEI, grp, epoch, kid, w, ts);
    if (!verify(dsPub, msg.data(), msg.size(), sig)) { badKeyx++; return false; }
    for (auto& g : groups)
      if (g.grp == grp && g.epoch == epoch) {
        Bytes dek;
        if (!unwrap(g.gke, w, dekContext(IMEI, grp, epoch, kid), dek)) return false;
        deks[d["kid"].as<std::string>()] = dek;
        return true;
      }
    return false;
  }
  void ingestAll(const Fake& f) {
    for (auto& m : f.out)
      if (m.suffix == "keyx") ingestKeyx(m);
  }
  // returns plaintext or "" (unknown kid, AEAD failure, replay)
  std::string open(const Msg& m) {
    std::string type = m.suffix.substr(4);
    JsonDocument d;
    if (m.suffix.rfind("e2e/", 0) || deserializeJson(d, m.payload)) return "";
    std::string kid = d["kid"].as<std::string>();
    auto it = deks.find(kid);
    if (it == deks.end()) return "";
    Bytes pt;
    if (!openEnvelope(it->second.data(), IMEI, type.c_str(), d.as<JsonVariantConst>(), pt)) return "";
    uint64_t s = d["s"];
    if (lastSeq.count(kid) && s <= lastSeq[kid]) return "";
    lastSeq[kid] = s;
    return std::string(pt.begin(), pt.end());
  }
};

static void bundleJson(const std::string& org, const std::string& grp, uint64_t epoch, const KeyPair& gke,
                       const KeyPair& gks, const KeyPair& signer, JsonObject o, uint8_t sigOut[64] = nullptr) {
  Bundle b;
  b.org = org;
  b.grp = grp;
  b.epoch = epoch;
  b.issuedAt = 1795800000;
  memcpy(b.gke, gke.pub, 65);
  memcpy(b.gks, gks.pub, 65);
  Bytes m = bundleMsg(b);
  sign(signer.d, m.data(), m.size(), b.sig);
  o["v"] = 1;
  o["org"] = org;
  o["grp"] = grp;
  o["epoch"] = epoch;
  o["gke_pub"] = b64u(gke.pub, 65);
  o["gks_pub"] = b64u(gks.pub, 65);
  o["issued_at"] = b.issuedAt;
  o["sig"] = b64u(b.sig, 64);
  if (sigOut) memcpy(sigOut, b.sig, 64);
}

// PairRequest as the portal sends it; MAC over the given (expected) device keys and code
static std::string pairRequest(const Bytes& pc, const uint8_t dkPub[65], const uint8_t dsPub[65], const KeyPair& os,
                               const KeyPair& gke, const KeyPair& gks, const std::string& org = ORG,
                               const KeyPair* bundleSigner = nullptr, Bytes* ncOut = nullptr) {
  JsonDocument req;
  req["v"] = 1;
  req["imei"] = IMEI;
  req["org"] = org;
  req["os_pub"] = b64u(os.pub, 65);
  uint8_t bsig[64];
  bundleJson(org, GRP, 1, gke, gks, bundleSigner ? *bundleSigner : os, req["bundle"].to<JsonObject>(), bsig);
  Bytes nc(16);
  randomBytes(nc.data(), 16);
  uint8_t pk[32], mac[32];
  pairingKey(pc.data(), pc.size(), IMEI, pk);
  pairRequestMac(pk, IMEI, dkPub, dsPub, org, os.pub, bsig, nc.data(), mac);
  req["nc"] = b64u(nc);
  req["mac"] = b64u(mac, 32);
  if (ncOut) *ncOut = nc;
  std::string s;
  serializeJson(req, s);
  return s;
}

static std::string cmdEnvelope(const std::string& id, const char* signer, uint64_t epoch, const KeyPair& signKey,
                               const char* cmd, uint64_t ts, uint64_t exp, const uint8_t dkPub[65],
                               const std::string& imei = IMEI, const std::string* plainId = nullptr,
                               const char* argsJson = nullptr) {
  JsonDocument p;
  p["id"] = plainId ? *plainId : id;
  p["cmd"] = cmd;
  if (argsJson) {  // nested object, as the browser sends it
    JsonDocument a;
    deserializeJson(a, argsJson);
    p["args"] = a;
  } else {
    p["args"].to<JsonObject>();
  }
  p["ts"] = ts;
  p["exp"] = exp;
  std::string pt;
  serializeJson(p, pt);
  Wrapped w;
  wrap(dkPub, (const uint8_t*)pt.data(), pt.size(), cmdContext(imei, id), w);
  Bytes m = cmdMsg(imei, id, signer, epoch, w);
  uint8_t sig[64];
  sign(signKey.d, m.data(), m.size(), sig);
  JsonDocument d;
  d["v"] = 1;
  d["imei"] = imei;
  d["id"] = id;
  d["signer"] = signer;
  d["epoch"] = epoch;
  JsonObject wo = d["wrapped"].to<JsonObject>();
  wo["e"] = b64u(w.e, 65);
  wo["n"] = b64u(w.n, 12);
  wo["c"] = b64u(w.c);
  d["sig"] = b64u(sig, 64);
  std::string s;
  serializeJson(d, s);
  return s;
}

// Device whose identity = the vector device keys + pairing code, IMEI known.
static void provision(Fake& f) {
  rec::Identity id{};
  id.ver = 1;
  KeyPair dk = key("device_dk"), ds = key("device_ds");
  memcpy(id.dk, dk.d, 32);
  memcpy(id.ds, ds.d, 32);
  Bytes pc = hex(V["pairing"]["pairing_code_hex"].as<const char*>());
  memcpy(id.pc, pc.data(), 16);
  f.save("id", &id, sizeof id);
  char b[20] = "";
  strncpy(b, IMEI.c_str(), 19);
  f.save("imei", b, sizeof b);
}

// ------------------------------------------------------------------ tests
static void testIdentity() {
  Fake f;
  Engine e(f);
  CHECK(e.begin(), "first boot creates identity");
  CHECK(f.store.count("id") && f.store["id"].size() == sizeof(rec::Identity), "identity stored");
  JsonDocument a;
  e.infoJson(a.to<JsonObject>());
  CHECK(a["v"] == 1 && a["paired"] == false && a["grp"] == "" && a["ep"] == 0 && a["osv"] == 0 && a.as<JsonObjectConst>().size() == 7,
        "info.e2ee unpaired shape");
  uint8_t dk[65];
  CHECK(b64uDecodeFixed(a["dk"], dk, 65) && validPublic(dk, 65), "info.e2ee dk is a valid P-256 point");
  // no private material anywhere in the public info
  std::string s;
  serializeJson(a, s);
  rec::Identity id;
  f.load("id", &id, sizeof id);
  CHECK(s.find(b64u(id.dk, 32)) == std::string::npos && s.find(b64u(id.pc, 16)) == std::string::npos,
        "info.e2ee carries no private key / code");
  Engine e2(f);
  e2.begin();
  JsonDocument b;
  e2.infoJson(b.to<JsonObject>());
  CHECK(a["dk"] == b["dk"] && a["ds"] == b["ds"], "identity persists across reboot");
  std::string code;
  CHECK(!e2.pairingCode(code), "pairing code needs the IMEI");
  e2.setImei("12345");
  CHECK(!e2.pairingCode(code), "non-IMEI rejected");
  e2.setImei(IMEI);
  CHECK(e2.pairingCode(code) && code.rfind("SVX1:" + IMEI + ":", 0) == 0 && code.size() == 5 + 15 + 1 + 26,
        "pairing code SVX1:<IMEI>:<26 base32 chars>");
  CHECK(!e2.seal("loc", "{}", 2, 1, false, true) && f.out.empty() && f.cnt[(int)Ctr::Withheld] == 1,
        "unpaired: car data withheld, nothing published");
}

static void testLabel() {
  Bytes pc = hex(V["pairing"]["pairing_code_hex"].as<const char*>());
  CHECK(base32(pc.data(), pc.size()) == "BH3B2ISI6VIEH67G6MREQFHONA", "base32 of vector code == Python b32encode");
  const uint8_t f[] = {'f', 'o', 'o', 'b', 'a', 'r'};
  CHECK(base32(f, 1) == "MY" && base32(f, 3) == "MZXW6" && base32(f, 6) == "MZXW6YTBOI", "base32 RFC 4648 vectors");
  Fake fk;
  provision(fk);
  Engine e(fk);
  e.begin();
  std::string code;
  CHECK(e.pairingCode(code) && code == "SVX1:" + IMEI + ":BH3B2ISI6VIEH67G6MREQFHONA", "label of the vector device");
}

static void testPairing() {
  Fake f;
  provision(f);
  Engine e(f);
  f.eng = &e;
  f.sealInfoOnChange = true;
  CHECK(e.begin(), "begin");
  KeyPair dk = key("device_dk"), ds = key("device_ds"), os = key("org_os"), gke = key("group_gke"),
          gks = key("group_gks"), other = key("user_aks");
  Bytes pc = hex(V["pairing"]["pairing_code_hex"].as<const char*>()), bad = pc;
  bad[0] ^= 1;

  // failures (each counts as an attempt)
  std::string r = pairRequest(bad, dk.pub, ds.pub, os, gke, gks);
  CHECK(e.onPair(r.data(), r.size()) != nullptr, "wrong pairing code rejected");
  r = pairRequest(pc, other.pub, ds.pub, os, gke, gks);
  CHECK(e.onPair(r.data(), r.size()) != nullptr, "server-substituted DK rejected (own keys in MAC)");
  r = pairRequest(pc, dk.pub, ds.pub, os, gke, gks, ORG, &other);
  CHECK(e.onPair(r.data(), r.size()) != nullptr, "bundle not signed by os_pub rejected");
  r = "{\"v\":1}";
  CHECK(e.onPair(r.data(), r.size()) != nullptr, "malformed request rejected");
  CHECK(!e.paired() && f.count("pair/resp") == 0 && f.cnt[(int)Ctr::PairFail] == 4, "nothing answered on failure");
  // 5th attempt: wrong again -> limit reached
  r = pairRequest(bad, dk.pub, ds.pub, os, gke, gks);
  e.onPair(r.data(), r.size());
  Bytes nc;
  std::string good = pairRequest(pc, dk.pub, ds.pub, os, gke, gks, ORG, nullptr, &nc);
  const char* err = e.onPair(good.data(), good.size());
  CHECK(err && !strcmp(err, "rate limited"), "6th attempt within the hour rate limited (even if valid)");
  // reboot does not reset the limit
  Engine e2(f);
  f.eng = &e2;
  e2.begin();
  err = e2.onPair(good.data(), good.size());
  CHECK(err && !strcmp(err, "rate limited"), "rate limit survives reboot");
  f.up += 3600;
  f.clock = 1795800000;
  {  // §14.7: claim key while unpaired = PK of the label
    uint8_t ck[32], want[32];
    std::string ci;
    pairingKey(pc.data(), pc.size(), IMEI, want);
    CHECK(e2.claimKey(ck, ci) && ctEqual(ck, want, 32) && ci == IMEI, "claim key = PK while unpaired");
  }
  std::string respOut;
  err = e2.onPair(good.data(), good.size(), &respOut);
  CHECK(!err, "valid PairRequest accepted after the window");
  CHECK(!respOut.empty() && respOut == f.last("pair/resp")->payload, "local link gets the same PairResponse (still published)");
  {
    uint8_t ck[32];
    std::string ci;
    CHECK(!e2.claimKey(ck, ci), "no claim key once paired");
  }
  CHECK(e2.paired() && f.lastPaired && f.cnt[(int)Ctr::PairOk] == 1, "paired + stateChanged(true)");

  // order: pair/resp, info, keyx, e2e/info
  std::vector<std::string> order;
  for (auto& m : f.out) order.push_back(m.suffix);
  CHECK(order.size() == 4 && order[0] == "pair/resp" && order[1] == "info" && order[2] == "keyx" &&
            order[3] == "e2e/info",
        "pair/resp -> info -> keyx -> e2e/info");
  // PairResponse verifies like the portal client does
  JsonDocument resp;
  deserializeJson(resp, f.last("pair/resp")->payload);
  uint8_t nd[16], mac[32], sig[64], pk[32], bsig[64];
  JsonDocument gd;
  deserializeJson(gd, good);
  b64uDecodeFixed(gd["bundle"]["sig"], bsig, 64);
  CHECK(resp["v"] == 1 && resp["imei"] == IMEI && resp.as<JsonObjectConst>().size() == 5 &&
            b64uDecodeFixed(resp["nd"], nd, 16) && b64uDecodeFixed(resp["mac"], mac, 32) &&
            b64uDecodeFixed(resp["sig"], sig, 64),
        "PairResponse wire format");
  pairingKey(pc.data(), pc.size(), IMEI, pk);
  Bytes m = pairResponseMsg(IMEI, nc.data(), nd, bsig);
  uint8_t want[32];
  hmacSha256(pk, 32, m.data(), m.size(), want);
  CHECK(ctEqual(want, mac, 32) && verify(ds.pub, m.data(), m.size(), sig), "PairResponse mac + DS signature");
  CHECK(!f.last("pair/resp")->retain && f.last("keyx")->retain && f.last("keyx")->qos == 1, "keyx QoS1 retained");

  Client c;
  memcpy(c.dsPub, ds.pub, 65);
  c.groups.push_back({GRP, 1, gke, gks});
  c.ingestAll(f);
  CHECK(c.deks.size() == 1, "client unwraps the announced DEK with GKe");
  CHECK(c.open(*f.last("e2e/info")).find("WVWZZZ") != std::string::npos, "vehicle info envelope opens");

  // a second pairing is refused
  f.out.clear();
  CHECK(e2.onPair(good.data(), good.size()) != nullptr && f.out.empty(), "already paired: request ignored");
  JsonDocument info;
  e2.infoJson(info.to<JsonObject>());
  CHECK(info["paired"] == true && info["grp"] == GRP && info["ep"] == 1, "info.e2ee paired/grp/ep");
  // pins persist
  Engine e3(f);
  e3.begin();
  CHECK(e3.paired(), "pins persist across reboot");
}

// Paired engine helper (vector identity, vector group epoch 1)
struct Paired {
  Fake f;
  Engine e{f};
  Client c;
  KeyPair dk, ds, os, gke, gks;
  Paired() {
    provision(f);
    e.begin();
    dk = key("device_dk");
    ds = key("device_ds");
    os = key("org_os");
    gke = key("group_gke");
    gks = key("group_gks");
    Bytes pc = hex(V["pairing"]["pairing_code_hex"].as<const char*>());
    f.clock = 1795800000;
    std::string r = pairRequest(pc, dk.pub, ds.pub, os, gke, gks);
    if (e.onPair(r.data(), r.size())) { printf("pairing failed\n"); exit(2); }
    memcpy(c.dsPub, ds.pub, 65);
    c.groups.push_back({GRP, 1, gke, gks});
    c.ingestAll(f);
    f.out.clear();
  }
};

static void testSealing() {
  Paired p;
  CHECK(p.c.deks.size() == 1, "one DEK after pairing");
  for (int i = 0; i < 3; i++) p.e.seal("loc", "{\"lat\":23.78}", 13, 1, false, true);
  CHECK(p.f.count("e2e/loc") == 3 && p.f.count("keyx") == 0, "3 envelopes, no new DEK");
  std::vector<uint64_t> seqs;
  bool allOpen = true;
  for (auto& m : p.f.out) {
    JsonDocument d;
    deserializeJson(d, m.payload);
    seqs.push_back(d["s"]);
    allOpen &= p.c.open(m) == "{\"lat\":23.78}";
    CHECK(d.as<JsonObjectConst>().size() == 5 && d["v"] == 1 && m.persist && !m.retain, "envelope wire format");
  }
  CHECK(allOpen && seqs == std::vector<uint64_t>({1, 2, 3}), "envelopes open, s = 1,2,3");
  // replayed / relabelled envelopes are caught by the client
  Msg relabel = p.f.out[0];
  relabel.suffix = "e2e/obd";
  CHECK(p.c.open(p.f.out[0]).empty(), "client rejects replayed s");
  Msg fresh = p.f.out[2];
  CHECK(p.c.open(relabel).empty(), "type relabel fails AEAD");
  (void)fresh;
  std::string big(MAX_PLAINTEXT + 1, 'x');
  CHECK(!p.e.seal("obd", big.data(), big.size(), 1, false, true), "oversize payload withheld");
  // e2e/diag (DIAGNOSTICS.md §1) has its own, larger limit; the envelope stays below the
  // modem's single-publish limit (bus::MAX_PAYLOAD 10000 B)
  std::string dg(MAX_DIAG_PLAINTEXT, 'x');
  CHECK(p.e.seal("diag", dg.data(), dg.size(), 1, false, true) && p.f.out.back().suffix == "e2e/diag" &&
            p.f.out.back().payload.size() < 10000,
        "diag report of MAX_DIAG_PLAINTEXT sealed below 10000 B");
  dg.push_back('x');
  CHECK(!p.e.seal("diag", dg.data(), dg.size(), 1, false, true), "oversize diag withheld");
  CHECK(maxPlaintext("diag") == MAX_DIAG_PLAINTEXT && maxPlaintext("loc") == MAX_PLAINTEXT, "per-type limits");

  // 2^20 envelopes -> new DEK before the next one (data still buffered offline)
  p.f.empty = false;
  p.f.out.clear();
  p.e.testSetSeq(DEK_MAX_MSGS);
  p.e.seal("loc", "{}", 2, 1, false, true);
  CHECK(p.f.out.size() == 2 && p.f.out[0].suffix == "keyx" && p.f.out[1].suffix == "e2e/loc",
        "2^20 messages: keyx then envelope under the new kid");
  p.c.ingestAll(p.f);
  CHECK(p.c.deks.size() == 2 && p.c.open(p.f.out[1]) == "{}", "new DEK announced and used (s restarts)");
  // 24 h
  p.f.out.clear();
  p.e.tick();
  CHECK(p.f.out.empty(), "tick: nothing due");
  p.f.up += DEK_MAX_AGE_S;
  p.e.tick();
  CHECK(p.f.count("keyx") == 1, "24 h: new DEK announced by tick");
  // kept DEKs: buffer not empty -> kept, empty -> dropped
  p.e.tick();
  CHECK(p.e.testKeptDeks() == 3, "old DEKs kept while the offline buffer is not empty");
  // reboot with a non-empty buffer: kept DEKs of this epoch are re-announced
  p.f.out.clear();
  Engine e2(p.f);
  e2.begin();
  CHECK(p.f.count("keyx") == 3, "boot with buffered data: kept DEKs re-announced");
  Client c2;
  memcpy(c2.dsPub, p.ds.pub, 65);
  c2.groups.push_back({GRP, 1, p.gke, p.gks});
  c2.ingestAll(p.f);
  CHECK(c2.deks.size() == 3 && c2.badKeyx == 0, "re-announcements verify and unwrap");
  p.f.out.clear();
  e2.tick();
  CHECK(p.f.count("keyx") == 1, "boot rotation: fresh DEK at boot when paired");
  CHECK(e2.testKeptDeks() == 4, "max 4 kept DEKs");
  p.f.empty = true;
  e2.tick();
  CHECK(e2.testKeptDeks() == 1, "buffer flushed: only the current DEK remains");
  Engine e3(p.f);
  e3.begin();
  CHECK(e3.testKeptDeks() == 0, "boot with empty buffer: old DEKs erased");
}

static void testKeyUpdate() {
  Paired p;
  std::string out;
  KeyPair gke2, gks2, other = key("user_aks");
  generateKeyPair(gke2);
  generateKeyPair(gks2);
  auto ku = [&](const std::string& org, const std::string& grp, uint64_t ep, const KeyPair& signer) {
    JsonDocument d;
    bundleJson(org, grp, ep, gke2, gks2, signer, d.to<JsonObject>());
    std::string s;
    serializeJson(d, s);
    return s;
  };
  CHECK(p.e.onKeyUpdate(ku(ORG, GRP, 1, p.os).c_str(), out), "same epoch refused (rollback)");
  CHECK(p.e.onKeyUpdate(ku(ORG, GRP, 0, p.os).c_str(), out), "older epoch refused");
  CHECK(p.e.onKeyUpdate(ku(ORG, GRP, 2, other).c_str(), out), "bundle not signed by pinned OS refused");
  CHECK(p.e.onKeyUpdate(ku("018f5a2e-0000-7000-8000-0000000000ff", GRP, 2, p.os).c_str(), out),
        "bundle of another org refused");
  CHECK(p.e.onKeyUpdate("{\"v\":1,\"epoch\":true}", out), "malformed bundle refused");
  CHECK(p.f.count("keyx") == 0 && p.f.cnt[(int)Ctr::BundleRej] == 5, "no rotation on refusal");
  CHECK(!p.e.onKeyUpdate(ku(ORG, GRP, 2, p.os).c_str(), out) && out == "epoch 2", "epoch 2 accepted");
  CHECK(p.f.count("keyx") == 1 && p.f.count("info") == 1, "new epoch: info + new DEK");
  p.c.groups.push_back({GRP, 2, gke2, gks2});
  p.c.ingestAll(p.f);
  JsonDocument kx;
  deserializeJson(kx, p.f.last("keyx")->payload);
  CHECK(kx["epoch"] == 2 && p.c.deks.size() == 2, "DEK wrapped to the epoch-2 group key");
  JsonDocument info;
  p.e.infoJson(info.to<JsonObject>());
  CHECK(info["ep"] == 2, "info.e2ee ep follows");

  // commands: epoch-1 key still accepted (previous epoch), epoch-2 key accepted
  int runs = 0;
  CmdExec ex = [&](const std::string&, const std::string& l, const std::string&, std::string& o) { runs++; o = "ok"; return true; };
  std::string c1 = cmdEnvelope("c-prev", "group", 1, p.gks, "report loc", p.f.clock, p.f.clock + 300, p.dk.pub);
  std::string c2 = cmdEnvelope("c-cur", "group", 2, gks2, "report loc", p.f.clock, p.f.clock + 300, p.dk.pub);
  std::string c3 = cmdEnvelope("c-mix", "group", 2, p.gks, "report loc", p.f.clock, p.f.clock + 300, p.dk.pub);
  CHECK(!p.e.onCmdEnvelope(c1.data(), c1.size(), ex), "previous-epoch group key accepted");
  CHECK(!p.e.onCmdEnvelope(c2.data(), c2.size(), ex), "current-epoch group key accepted");
  CHECK(p.e.onCmdEnvelope(c3.data(), c3.size(), ex), "old key with the new epoch number refused");

  // epoch 3: epoch-1 key no longer valid
  KeyPair gke3, gks3;
  generateKeyPair(gke3);
  generateKeyPair(gks3);
  gke2 = gke3;
  gks2 = gks3;
  CHECK(!p.e.onKeyUpdate(ku(ORG, GRP, 3, p.os).c_str(), out), "epoch 3 accepted");
  std::string c4 = cmdEnvelope("c-old", "group", 1, p.gks, "report loc", p.f.clock, p.f.clock + 300, p.dk.pub);
  CHECK(p.e.onCmdEnvelope(c4.data(), c4.size(), ex), "key two epochs old refused");
  // move to another group: any epoch once, previous key dropped
  std::string g2 = "018f5a2e-0000-7000-8000-0000000000aa";
  CHECK(!p.e.onKeyUpdate(ku(ORG, g2, 1, p.os).c_str(), out), "new group accepted at epoch 1");
  // back to the first group with an old bundle = a removed member's keys: refused (1.8.6)
  CHECK(p.e.onKeyUpdate(ku(ORG, GRP, 2, p.os).c_str(), out), "older epoch of a group left before refused");
  CHECK(!p.e.onKeyUpdate(ku(ORG, GRP, 3, p.os).c_str(), out), "back at the epoch it was left with");
  CHECK(!p.e.onKeyUpdate(ku(ORG, g2, 1, p.os).c_str(), out), "and again to the other group");
  std::string c5 = cmdEnvelope("c-g1", "group", 3, gks3, "report loc", p.f.clock, p.f.clock + 300, p.dk.pub);
  CHECK(p.e.onCmdEnvelope(c5.data(), c5.size(), ex), "old group's key no longer accepted");
  JsonDocument info2;
  p.e.infoJson(info2.to<JsonObject>());
  CHECK(info2["grp"] == g2 && info2["ep"] == 1, "info.e2ee shows the new group");
  CHECK(runs == 2, "only valid commands executed");
}

static void testCommands() {
  Paired p;
  std::vector<std::string> ran;
  std::vector<std::string> argsSeen, idsSeen;
  CmdExec ex = [&](const std::string& id, const std::string& l, const std::string& a, std::string& o) {
    idsSeen.push_back(id);
    ran.push_back(l);
    argsSeen.push_back(a);
    o = "done: " + l;
    return true;
  };
  uint64_t t = p.f.clock;
  KeyPair other = key("user_aks");
  // the exact vector command (ts 1795800000, exp +600) at t+100
  p.f.clock = t + 100;
  std::string v = cmdEnvelope("cmd-0001", "group", 1, p.gks, "report loc", t, t + 600, p.dk.pub);
  CHECK(!p.e.onCmdEnvelope(v.data(), v.size(), ex) && ran.size() == 1 && ran[0] == "report loc",
        "group command executed");
  CHECK(idsSeen.size() == 1 && idsSeen[0] == "cmd-0001", "executor receives the command id (diag req)");
  const Msg* r = p.f.last("e2e/cmdresp");
  JsonDocument rd;
  CHECK(r && !deserializeJson(rd, p.c.open(*r)) && rd["id"] == "cmd-0001" && rd["ok"] == true &&
            rd["out"] == "done: report loc" && rd["ts"] == t + 100,
        "cmdresp envelope opens {id,cmd,ok,out,ts}");
  CHECK(p.e.onCmdEnvelope(v.data(), v.size(), ex) && ran.size() == 1, "replay refused");
  // replay after reboot (ring persisted)
  Engine e2(p.f);
  e2.begin();
  CHECK(e2.onCmdEnvelope(v.data(), v.size(), ex) && ran.size() == 1, "replay refused after reboot");

  // time window
  std::string late = cmdEnvelope("c-exp", "group", 1, p.gks, "report loc", t - 700, t - 100, p.dk.pub);
  CHECK(p.e.onCmdEnvelope(late.data(), late.size(), ex), "expired refused");
  std::string fut = cmdEnvelope("c-fut", "group", 1, p.gks, "report loc", p.f.clock + 61, p.f.clock + 300, p.dk.pub);
  CHECK(p.e.onCmdEnvelope(fut.data(), fut.size(), ex), "issued > 60 s in the future refused");
  std::string lng = cmdEnvelope("c-long", "group", 1, p.gks, "report loc", p.f.clock, p.f.clock + 601, p.dk.pub);
  CHECK(p.e.onCmdEnvelope(lng.data(), lng.size(), ex), "validity > 600 s refused");
  // clock unknown: time check skipped, ids still unique, validity structure still checked
  p.f.clock = 0;
  CHECK(p.e.onCmdEnvelope(late.data(), late.size(), ex), "clock unknown: older than a command already done: refused");
  std::string held = cmdEnvelope("c-held", "group", 1, p.gks, "report loc", t - 30, t + 270, p.dk.pub);
  {
    Engine re(p.f);  // the newest command time survives a restart
    re.begin();
    CHECK(re.onCmdEnvelope(late.data(), late.size(), ex), "clock unknown after a restart: still refused");
  }
  CHECK(!p.e.onCmdEnvelope(held.data(), held.size(), ex), "clock unknown: unseen newer command accepted");
  CHECK(p.e.onCmdEnvelope(held.data(), held.size(), ex), "clock unknown: seen id refused");
  CHECK(p.e.onCmdEnvelope(lng.data(), lng.size(), ex), "clock unknown: validity > 600 s still refused");
  p.f.clock = t + 100;
  size_t before = ran.size();

  // signer mix-ups and tampering
  std::string s1 = cmdEnvelope("c-s1", "org", 1, p.gks, "report loc", t, t + 300, p.dk.pub);
  CHECK(p.e.onCmdEnvelope(s1.data(), s1.size(), ex), "signer org with group key refused");
  std::string s2 = cmdEnvelope("c-s2", "group", 1, p.os, "report loc", t, t + 300, p.dk.pub);
  CHECK(p.e.onCmdEnvelope(s2.data(), s2.size(), ex), "signer group with org key refused");
  std::string s3 = cmdEnvelope("c-s3", "group", 1, other, "report loc", t, t + 300, p.dk.pub);
  CHECK(p.e.onCmdEnvelope(s3.data(), s3.size(), ex), "unknown signer key refused");
  std::string s4 = cmdEnvelope("c-s4", "group", 1, p.gks, "report loc", t, t + 300, other.pub);
  CHECK(p.e.onCmdEnvelope(s4.data(), s4.size(), ex), "not wrapped to our DK refused");
  std::string s5 = cmdEnvelope("c-s5", "group", 1, p.gks, "report loc", t, t + 300, p.dk.pub, "860710056784733");
  CHECK(p.e.onCmdEnvelope(s5.data(), s5.size(), ex), "command for another IMEI refused");
  std::string pid = "c-other";
  std::string s6 = cmdEnvelope("c-s6", "group", 1, p.gks, "report loc", t, t + 300, p.dk.pub, IMEI, &pid);
  CHECK(p.e.onCmdEnvelope(s6.data(), s6.size(), ex), "plaintext id != envelope id refused");
  JsonDocument tam;
  deserializeJson(tam, cmdEnvelope("c-s7", "group", 1, p.gks, "report loc", t, t + 300, p.dk.pub));
  tam["signer"] = "org";
  std::string s7;
  serializeJson(tam, s7);
  CHECK(p.e.onCmdEnvelope(s7.data(), s7.size(), ex), "relabelled signer refused");
  CHECK(ran.size() == before && p.f.count("e2e/cmdresp") == 2, "no execution / response for unauthenticated");

  // class check
  std::string a1 = cmdEnvelope("c-a1", "group", 1, p.gks, "dtc clear confirm", t, t + 300, p.dk.pub);
  CHECK(p.e.onCmdEnvelope(a1.data(), a1.size(), ex) && ran.size() == before, "admin command with group signer refused");
  JsonDocument ad;
  deserializeJson(ad, p.c.open(*p.f.last("e2e/cmdresp")));
  CHECK(ad["ok"] == false && ad["id"] == "c-a1", "refusal answered with cmdresp ok:false");
  std::string a2 = cmdEnvelope("c-a2", "org", 0, p.os, "dtc clear confirm", t, t + 300, p.dk.pub);
  CHECK(!p.e.onCmdEnvelope(a2.data(), a2.size(), ex) && ran.back() == "dtc clear confirm",
        "admin command with org signer executed");
  std::string a3 = cmdEnvelope("c-a3", "org", 0, p.os, "e2ee factory-reset confirm", t, t + 300, p.dk.pub);
  CHECK(p.e.onCmdEnvelope(a3.data(), a3.size(), ex) && ran.back() == "dtc clear confirm",
        "console-only e2ee command never runs remotely");
  std::string a4 = cmdEnvelope("c-a4", "group", 1, p.gks, "config set rpt_move_s 5", t, t + 300, p.dk.pub);
  CHECK(p.e.onCmdEnvelope(a4.data(), a4.size(), ex), "config set needs org");
  std::string a5 = cmdEnvelope("c-a5", "group", 1, p.gks, "pids", t, t + 300, p.dk.pub);
  CHECK(!p.e.onCmdEnvelope(a5.data(), a5.size(), ex) && ran.back() == "pids", "member command by group");

  // args reach the executor (alerts set, web portal docs/ALERTS.md §2)
  const char* cfg = "{\"v\":1,\"rev\":7,\"ignition\":true}";
  std::string al = cmdEnvelope("al-1", "group", 1, p.gks, "alerts set", t, t + 300, p.dk.pub, IMEI, nullptr, cfg);
  CHECK(!p.e.onCmdEnvelope(al.data(), al.size(), ex) && ran.back() == "alerts set" && argsSeen.back() == cfg,
        "alerts set by group: args passed to the executor");
  CHECK(argsSeen[argsSeen.size() - 2].empty(), "empty args object -> \"\"");
  // the largest config (4096 B) fits the RX buffer (8 KB) and the ciphertext limit
  {
    // args as a raw 4096-byte JSON string value inside an object keeps the exact size
    JsonDocument a;
    a["blob"] = std::string(4096 - 11, '7');  // {"blob":"..."} = exactly 4096 B
    std::string as;
    serializeJson(a, as);
    std::string id = "al-big-0123456789-0123456789-0123456789";  // uuid-sized id
    std::string bigEnv = cmdEnvelope(id, "org", 1, p.os, "alerts set", t, t + 300, p.dk.pub, IMEI, nullptr, as.c_str());
    printf("  max alerts set: args %u B -> CmdEnvelope %u B (RX buffer 8192)\n", (unsigned)as.size(),
           (unsigned)bigEnv.size());
    CHECK(as.size() >= 4096 && bigEnv.size() < 8191, "4 KB config envelope fits the 8 KB MQTT RX buffer");
    CHECK(!p.e.onCmdEnvelope(bigEnv.data(), bigEnv.size(), ex) && argsSeen.back() == as,
          "4 KB config accepted (ciphertext limit)");
  }
  // "alerts get" answer of a full config still seals (escaped quotes included)
  std::string outBig(4096, '1');
  for (int i = 0; i < 300; i++) outBig[i * 13] = '"';
  CmdExec exBig = [&](const std::string&, const std::string&, const std::string&, std::string& o) { o = outBig; return true; };
  int respBefore = p.f.count("e2e/cmdresp");
  std::string g1 = cmdEnvelope("al-get", "group", 1, p.gks, "alerts get", t, t + 300, p.dk.pub);
  CHECK(!p.e.onCmdEnvelope(g1.data(), g1.size(), exBig) && p.f.count("e2e/cmdresp") == respBefore + 1,
        "4 KB alerts get response sealed");
  const Msg* gr = p.f.last("e2e/cmdresp");
  CHECK(gr && gr->payload.size() < 8000, "cmdresp envelope below the bus limit");

  // ring of 256: the oldest id falls out
  Paired q;
  q.f.clock = t + 100;
  for (int i = 0; i < 257; i++) {
    std::string id = "r-" + std::to_string(i);
    std::string c = cmdEnvelope(id, "group", 1, q.gks, "ver", t, t + 300, q.dk.pub);
    q.e.onCmdEnvelope(c.data(), c.size(), ex);
  }
  std::string r0 = cmdEnvelope("r-0", "group", 1, q.gks, "ver", t, t + 300, q.dk.pub);
  std::string r256 = cmdEnvelope("r-256", "group", 1, q.gks, "ver", t, t + 300, q.dk.pub);
  CHECK(!q.e.onCmdEnvelope(r0.data(), r0.size(), ex), "ring keeps the last 256 ids (r-0 evicted)");
  CHECK(q.e.onCmdEnvelope(r256.data(), r256.size(), ex), "recent id still refused");
  // unpaired engine ignores commands
  Fake f;
  Engine e(f);
  e.begin();
  CHECK(e.onCmdEnvelope(v.data(), v.size(), ex) != nullptr && f.out.empty(), "unpaired: e2e commands ignored");
}

// §6.5: pairing pins the org key version from PairRequest.osv (default 1) and info
// reports it, so the portal can re-send rotations a tracker missed.
static void testPairOsv() {
  {
    Paired p;
    JsonDocument i;
    p.e.infoJson(i.to<JsonObject>());
    CHECK(i["osv"].as<uint64_t>() == 1, "default pairing pins org key version 1");
  }
  auto withOsv = [](const std::string& req, long long osv) {
    JsonDocument d;
    deserializeJson(d, req);
    d["osv"] = osv;
    std::string s;
    serializeJson(d, s);
    return s;
  };
  Bytes pc = hex(V["pairing"]["pairing_code_hex"].as<const char*>());
  KeyPair dk = key("device_dk"), ds = key("device_ds"), os = key("org_os"), gke = key("group_gke"),
          gks = key("group_gks");
  {
    Fake f;
    Engine e{f};
    provision(f);
    e.begin();
    f.clock = 1795800000;
    std::string r = withOsv(pairRequest(pc, dk.pub, ds.pub, os, gke, gks), 0);
    CHECK(e.onPair(r.data(), r.size()) != nullptr, "osv 0 refused at pairing");
  }
  Fake f;
  Engine e{f};
  provision(f);
  e.begin();
  f.clock = 1795800000;
  std::string r = withOsv(pairRequest(pc, dk.pub, ds.pub, os, gke, gks), 3);
  CHECK(e.onPair(r.data(), r.size()) == nullptr, "pairing with osv 3 accepted");
  JsonDocument i;
  e.infoJson(i.to<JsonObject>());
  CHECK(i["osv"].as<uint64_t>() == 3, "info reports pinned osv 3");
  KeyPair next = key("user_aks");
  auto rot = [&](uint64_t osv) {
    Bytes m = osRotateMsg(ORG, osv, next.pub);
    uint8_t sig[64];
    sign(os.d, m.data(), m.size(), sig);
    JsonDocument d;
    d["v"] = 1;
    d["org"] = ORG;
    d["osv"] = osv;
    d["os_pub"] = b64u(next.pub, 65);
    d["sig"] = b64u(sig, 64);
    std::string s;
    serializeJson(d, s);
    return s;
  };
  std::string out;
  CHECK(e.onOsRotate(rot(3).c_str(), out) != nullptr, "rotation to the pinned version refused");
  CHECK(e.onOsRotate(rot(4).c_str(), out) == nullptr, "rotation to osv 4 accepted");
  JsonDocument j;
  e.infoJson(j.to<JsonObject>());
  CHECK(j["osv"].as<uint64_t>() == 4, "info reports osv 4 after rotation");
}

static void testOsRotate() {
  Paired p;
  KeyPair next = key("user_aks");
  auto rot = [&](uint64_t osv, const KeyPair& signer, const KeyPair& nk) {
    Bytes m = osRotateMsg(ORG, osv, nk.pub);
    uint8_t sig[64];
    sign(signer.d, m.data(), m.size(), sig);
    JsonDocument d;
    d["v"] = 1;
    d["org"] = ORG;
    d["osv"] = osv;
    d["os_pub"] = b64u(nk.pub, 65);
    d["sig"] = b64u(sig, 64);
    std::string s;
    serializeJson(d, s);
    return s;
  };
  std::string out;
  CHECK(p.e.onOsRotate(rot(2, next, next).c_str(), out), "self-signed rotation refused");
  CHECK(!p.e.onOsRotate(rot(2, p.os, next).c_str(), out), "rotation signed by current OS accepted");
  CHECK(p.e.onOsRotate(rot(2, next, p.os).c_str(), out), "same version refused");
  CmdExec ex = [&](const std::string&, const std::string&, const std::string&, std::string& o) { o = "x"; return true; };
  uint64_t t = p.f.clock;
  std::string c1 = cmdEnvelope("o-1", "org", 2, p.os, "reboot", t, t + 300, p.dk.pub);
  std::string c2 = cmdEnvelope("o-2", "org", 2, next, "ver", t, t + 300, p.dk.pub);
  CHECK(p.e.onCmdEnvelope(c1.data(), c1.size(), ex) && !p.e.onCmdEnvelope(c2.data(), c2.size(), ex),
        "after rotation only the new org key is accepted");
  // keyupdate must now be signed by the new OS key
  KeyPair gke2, gks2;
  generateKeyPair(gke2);
  generateKeyPair(gks2);
  JsonDocument d;
  bundleJson(ORG, GRP, 2, gke2, gks2, p.os, d.to<JsonObject>());
  std::string b;
  serializeJson(d, b);
  CHECK(p.e.onKeyUpdate(b.c_str(), out), "bundle signed by the retired OS key refused");
}

static void testFactoryReset() {
  Paired p;
  JsonDocument a;
  p.e.infoJson(a.to<JsonObject>());
  std::string code1;
  p.e.pairingCode(code1);
  CHECK(p.e.factoryReset(), "factory reset");
  JsonDocument b;
  p.e.infoJson(b.to<JsonObject>());
  std::string code2;
  CHECK(!p.e.paired() && !p.f.lastPaired && b["paired"] == false && a["dk"] != b["dk"] && a["ds"] != b["ds"],
        "unpaired with new DK/DS");
  CHECK(p.e.pairingCode(code2) && code2 != code1, "new pairing code (IMEI kept)");
  CHECK(!p.f.store.count("pin") && !p.f.store.count("seen_n") && p.e.testKeptDeks() == 0, "pins, ring, DEKs erased");
  CHECK(!p.e.seal("loc", "{}", 2, 1, false, true), "after reset: withheld again");
  Engine e2(p.f);
  e2.begin();
  CHECK(!e2.paired(), "reset persists");
}

static void testRelease(bool canRemove) {
  Paired p;
  p.f.canRemove = canRemove;
  JsonDocument a;
  p.e.infoJson(a.to<JsonObject>());
  std::string code1, err;
  p.e.pairingCode(code1);
  CHECK(!p.e.release("other-org", err) && err == "org" && p.e.paired(), "release for another org refused");
  CHECK(!p.e.release("", err) && err == "args" && p.e.paired(), "empty org refused");
  int changes = p.f.changes;
  CHECK(p.e.release(ORG.c_str(), err), "release by the pinned org");
  JsonDocument b;
  p.e.infoJson(b.to<JsonObject>());
  std::string code2;
  CHECK(!p.e.paired() && !p.f.lastPaired && p.f.changes == changes + 1 && b["paired"] == false,
        "unpaired, state change published");
  CHECK(a["dk"] == b["dk"] && a["ds"] == b["ds"] && p.e.pairingCode(code2) && code2 == code1,
        "identity kept: same DK/DS and the SAME pairing code (label stays valid)");
  CHECK(p.e.testKeptDeks() == 0 && !p.e.seal("loc", "{}", 2, 1, false, true), "DEKs gone: data withheld again");
  CHECK(!p.e.release(ORG.c_str(), err) && err == "unpaired", "second release: unpaired");
  Engine e2(p.f);
  e2.begin();
  std::string code3;
  CHECK(!e2.paired() && e2.pairingCode(code3) && code3 == code1, "release persists, identity survives reboot");
  // the next owner pairs with the same label
  Bytes pc = hex(V["pairing"]["pairing_code_hex"].as<const char*>());
  std::string r = pairRequest(pc, p.dk.pub, p.ds.pub, p.os, p.gke, p.gks);
  CHECK(e2.onPair(r.data(), r.size()) == nullptr && e2.paired(), "paired again with the same code");
}

// "release grp <group>" (1.4.2): the server names the group the tracker reports, so it also
// works when the owner's account no longer exists.
static void testReleaseByGroup() {
  Paired p;
  JsonDocument a, b;
  p.e.infoJson(a.to<JsonObject>());
  std::string grp = a["grp"].as<const char*>(), code1, code2, err;
  p.e.pairingCode(code1);
  CHECK(!grp.empty(), "info reports the pinned group");
  CHECK(!p.e.release("other-group", err, true) && err == "grp" && p.e.paired(), "another group refused");
  CHECK(!p.e.release(ORG.c_str(), err, true) && err == "grp" && p.e.paired(), "org id is not a group id");
  CHECK(!p.e.release(grp.c_str(), err) && err == "org" && p.e.paired(), "group id is not an org id");
  CHECK(!p.e.release("", err, true) && err == "args" && !p.e.release(nullptr, err, true), "empty group refused");
  CHECK(!p.e.release(std::string(65, 'a').c_str(), err, true) && err == "args" && p.e.paired(), "too long refused");
  CHECK(p.e.release(grp.c_str(), err, true) && !p.e.paired(), "released by the pinned group");
  p.e.infoJson(b.to<JsonObject>());
  CHECK(a["dk"] == b["dk"] && a["ds"] == b["ds"] && p.e.pairingCode(code2) && code2 == code1, "label stays valid");
  CHECK(!p.e.release(grp.c_str(), err, true) && err == "unpaired", "second release: unpaired");
}

static void testClassifier() {
  using namespace cmdclass;
  CHECK(classify("status") == OPS_READ && classify("STATUS") == OPS_READ && classify("") == OPS_READ, "ops read");
  CHECK(classify("led") == MEMBER && classify("LED") == MEMBER && classify("led test") == OPS_ADMIN,
        "led: shows immobilizer state -> member; lamp test -> ops admin");
  CHECK(classify("live 60") == OPS_ADMIN && classify("live") == OPS_READ, "live: server may raise the loc rate");
  CHECK(classify("report loc") == OPS_READ && classify("logs 2000") == OPS_READ && classify("config get x") == OPS_READ,
        "ops read 2");
  CHECK(classify("reboot") == OPS_ADMIN && classify("ota http://x") == OPS_ADMIN &&
            classify("config set rpt_move_s 5") == OPS_ADMIN && classify("queue clear") == ADMIN,
        "ops admin");
  CHECK(classify("gnss") == MEMBER && classify("pids") == MEMBER && classify("dtc") == MEMBER &&
            classify("dtc read") == MEMBER && classify("gps") == MEMBER,
        "member");
  CHECK(classify("dtc clear confirm") == ADMIN && classify("at AT+CGNSSINFO") == ADMIN &&
            classify("can rescan") == ADMIN && classify("immobilize") == ADMIN,
        "admin");
  CHECK(classify("can send 7DF 0201") == LOCAL && classify("CAN sleeptest 5") == LOCAL && classify("can") == OPS_READ,
        "raw frames on the car's bus: USB only");
  // a line feed must never hide a command from its class (1.8.6)
  for (const char* l : {"\ne2ee pairing-code", "\r\ne2ee factory-reset confirm", "\nimmobilize on", "\nat AT+CPOF",
                        "config set\nimmob_gpio 9", "status\nreboot", "e2ee\x01info", "\x0b" "e2ee info", "status\x7f"})
    CHECK(classify(l) == LOCAL && !allowedPlain(classify(l), false) && !allowedPlain(classify(l), true) &&
              !allowedE2e(classify(l), false) && !allowedE2e(classify(l), true),
          "control characters: refused on every remote way");
  CHECK(classify("status\n") == OPS_READ && classify("reboot\r\n") == OPS_ADMIN && classify("config\tset\tx 1") == OPS_ADMIN,
        "a line end and tabs are fine");
  CHECK(e2eOnly("\nussd send *123#") && e2eOnly("\nimmobilize on"), "e2e-only is not fooled either");
  for (const char* k : {"mqtt_host evil", "MQTT_HOST2 evil", "mqtt_port 1", "mqtt_tls 0", "mqtt_user x", "topic_root x"}) {
    const std::string l = std::string("config set ") + k;
    CHECK(classify(l.c_str()) == ADMIN && !allowedPlain(classify(l.c_str()), true) && allowedPlain(classify(l.c_str()), false),
          "the server of a paired tracker: its owner only");
  }
  CHECK(classify("config set apn internet") == OPS_ADMIN, "apn stays with the service staff");
  CHECK(classify("alerts set") == MEMBER && classify("ALERTS get") == MEMBER && classify("alerts") == MEMBER,
        "alerts is a member command (never plaintext once paired)");
  CHECK(classify("release 7f0c") == OPS_ADMIN && classify("RELEASE x") == OPS_ADMIN && classify("release grp x") == OPS_ADMIN, "release: ops admin (server)");
  CHECK(classify("e2ee pairing-code") == LOCAL && classify("  E2EE info") == LOCAL, "local");
  CHECK(classify("factory info") == LOCAL && classify("factory finish confirm") == LOCAL, "factory local");
  // phase 3 (web portal docs/DIAGNOSTICS.md): diag = member; immobilize on/off = admin,
  // status = member; anything else under immobilize stays admin (fail closed)
  CHECK(classify("diag read") == MEMBER && classify("DIAG") == MEMBER, "diag is a member command");
  // car profiles (web portal docs/CAR_PROFILES.md §4): member, never plaintext - also unpaired
  CHECK(classify("car set") == MEMBER && classify("CAR get") == MEMBER && classify("car") == MEMBER, "car is a member command");
  CHECK(e2eOnly("car set") && e2eOnly("car get") && e2eOnly("Car clear") && e2eOnly("car test") && !e2eOnly("car"),
        "car set/get/test/clear only end-to-end encrypted");
  CHECK(classify("immobilize status") == MEMBER && classify("Immobilize STATUS") == MEMBER, "immobilize status member");
  CHECK(classify("immobilize on") == ADMIN && classify("immobilize off") == ADMIN && classify("immobilize foo") == ADMIN,
        "immobilize on/off admin");
  // relay wiring settings: USB console only (a wrong level/pin could cut a moving car)
  CHECK(classify("config set immob_gpio 9") == LOCAL && classify("config set IMMOB_ACTIVE_HIGH 0") == LOCAL &&
            classify("config set immob") == LOCAL && classify("config set rpt_move_s 5") == OPS_ADMIN &&
            classify("config get immob_gpio") == OPS_READ,
        "immobilizer wiring is local");
  // geo_url = where cell ids + Wi-Fi scans go: never from the ops server (1.4.1)
  CHECK(classify("config set geo_url https://evil.example/x") == ADMIN && classify("CONFIG SET GEO_URL x") == ADMIN &&
            e2eOnly("config set geo_url https://evil.example/x") && !e2eOnly("config set geo_after_s 60") &&
            classify("config set geo_after_s 60") == OPS_ADMIN && classify("config get geo_url") == OPS_READ &&
            allowedE2e(classify("config set geo_url x"), true) &&
            !allowedE2e(classify("config set geo_url x"), false),
        "geo_url is admin + e2e only");
  // e2e-only lines (never plaintext MQTT, even unpaired)
  CHECK(e2eOnly("immobilize on") && e2eOnly("IMMOBILIZE off") && e2eOnly("diag read") && !e2eOnly("immobilize status") &&
            e2eOnly("immobilize") && !e2eOnly("dtc clear confirm") && !e2eOnly("status"),
        "e2e-only commands");
  // Known Wi-Fi (services/uplink): the same split
  CHECK(classify("wifi set") == ADMIN && classify("WIFI test") == ADMIN && classify("wifi clear") == ADMIN &&
        classify("wifi get") == MEMBER && classify("wifi") == OPS_READ && e2eOnly("wifi set") && e2eOnly("wifi get") &&
        !e2eOnly("wifi"),
        "wifi command classes");
  // SIM (services/phone): USSD and SMS settings are admin + E2EE only; reading settings is
  // member; bare "phone" (counters) stays an ops read
  CHECK(classify("ussd send *123#") == ADMIN && classify("USSD cancel") == ADMIN && classify("phone set") == ADMIN &&
            classify("phone clear") == ADMIN && classify("phone get") == MEMBER && classify("phone") == OPS_READ &&
            e2eOnly("ussd send *123#") && e2eOnly("phone set") && e2eOnly("phone get") && !e2eOnly("phone") &&
            !allowedE2e(classify("ussd send *123#"), false) && allowedE2e(classify("ussd send *123#"), true),
        "SIM commands");
  CHECK(allowedPlain(OPS_READ, true) && allowedPlain(OPS_ADMIN, true) && !allowedPlain(MEMBER, true) &&
            !allowedPlain(ADMIN, true) && allowedPlain(MEMBER, false) && !allowedPlain(LOCAL, false),
        "plaintext gate");
  CHECK(allowedE2e(MEMBER, false) && allowedE2e(OPS_READ, false) && !allowedE2e(ADMIN, false) &&
            !allowedE2e(OPS_ADMIN, false) && allowedE2e(ADMIN, true) && !allowedE2e(LOCAL, true),
        "e2e gate");
  // remote password change: the password is never echoed or logged
  char safe[48];
  CHECK(classify("mqtt newpass abcdefgh") == OPS_ADMIN && classify("mqtt reconnect") == OPS_ADMIN && classify("mqtt") == OPS_READ,
        "mqtt newpass/reconnect are ops-admin");
  CHECK(redact("mqtt newpass Sup3r-Secret_pw", safe, sizeof safe) && !strcmp(safe, "mqtt newpass ***"), "newpass redacted");
  CHECK(redact("\nmqtt\nnewpass Sup3r-Secret_pw", safe, sizeof safe) && !strcmp(safe, "mqtt newpass ***"), "newpass redacted 2");
  CHECK(redact("MQTT NEWPASS x", safe, sizeof safe) && !strcmp(safe, "mqtt newpass ***"), "newpass redacted, any case");
  CHECK(redact("config set mqtt_pass hunter22", safe, sizeof safe) && !strcmp(safe, "config set mqtt_pass ***"),
        "config set mqtt_pass redacted");
  CHECK(redact("config set mqtt_pass_old x", safe, sizeof safe) && redact("config set apn_pass x", safe, sizeof safe) &&
            redact("config set sim_pin 1234", safe, sizeof safe) && !strcmp(safe, "config set sim_pin ***"),
        "all secret keys redacted");
  strcpy(safe, "untouched");
  CHECK(!redact("config set rpt_move_s 5", safe, sizeof safe) && !redact("mqtt reconnect", safe, sizeof safe) &&
            !redact("config get mqtt_pass", safe, sizeof safe) && !redact("status", safe, sizeof safe) &&
            !strcmp(safe, "untouched"),
        "other lines not redacted");
}

static void testSanitizer() {
  CHECK(privacy::sensitiveAtLine("+CGNSSINFO: 2,09,05,00,2346.8,N,09024.1,E") &&
            privacy::sensitiveAtLine("<< +CLBS: 0,23.78,90.40,550") && privacy::sensitiveAtLine("+CPSI: LTE,Online,470-02") &&
            privacy::sensitiveAtLine("+CEREG: 2,1,\"1A2B\",\"01A2B3C\",7"),
        "position / cell-id modem lines detected");
  CHECK(!privacy::sensitiveAtLine("OK") && !privacy::sensitiveAtLine(">> AT+CLBS=1") &&
            !privacy::sensitiveAtLine("+CSQ: 20,99") && !privacy::sensitiveAtLine("+CMQTTPUB: 0,0"),
        "other lines untouched");
  privacy::setPaired(false);
  {
    privacy::PlainRemoteScope s;
    CHECK(!privacy::redactOutput(), "unpaired: no redaction");
  }
  privacy::setPaired(true);
  CHECK(privacy::active() && !privacy::redactOutput(), "paired, console: logs redacted, output not");
  {
    privacy::PlainRemoteScope s;
    CHECK(privacy::redactOutput(), "paired, plaintext remote: output redacted");
  }
  CHECK(!privacy::redactOutput(), "scope ends");
  privacy::setPaired(false);
}

// The identity has two copies; one damaged copy never costs the pairing or the printed label.
static void testIdentityCopies() {
  Fake f;
  Engine e(f);
  e.begin();
  JsonDocument a;
  e.infoJson(a.to<JsonObject>());
  CHECK(f.store["id"] == f.store["id2"], "two copies from the start");
  auto same = [&](const char* what) {
    Engine x(f);
    JsonDocument b;
    const bool ok = x.begin();
    x.infoJson(b.to<JsonObject>());
    CHECK(ok && a["dk"] == b["dk"] && a["ds"] == b["ds"], what);
  };
  const Bytes good = f.store["id"];
  f.store.erase("id2");
  same("a tracker from before 1.8.4");
  CHECK(f.store["id2"] == good, "gets its second copy");
  f.store.erase("id");
  same("first copy lost");
  CHECK(f.store["id"] == good, "first copy repaired");
  f.store["id"][0] = 0xFF;
  same("first copy damaged");
  f.store["id2"].resize(3);
  same("second copy damaged");
  CHECK(f.store["id2"] == good, "second copy repaired");

  // both gone on a paired tracker: no new identity, nothing overwritten
  rec::Pin pin{};
  pin.ver = 1;
  f.save("pin", &pin, sizeof pin);
  f.store.erase("id");
  f.store.erase("id2");
  Engine p(f);
  CHECK(!p.begin() && !p.paired() && !f.store.count("id") && f.store.count("pin"), "paired: fails closed");
  f.store["id2"] = good;
  same("readable again at a later start");
  f.store.erase("id");
  f.store.erase("id2");
  Engine q(f);
  q.begin();
  CHECK(q.factoryReset() && f.store["id"] == f.store["id2"] && !f.store.count("pin"), "the reset is the way out");
  Engine r(f);
  CHECK(r.begin() && !r.paired(), "and works after the restart");
}

int main(int argc, char** argv) {
  const char* path = argc > 1 ? argv[1] : "../servotrix_gps_tracker_webportal/docs/e2ee-test-vectors.json";
  std::ifstream f(path);
  if (!f) { printf("cannot open %s\n", path); return 2; }
  std::stringstream ss;
  ss << f.rdbuf();
  if (deserializeJson(V, ss.str()) || V["version"] != 1) { printf("bad vectors %s\n", path); return 2; }
  IMEI = V["ids"]["imei"].as<std::string>();
  ORG = V["ids"]["org"].as<std::string>();
  GRP = V["ids"]["grp"].as<std::string>();
  rngInit();
  testIdentity();
  testIdentityCopies();
  testLabel();
  testPairing();
  testSealing();
  testKeyUpdate();
  testCommands();
  testPairOsv();
  testOsRotate();
  testFactoryReset();
  testRelease(true);
  testRelease(false);
  testReleaseByGroup();
  testClassifier();
  testSanitizer();
  printf("engine: %d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
