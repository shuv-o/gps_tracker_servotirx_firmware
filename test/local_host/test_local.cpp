// Host test: local link protocol core (src/services/local/local_proto.cpp) vs. the shared
// vectors (web portal docs/e2ee-test-vectors.json -> "local", E2EE_PROTOCOL.md §14).
//
// Drives the tracker side of a session exactly as the app would:
//   H1 hello (fixed app ephemeral + nc) -> H2 (fixed device ephemeral + nd injected), its
//   signature verified with the device key; H3 auth with the vector signature -> Ready,
//   session keys == expect_k_*; sealed frames == expect_body_hex both ways; byte-by-byte
//   feeding; replay, reflection, wrong epoch, wrong signer, unpaired, bad version, oversize
//   frames, garbage; org (admin) auth; advertising key + tags.
//
// Build + run: test/local_host/run.sh
#include <ArduinoJson.h>
#include <stdio.h>
#include <string.h>

#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "services/e2ee/e2ee_crypto.h"
#include "services/local/local_proto.h"

using namespace e2ee::crypto;
using local::Session;

static int g_fail = 0, g_pass = 0;
#define CHECK(cond, what)                                                         \
  do {                                                                            \
    if (cond) {                                                                   \
      g_pass++;                                                                   \
    } else {                                                                      \
      g_fail++;                                                                   \
      printf("FAIL  %s  (%s:%d)\n", what, __FILE__, __LINE__);                    \
    }                                                                             \
  } while (0)

static Bytes hex(const char* s) {
  Bytes b;
  for (size_t i = 0; s && s[i] && s[i + 1]; i += 2) {
    char t[3] = {s[i], s[i + 1], 0};
    b.push_back((uint8_t)strtoul(t, nullptr, 16));
  }
  return b;
}
static std::string toHex(const uint8_t* p, size_t n) {
  static const char H[] = "0123456789abcdef";
  std::string s;
  for (size_t i = 0; i < n; i++) {
    s += H[p[i] >> 4];
    s += H[p[i] & 15];
  }
  return s;
}

static JsonDocument V;
static KeyPair key(const char* name) {
  KeyPair kp;
  Bytes d = hex(V["keys"][name]["scalar"].as<const char*>());
  if (d.size() != 32 || !keyPairFromScalar(d.data(), kp)) {
    printf("bad key %s\n", name);
    exit(2);
  }
  return kp;
}

// Identity of the vector tracker: paired to ids.grp / ids.epoch, OS version 1.
struct VecIdentity : local::Identity {
  bool paired = true;
  uint64_t epoch, osv = 1;
  bool pins(local::Pins& p) override {
    p.paired = paired;
    p.imei = V["ids"]["imei"].as<std::string>();
    p.grp = V["ids"]["grp"].as<std::string>();
    p.epoch = epoch;
    p.osv = osv;
    memcpy(p.gks, key("group_gks").pub, 65);
    memcpy(p.os, key("org_os").pub, 65);
    return true;
  }
  bool signDs(const uint8_t* m, size_t n, uint8_t sig[64]) override { return sign(key("device_ds").d, m, n, sig); }
};

// Collects what the tracker writes and splits it into frame bodies.
struct Wire {
  local::FrameReader rd;
  std::vector<Bytes> bodies;
  bool fail = false;
  Session::Writer writer() {
    return [this](const uint8_t* p, size_t n) {
      if (fail) return false;
      rd.push(p, n);
      Bytes b;
      while (rd.next(b)) bodies.push_back(b);
      return true;
    };
  }
  JsonDocument plain(size_t i) {
    JsonDocument d;
    if (i < bodies.size() && bodies[i][0] == 0) deserializeJson(d, (const char*)bodies[i].data() + 1, bodies[i].size() - 1);
    return d;
  }
};

static Bytes framed(const std::string& json, uint8_t kind = 0) {
  Bytes body(1 + json.size()), out;
  body[0] = kind;
  memcpy(body.data() + 1, json.data(), json.size());
  local::frame(body.data(), body.size(), out);
  return out;
}
static Bytes framedBody(const Bytes& body) {
  Bytes out;
  local::frame(body.data(), body.size(), out);
  return out;
}

static std::string helloJson() {
  KeyPair ae = key("eph_local_app");
  Bytes nc = hex(V["local"]["nc_hex"]);
  return std::string("{\"t\":\"hello\",\"v\":1,\"ae\":\"") + b64u(ae.pub, 65) + "\",\"nc\":\"" + b64u(nc) + "\"}";
}
static std::string authJson(const char* signer, uint64_t ep, const char* sigB64) {
  char buf[256];
  snprintf(buf, sizeof buf, "{\"t\":\"auth\",\"signer\":\"%s\",\"ep\":%llu,\"sig\":\"%s\"}", signer,
           (unsigned long long)ep, sigB64);
  return buf;
}

// New session with the vector device ephemeral + nd injected; returns after H1.
static void start(Session& s, std::vector<std::string>& got) {
  s.testInject(key("eph_local_dev"), hex(V["local"]["nd_hex"]).data());
  Bytes h1 = framed(helloJson());
  s.feed(h1.data(), h1.size(), [&](const std::string& m) { got.push_back(m); });
}

static void testHandshake() {
  JsonVariantConst L = V["local"];
  VecIdentity id;
  id.epoch = V["ids"]["epoch"].as<uint64_t>();
  Wire w;
  Session s(id, w.writer());
  std::vector<std::string> got;
  start(s, got);
  CHECK(s.state() == Session::St::WaitAuth && w.bodies.size() == 1, "H2 sent after hello");
  JsonDocument h2 = w.plain(0);
  CHECK(h2["t"] == "hello" && h2["v"] == 1 && h2["imei"] == V["ids"]["imei"] && h2["grp"] == V["ids"]["grp"] &&
            h2["ep"] == V["ids"]["epoch"],
        "H2 fields");
  CHECK(h2["de"] == b64u(key("eph_local_dev").pub, 65) && h2["nd"] == b64u(hex(L["nd_hex"])), "H2 de/nd = injected");
  Bytes msg = hex(L["hello"]["expect_msg_hex"]), sig;
  CHECK(b64uDecode(h2["sig"] | "", sig) && sig.size() == 64 && verify(key("device_ds").pub, msg.data(), msg.size(), sig.data()),
        "H2 signature verifies over expect_msg_hex");

  Bytes h3 = framed(authJson("group", id.epoch, L["auth"]["sig"]));
  CHECK(s.feed(h3.data(), h3.size(), [&](const std::string& m) { got.push_back(m); }), "H3 accepted");
  CHECK(s.state() == Session::St::Ready && s.role() == local::Role::Member && s.takeJustReady() && !s.takeJustReady(),
        "Ready as member");
  uint8_t a2t[32], t2a[32];
  s.testKeys(a2t, t2a);
  CHECK(toHex(a2t, 32) == L["expect_k_a2t_hex"].as<std::string>(), "k_a2t");
  CHECK(toHex(t2a, 32) == L["expect_k_t2a_hex"].as<std::string>(), "k_t2a");

  std::string ready = L["t2a_frame0"]["plaintext"].as<std::string>();
  CHECK(s.send(ready) && w.bodies.size() == 2, "ready sealed");
  CHECK(toHex(w.bodies[1].data(), w.bodies[1].size()) == L["t2a_frame0"]["expect_body_hex"].as<std::string>(),
        "t2a frame0 == vector");

  // app frames 0 and 1, fed one byte at a time (BLE chunking must not matter)
  Bytes f0 = framedBody(hex(L["a2t_frame0"]["expect_body_hex"])), f1 = framedBody(hex(L["a2t_frame1"]["expect_body_hex"]));
  Bytes both = f0;
  both.insert(both.end(), f1.begin(), f1.end());
  bool alive = true;
  for (uint8_t b : both) alive = alive && s.feed(&b, 1, [&](const std::string& m) { got.push_back(m); });
  CHECK(alive && got.size() == 2, "two app frames decrypted");
  CHECK(got.size() == 2 && got[0] == L["a2t_frame0"]["plaintext"].as<std::string>() &&
            got[1] == L["a2t_frame1"]["plaintext"].as<std::string>(),
        "app plaintexts == vector");

  // a firmware piece shares the counter and arrives with its offset (§14.9)
  uint32_t pieceAt = 0;
  Bytes piece;
  s.setOnPiece([&](uint32_t at, const uint8_t* p, size_t n) {
    pieceAt = at;
    piece.assign(p, p + n);
  });
  JsonVariantConst fwf = L["a2t_fw_frame2"];
  Bytes f2 = framedBody(hex(fwf["expect_body_hex"]));
  CHECK(s.feed(f2.data(), f2.size(), [&](const std::string& m) { got.push_back(m); }) && got.size() == 2,
        "a piece is not a message");
  CHECK(pieceAt == fwf["offset"].as<uint32_t>() && piece == hex(fwf["piece_hex"]), "firmware piece == vector");

  // replay of frame 0 (counter is at 3 now) closes the session
  CHECK(!s.feed(f0.data(), f0.size(), [&](const std::string&) {}) && s.state() == Session::St::Closed &&
            !strcmp(s.closeReason(), "aead"),
        "replayed frame closes (aead)");
  CHECK(!s.send("{}"), "no send after close");
}

static void expectAuthFail(const char* what, const std::string& h3json, uint64_t pinnedEpoch = 0) {
  VecIdentity id;
  id.epoch = pinnedEpoch ? pinnedEpoch : V["ids"]["epoch"].as<uint64_t>();
  Wire w;
  Session s(id, w.writer());
  std::vector<std::string> got;
  start(s, got);
  Bytes h3 = framed(h3json);
  bool alive = s.feed(h3.data(), h3.size(), [&](const std::string&) {});
  JsonDocument e = w.plain(w.bodies.size() - 1);
  CHECK(!alive && s.state() == Session::St::Closed && e["t"] == "err" && e["e"] == "auth", what);
}

static void testRejections() {
  JsonVariantConst L = V["local"];
  uint64_t ep = V["ids"]["epoch"].as<uint64_t>();
  const char* gsig = L["auth"]["sig"];
  expectAuthFail("auth for another epoch rejected", authJson("group", ep + 1, gsig));
  expectAuthFail("auth with previous epoch rejected (tracker moved on)", authJson("group", ep, gsig), ep + 1);
  expectAuthFail("group signature presented as org rejected", authJson("org", 1, gsig));
  expectAuthFail("unknown signer rejected", authJson("member", ep, gsig));
  expectAuthFail("org signature with wrong OS version rejected", authJson("org", 2, L["auth_org"]["sig"]));
  std::string zero(86, 'A');
  expectAuthFail("zero signature rejected", authJson("group", ep, zero.c_str()));
  expectAuthFail("auth with string epoch rejected",
                 std::string("{\"t\":\"auth\",\"signer\":\"group\",\"ep\":\"1\",\"sig\":\"") + gsig + "\"}");

  {  // admin via OS
    VecIdentity id;
    id.epoch = ep;
    Wire w;
    Session s(id, w.writer());
    std::vector<std::string> got;
    start(s, got);
    Bytes h3 = framed(authJson("org", 1, L["auth_org"]["sig"]));
    CHECK(s.feed(h3.data(), h3.size(), [&](const std::string&) {}) && s.role() == local::Role::Admin, "org auth -> admin");
  }
  {  // unpaired tracker refuses
    VecIdentity id;
    id.epoch = ep;
    id.paired = false;
    Wire w;
    Session s(id, w.writer());
    Bytes h1 = framed(helloJson());
    CHECK(!s.feed(h1.data(), h1.size(), [&](const std::string&) {}) && w.plain(0)["e"] == "unpaired", "unpaired refuses");
  }
  {  // version
    VecIdentity id;
    id.epoch = ep;
    Wire w;
    Session s(id, w.writer());
    std::string j = helloJson();
    j.replace(j.find("\"v\":1"), 5, "\"v\":2");
    Bytes h1 = framed(j);
    CHECK(!s.feed(h1.data(), h1.size(), [&](const std::string&) {}) && w.plain(0)["e"] == "version", "v2 refused");
  }
  {  // sealed frame before the handshake, garbage JSON, oversize, zero length
    VecIdentity id;
    id.epoch = ep;
    Wire w1, w2;
    Session s1(id, w1.writer()), s2(id, w2.writer());
    Bytes sealedEarly = framed("xxxxxxxxxxxxxxxxxxxx", 1);
    CHECK(!s1.feed(sealedEarly.data(), sealedEarly.size(), [&](const std::string&) {}), "sealed before handshake closes");
    Bytes junk = framed("not json");
    CHECK(!s2.feed(junk.data(), junk.size(), [&](const std::string&) {}) && !strcmp(s2.closeReason(), "proto"),
          "garbage closes");
    Wire w3, w4;
    Session s3(id, w3.writer()), s4(id, w4.writer());
    uint8_t big[2] = {0x20, 0x01};  // 8193
    CHECK(!s3.feed(big, 2, [&](const std::string&) {}) && !strcmp(s3.closeReason(), "frame"), "oversize length closes");
    uint8_t zero2[2] = {0, 0};
    CHECK(!s4.feed(zero2, 2, [&](const std::string&) {}), "zero length closes");
  }
  {  // hello twice (state machine)
    VecIdentity id;
    id.epoch = ep;
    Wire w;
    Session s(id, w.writer());
    std::vector<std::string> got;
    start(s, got);
    Bytes h1 = framed(helloJson());
    CHECK(!s.feed(h1.data(), h1.size(), [&](const std::string&) {}), "second hello closes");
  }
  {  // fresh session without injection: random DE/nd differ between sessions
    VecIdentity id;
    id.epoch = ep;
    Wire w1, w2;
    Session s1(id, w1.writer()), s2(id, w2.writer());
    Bytes h1 = framed(helloJson());
    s1.feed(h1.data(), h1.size(), [&](const std::string&) {});
    s2.feed(h1.data(), h1.size(), [&](const std::string&) {});
    CHECK(w1.plain(0)["de"] != w2.plain(0)["de"] && w1.plain(0)["nd"] != w2.plain(0)["nd"], "fresh ephemerals per session");
  }
}

static void testAdv() {
  JsonVariantConst A = V["local"]["adv"];
  VecIdentity id;
  id.epoch = V["ids"]["epoch"].as<uint64_t>();
  local::Pins p;
  id.pins(p);
  uint8_t k[32], tag[8];
  CHECK(local::advKey(p, k) && toHex(k, 32) == A["expect_key_hex"].as<std::string>(), "adv key");
  for (JsonVariantConst s : A["slots"].as<JsonArrayConst>()) {
    local::advTag(k, s["slot"].as<uint64_t>(), tag);
    CHECK(toHex(tag, 8) == s["expect_tag_hex"].as<std::string>(), "adv tag");
  }
  CHECK(local::advSlot(0) == 0 && local::advSlot(1795800000) == 1995333, "adv slot");
  p.paired = false;
  CHECK(!local::advKey(p, k), "no adv key while unpaired");
}

// §14.7: unpaired tracker - claim tag vector and the plaintext pairing exchange.
struct PairIdentity : VecIdentity {
  const char* answer = nullptr;  // engine reason, nullptr = accept
  std::string gotReq;
  int calls = 0;
  const char* pair(const char* j, size_t n, std::string& resp) override {
    calls++;
    gotReq.assign(j, n);
    if (answer) return answer;
    resp = "{\"v\":1,\"imei\":\"x\",\"nd\":\"n\",\"mac\":\"m\",\"sig\":\"s\"}";
    paired = true;
    return nullptr;
  }
};

static void testClaim() {
  // PK = HKDF(PC, "svx-pair-salt-v1", tlv("svx-pair-v1", imei)) - E2EE_PROTOCOL §4
  std::string imei = V["ids"]["imei"].as<std::string>();
  Bytes pc = hex(V["pairing"]["pairing_code_hex"].as<const char*>());
  Tlv info("svx-pair-v1");
  info.str(imei);
  const char* salt = "svx-pair-salt-v1";
  uint8_t pk[32], tag[8];
  CHECK(hkdf(pc.data(), pc.size(), (const uint8_t*)salt, strlen(salt), info.data(), info.size(), pk, 32), "pk");
  local::claimTag(pk, imei, tag);
  CHECK(toHex(tag, 8) == V["local"]["claim"]["expect_tag_hex"].as<std::string>(), "claim tag vector");

  const std::string req = "{\"v\":1,\"imei\":\"" + imei + "\",\"nc\":\"abc\"}";
  {  // success: request handed to the engine verbatim, answer embedded, then Done
    PairIdentity id;
    id.paired = false;
    Wire w;
    Session s(id, w.writer());
    Bytes f = framed("{\"t\":\"pair\",\"v\":1,\"req\":" + req + "}");
    bool alive = s.feed(f.data(), f.size(), [](const std::string&) {});
    JsonDocument a = w.plain(0);
    CHECK(alive && s.state() == Session::St::Done && id.calls == 1, "pair accepted -> Done");
    JsonDocument rq;
    deserializeJson(rq, id.gotReq);
    CHECK(rq["imei"] == imei && rq["nc"] == "abc", "PairRequest passed to the engine");
    CHECK(a["t"] == "pair" && a["v"] == 1 && a["resp"]["sig"] == "s", "PairResponse sent in plain frame");
    Bytes h1 = framed(helloJson());
    CHECK(s.feed(h1.data(), h1.size(), [](const std::string&) {}) && w.bodies.size() == 1, "input after Done ignored");
  }
  struct Case {
    const char* engine;
    const char* code;
  } cases[] = {{"already paired", "paired"}, {"rate limited", "rate"}, {"mac", "auth"},
               {"bundle signature", "auth"}, {"json", "proto"}, {"storage", "busy"}};
  for (auto& c : cases) {
    PairIdentity id;
    id.paired = false;
    id.answer = c.engine;
    Wire w;
    Session s(id, w.writer());
    Bytes f = framed("{\"t\":\"pair\",\"v\":1,\"req\":" + req + "}");
    bool alive = s.feed(f.data(), f.size(), [](const std::string&) {});
    CHECK(!alive && s.state() == Session::St::Closed && w.plain(0)["e"] == c.code &&
              !strcmp(s.closeReason(), c.code),
          c.code);
  }
  {  // already paired: refused before the engine is asked
    PairIdentity id;
    id.epoch = 1;
    Wire w;
    Session s(id, w.writer());
    Bytes f = framed("{\"t\":\"pair\",\"v\":1,\"req\":" + req + "}");
    CHECK(!s.feed(f.data(), f.size(), [](const std::string&) {}) && id.calls == 0 && w.plain(0)["e"] == "paired",
          "paired tracker refuses pair");
  }
  const char* bad[] = {"{\"t\":\"pair\",\"v\":2,\"req\":{}}", "{\"t\":\"pair\",\"v\":1}",
                       "{\"t\":\"pair\",\"v\":1,\"req\":\"x\"}", "{\"t\":\"pair\",\"v\":true,\"req\":{}}"};
  for (const char* b : bad) {
    PairIdentity id;
    id.paired = false;
    Wire w;
    Session s(id, w.writer());
    Bytes f = framed(b);
    CHECK(!s.feed(f.data(), f.size(), [](const std::string&) {}) && id.calls == 0, "malformed pair refused");
  }
  {  // base Identity (no pair support) answers busy
    VecIdentity id;
    id.paired = false;
    Wire w;
    Session s(id, w.writer());
    Bytes f = framed("{\"t\":\"pair\",\"v\":1,\"req\":{}}");
    CHECK(!s.feed(f.data(), f.size(), [](const std::string&) {}) && w.plain(0)["e"] == "busy", "no pair support");
  }
  {  // pair is not accepted after hello
    PairIdentity id;
    id.epoch = V["ids"]["epoch"].as<uint64_t>();
    Wire w;
    Session s(id, w.writer());
    std::vector<std::string> got;
    start(s, got);
    Bytes f = framed("{\"t\":\"pair\",\"v\":1,\"req\":{}}");
    CHECK(!s.feed(f.data(), f.size(), [](const std::string&) {}) && id.calls == 0, "pair only as first message");
  }
}

// §14.8: the signature over handed-over records == the shared message, and binds the IMEI
static void testRelay() {
  JsonVariantConst R = V["relay"];
  struct Capture : VecIdentity {
    Bytes msg;
    bool signDs(const uint8_t* m, size_t n, uint8_t sig[64]) override {
      msg.assign(m, m + n);
      return VecIdentity::signDs(m, n, sig);
    }
  } id;
  std::string batch = R["batch"].as<std::string>(), imei = V["ids"]["imei"].as<std::string>();
  uint8_t sig[64];
  CHECK(batch.size() > 100 && local::signRelay(id, imei, batch.data(), batch.size(), sig), "relay signed");
  CHECK(toHex(id.msg.data(), id.msg.size()) == R["expect_msg_hex"].as<std::string>(), "relay message == vector");
  Bytes theirs;
  CHECK(b64uDecode(R["sig"] | "", theirs) && verify(key("device_ds").pub, id.msg.data(), id.msg.size(), theirs.data()),
        "vector signature verifies");
  CHECK(verify(key("device_ds").pub, id.msg.data(), id.msg.size(), sig), "own signature verifies");
}

int main(int argc, char** argv) {
  const char* path = argc > 1 ? argv[1] : "../servotrix_gps_tracker_webportal/docs/e2ee-test-vectors.json";
  std::ifstream f(path);
  if (!f) {
    printf("cannot open %s\n", path);
    return 2;
  }
  std::stringstream ss;
  ss << f.rdbuf();
  if (deserializeJson(V, ss.str()) || !V["local"].is<JsonObjectConst>()) {
    printf("bad JSON / no local vectors in %s\n", path);
    return 2;
  }
  rngInit();
  testHandshake();
  testRejections();
  testAdv();
  testClaim();
  testRelay();
  printf("%d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
