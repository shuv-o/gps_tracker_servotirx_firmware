// Host test of car profiles and of the ISO-TP exchange - see run.sh.
#include <ArduinoJson.h>
#include <stdio.h>

#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "services/e2ee/e2ee_crypto.h"
#include "services/fw_sig.h"
#include "services/obd/car_engine.h"
#include "services/obd/isotp.h"

static int fails = 0, checks = 0;
#define CHECK(c, what)                                                                \
  do {                                                                                \
    checks++;                                                                         \
    if (!(c)) { fails++; printf("FAIL line %d: %s\n", __LINE__, std::string(what).c_str()); } \
  } while (0)

typedef std::vector<uint8_t> Bytes;
static Bytes unhex(const std::string& h) {
  Bytes o;
  for (size_t i = 0; i + 1 < h.size(); i += 2) o.push_back((uint8_t)strtoul(h.substr(i, 2).c_str(), nullptr, 16));
  return o;
}

// ------------------------------------------------------------------ simulated bus
static uint32_t s_now = 1000;
uint32_t millis() { return s_now; }
bool Tcan4550::receive(CanFrame& f) {
  if (rx.empty() || (int32_t)(s_now - rx.front().first) < 0) return false;
  f = rx.front().second;
  rx.pop_front();
  return true;
}
bool Tcan4550::waitRx(uint32_t ms) { s_now += ms ? 1 : 0; return !rx.empty(); }

static CanFrame frame(uint32_t id, const char* hex) {
  CanFrame f{};
  f.id = id;
  f.ext = id > 0x7FF;
  f.dlc = 8;
  Bytes b = unhex(hex);
  memcpy(f.data, b.data(), std::min<size_t>(8, b.size()));
  return f;
}
static bool sentIs(const CanFrame& f, uint32_t id, const char* hex) {
  return f.id == id && f.ext == (id > 0x7FF) && f.dlc == 8 && !memcmp(f.data, unhex(hex).data(), 8);
}

static void testIsotp() {
  uint8_t r[64], nrc = 0;
  uint32_t from = 0;
  const uint8_t pid[] = {0x01, 0x0C}, vin[] = {0x09, 0x02}, did[] = {0x22, 0xBC, 0x03}, lid[] = {0x21, 0x13};
  {  // standard OBD, single frame, functional: other ids and late answers are skipped
    Tcan4550 c;
    c.onSend = [&](const CanFrame&) {
      c.rx.push_back({s_now + 2, frame(0x7CC, "04410C1AF8")});
      c.rx.push_back({s_now + 3, frame(0x7E8, "03410D20")});
      c.rx.push_back({s_now + 5, frame(0x7E8, "04410C1AF8")});
    };
    int k = isotp::request(c, false, 0x7DF, pid, 2, r, sizeof r, 0, 150, &from);
    CHECK(k == 4 && r[2] == 0x1A && from == 0x7E8, "functional single frame");
    CHECK(c.sent.size() == 1 && sentIs(c.sent[0], 0x7DF, "02010C0000000000"), "request frame unchanged");
  }
  {  // standard OBD, multi frame: flow control to response id - 8
    Tcan4550 c;
    c.onSend = [&](const CanFrame& f) {
      if (f.data[0] == 0x02) c.rx.push_back({s_now + 1, frame(0x7E8, "1014490201315A45")});
      if (f.data[0] == 0x30) {
        c.rx.push_back({s_now + 1, frame(0x7E8, "21342D3132333435")});
        c.rx.push_back({s_now + 2, frame(0x7E8, "2236370000000000")});
      }
    };
    int k = isotp::request(c, false, 0x7E0, vin, 2, r, sizeof r, 0x7E8, 150);
    CHECK(k == 20 && r[0] == 0x49 && r[3] == '1' && r[6] == '4', "multi frame reassembled");
    CHECK(c.sent.size() == 2 && sentIs(c.sent[1], 0x7E0, "3000000000000000"), "flow control frame unchanged");
  }
  {  // 29-bit multi frame
    Tcan4550 c;
    c.onSend = [&](const CanFrame& f) {
      if (f.data[0] == 0x02) c.rx.push_back({s_now + 1, frame(0x18DAF110, "100A490201414243")});
      if (f.data[0] == 0x30) c.rx.push_back({s_now + 1, frame(0x18DAF110, "2144454647000000")});
    };
    int k = isotp::request(c, true, 0x18DA10F1, vin, 2, r, sizeof r, 0x18DAF110, 150);
    CHECK(k == 10 && r[9] == 'G' && sentIs(c.sent[1], 0x18DA10F1, "3000000000000000"), "29-bit multi frame");
  }
  {  // refusal, time-out, lost frame
    Tcan4550 c;
    c.onSend = [&](const CanFrame&) { c.rx.push_back({s_now + 1, frame(0x7E8, "037F0112")}); };
    CHECK(isotp::request(c, false, 0x7E0, pid, 2, r, sizeof r, 0x7E8, 150, nullptr, &nrc) == isotp::NEGATIVE && nrc == 0x12,
          "refusal with its code");
    c.onSend = nullptr;
    uint32_t t = s_now;
    CHECK(isotp::request(c, false, 0x7E0, pid, 2, r, sizeof r, 0x7E8, 150) == isotp::TIMEOUT && s_now - t <= 152, "time-out");
    c.onSend = [&](const CanFrame& f) {
      if (f.data[0] == 0x02) c.rx.push_back({s_now + 1, frame(0x7E8, "1014490201315A45")});
      if (f.data[0] == 0x30) c.rx.push_back({s_now + 1, frame(0x7E8, "2236370000000000")});
    };
    CHECK(isotp::request(c, false, 0x7E0, vin, 2, r, sizeof r, 0x7E8, 150) == isotp::SEQUENCE, "lost frame noticed");
  }
  {  // a unit whose ids are 0x20 apart: flow control goes to ITS request id
    Tcan4550 c;
    c.onSend = [&](const CanFrame& f) {
      if (f.data[0] == 0x03) {
        c.rx.push_back({s_now + 1, frame(0x7E8, "0662BC0300000000")});  // engine unit: not ours
        c.rx.push_back({s_now + 2, frame(0x764, "100B62BC03010203")});
      }
      if (f.data[0] == 0x30) c.rx.push_back({s_now + 1, frame(0x764, "2104050607080000")});
    };
    int k = isotp::requestUnit(c, {0x744, 0x764, false, 0, 0}, did, 3, r, sizeof r, 300);
    CHECK(k == 11 && r[3] == 1 && r[10] == 8, "other id pair");
    CHECK(sentIs(c.sent[0], 0x744, "0322BC0300000000") && sentIs(c.sent[1], 0x744, "3000000000000000"), "frames to 0x744 only");
    uint8_t small[6];
    c.sent.clear();
    CHECK(isotp::requestUnit(c, {0x744, 0x764, false, 0, 0}, did, 3, small, sizeof small, 300) == 6, "cut to the buffer");
  }
  {  // extended addressing: address byte first in every frame, both directions
    Tcan4550 c;
    c.onSend = [&](const CanFrame& f) {
      if (f.data[1] == 0x02) {
        c.rx.push_back({s_now + 1, frame(0x758, "4103611307")});  // another unit behind the same id
        c.rx.push_back({s_now + 2, frame(0x758, "4003611305")});
      }
    };
    isotp::Unit u{0x750, 0x758, true, 0x40, 0x40};
    int k = isotp::requestUnit(c, u, lid, 2, r, sizeof r, 300);
    CHECK(k == 3 && r[2] == 5 && sentIs(c.sent[0], 0x750, "4002211300000000"), "extended addressing, single frame");
    c.sent.clear();
    c.onSend = [&](const CanFrame& f) {
      if (f.data[1] == 0x02) c.rx.push_back({s_now + 1, frame(0x612, "F110096113010203")});
      if (f.data[1] == 0x30) c.rx.push_back({s_now + 1, frame(0x612, "F121040506070000")});
    };
    k = isotp::requestUnit(c, {0x6F1, 0x612, true, 0x12, 0xF1}, lid, 2, r, sizeof r, 300);
    CHECK(k == 9 && r[2] == 1 && r[8] == 7 && sentIs(c.sent[1], 0x6F1, "1230000000000000"), "extended addressing, multi frame");
  }
  {  // "please wait" is granted once, so the standard values never get old
    Tcan4550 c;
    c.onSend = [&](const CanFrame&) {
      for (int i = 0; i < 8; i++) c.rx.push_back({s_now + 1 + i * 4000, frame(0x778, "037F2278")});
    };
    uint32_t t = s_now;
    int k = isotp::requestUnit(c, {0x770, 0x778, false, 0, 0}, did, 3, r, sizeof r, 300, &nrc);
    CHECK(k == isotp::NEGATIVE && nrc == 0x78 && s_now - t < 5500, "waiting is bounded");
  }
}

// ------------------------------------------------------------------ engine
struct Flash : car::Platform {
  const char* keys[1];
  bool has = false, failSave = false;
  int saves = 0;
  car::Record rec{};
  bool load(car::Record& r) override { if (has) r = rec; return has; }
  bool save(const car::Record& r) override {
    if (failSave) return false;
    rec = r;
    has = true;
    saves++;
    return true;
  }
  void erase() override { has = false; rec = car::Record{}; }
  bool verify(const uint8_t* t, size_t n, const uint8_t* sig) override { return fwsig::verifyCarProfile(t, n, sig, keys, 1); }
};

static std::string text(JsonDocument& d) { std::string s; serializeJson(d, s); return s; }
static std::string obd(car::Engine& e, uint32_t now) { JsonDocument d; e.obdJson(d.to<JsonObject>(), now); return text(d); }
static std::string info(car::Engine& e) { JsonDocument d; e.infoJson(d.to<JsonObject>()); return text(d); }

int main(int, char** argv) {
  std::ifstream f(argv[1]);
  std::stringstream ss;
  ss << f.rdbuf();
  JsonDocument V;
  if (deserializeJson(V, ss.str())) { printf("cannot read vectors %s\n", argv[1]); return 2; }
  const std::string prof = V["profile"], p = V["p"], sig = V["sig"], key = V["key"];

  testIsotp();

  // --- parser and decoder against the shared vectors
  auto P = std::make_unique<car::Profile>();
  CHECK(!car::parse(prof.data(), prof.size(), *P), "vector profile is valid");
  CHECK(P->nReq == 4 && P->nSig == 8 && P->rev == 3 && P->req[1].every == 30 && P->req[2].every == 10, "fields and defaults");
  CHECK(P->req[2].hasX && P->req[2].x == 0x40 && P->req[2].y == 0x40 && P->req[3].tx == 0x18DA0EF1, "addresses");
  int n = 0;
  auto Q = std::make_unique<car::Profile>();
  for (JsonObject b : V["invalid"].as<JsonArray>()) {
    std::string t = b["text"], want = b["error"];
    const char* e = car::parse(t.data(), t.size(), *Q);
    CHECK(e && want == e, want + " expected, got " + (e ? e : "valid") + ": " + t.substr(0, 100));
    n++;
  }
  CHECK(n >= 50, "refused profiles present");
  for (JsonObject d : V["decode"].as<JsonArray>()) {
    const car::Request& r = P->req[d["req"].as<int>()];
    Bytes a = unhex(d["resp"].as<std::string>());
    JsonDocument got;
    got.to<JsonObject>();
    for (int k = r.first; k < r.first + r.n; k++) {
      char v[24];
      if (car::decode(r, P->sig[k], a.data(), (int)a.size(), v)) got[(const char*)P->sig[k].key] = (const char*)v;
    }
    CHECK(got.as<JsonObject>() == d["values"].as<JsonObject>(), "decode " + d["resp"].as<std::string>() + " -> " + text(got));
  }
  // every cut of every profile text is refused, never a crash (ASan)
  for (size_t i = 0; i < prof.size(); i++) CHECK(car::parse(prof.data(), i, *Q), "cut profile refused");

  // --- commands
  Flash fl;
  fl.keys[0] = key.c_str();
  auto E = std::make_unique<car::Engine>(fl);
  car::Engine& e = *E;
  e.begin();
  std::string out;
  const std::string set = "{\"p\":\"" + p + "\",\"sig\":\"" + sig + "\"}";
  CHECK(e.command("get", "", out) && out == "{}" && !e.active(), "no profile yet");
  CHECK(!e.command("test", "", out) && out == "no profile", "nothing to test");
  for (const char* a : {"", "[]", "{}", "{\"p\":1,\"sig\":2}", "{\"p\":\"A\",\"sig\":\"B\"}"})
    CHECK(!e.command("set", a, out) && out == "invalid args", std::string("args ") + a);
  CHECK(!e.command("set", set.substr(0, set.size() - 1) + ",\"z\":1}", out) && out == "invalid args", "unknown argument");
  std::string other = prof;
  other.replace(other.find("22BC03"), 6, "22BC04");
  std::string forged = "{\"p\":\"" + e2ee::crypto::b64u((const uint8_t*)other.data(), other.size()) + "\",\"sig\":\"" + sig + "\"}";
  CHECK(!e.command("set", forged, out) && out == "bad signature" && !fl.has, "changed profile refused");
  fl.failSave = true;
  CHECK(!e.command("set", set, out) && out == "storage error" && !e.active(), "flash failure: nothing changes");
  fl.failSave = false;
  uint32_t gen = e.generation();
  CHECK(e.command("set", set, out) && out == "set test-suv-2022 rev 3" && e.active() && e.generation() != gen, "set");
  uint32_t ids[16];
  CHECK(e.answerIds(ids, 16) == 3 && ids[0] == 0x778 && ids[1] == 0x7CC && ids[2] == 0x758, "11-bit answer ids for the filter");
  CHECK(!e.command("set", forged, out) && e.active(), "a refused profile leaves the current one");
  CHECK(e.command("get", "", out) && out.find("\"st\":\"testing\"") != std::string::npos &&
            out.find("{\"tx\":\"18DA0EF1\",\"q\":\"222610\",\"st\":\"wait\"}") != std::string::npos, out);

  // --- listens before it sends anything; ids the car uses itself are never asked
  {
    car::Request q;
    uint32_t k, now = 5000;
    CHECK(e.mustListen() && !e.next(now, true, q, k), "nothing is asked before listening");
    CHECK(e.requestIds(ids, 16) == 3 && ids[0] == 0x770 && ids[1] == 0x7C4 && ids[2] == 0x750, "ids to listen for");
    uint32_t used[] = {0x770, 0x7C4};
    e.listened(e.generation() - 1, used, 0);
    CHECK(e.mustListen(), "result for an older profile ignored");
    e.listened(e.generation(), used, 2);
    CHECK(!e.mustListen() && e.next(now, true, q, k) && q.tx == 0x750, "used ids skipped");
    CHECK(e.command("test", "", out) && e.mustListen(), "\"car test\" listens again");
    e.listened(e.generation(), used, 2);
    e.next(now, true, q, k);
    e.suspend();
    Bytes ok = unhex("611305");
    e.result(k, ok.data(), 3, false, now);
    CHECK(!e.next(now + 60000, true, q, k) && obd(e, now) == "{}", "bus fault: silent for this drive");
    e.drive();
    CHECK(e.mustListen(), "every drive listens first");
    e.listened(e.generation(), nullptr, 0);
  }

  // --- testing: only while standing
  car::Request r;
  uint32_t tok, t = 0xFFFFF000u;  // the clock wraps during the test
  CHECK(!e.next(t, false, r, tok), "no test while driving");
  CHECK(e.next(t, true, r, tok) && r.tx == 0x770, "first question");
  Bytes door = unhex("62BC030000000020");
  CHECK(!e.result(tok, door.data(), door.size(), false, t), "other questions still wait");
  CHECK(obd(e, t) == "{\"car\":{\"id\":\"test-suv-2022\",\"v\":{\"door_fl\":\"1\",\"door_fr\":\"0\"}}}", obd(e, t));
  CHECK(!e.next(t + 100, true, r, tok), "gap between questions");
  t += 200;
  CHECK(e.next(t, true, r, tok) && r.tx == 0x7C4, "second question");
  e.result(tok, nullptr, isotp::NEGATIVE, true, t);  // refused: given up at once
  t += 200;
  CHECK(e.next(t, true, r, tok) && r.tx == 0x750, "third question");
  Bytes impossible = unhex("61130F");
  for (int i = 0; i < 3; i++) {
    CHECK(e.next(t, true, r, tok) || i == 0, "try again");
    if (r.tx == 0x750) e.result(tok, impossible.data(), 3, false, t);
    t += 200;
    if (e.next(t, true, r, tok) && r.tx == 0x18DA0EF1) e.result(tok, nullptr, isotp::TIMEOUT, false, t);
    t += 2000;
  }
  // door question is due again (5 s) and asked while driving
  int doorAsked = 0;
  for (int i = 0; i < 40; i++, t += 500)
    if (e.next(t, true, r, tok)) {
      if (r.tx == 0x770) { doorAsked++; e.result(tok, door.data(), door.size(), false, t); }
      else e.result(tok, nullptr, isotp::TIMEOUT, false, t);
    }
  CHECK(doorAsked >= 3 && doorAsked <= 5, "asked every 5 s: " + std::to_string(doorAsked));
  CHECK(info(e) == "{\"car\":{\"id\":\"test-suv-2022\",\"rev\":3,\"st\":\"ready\",\"ok\":[\"door_fl\",\"door_fr\"]}}", info(e));
  CHECK(e.summary().find("suv") == std::string::npos, "console summary does not name the car");

  // --- old values disappear, a silent unit is given up
  CHECK(obd(e, t + 30000) == "{}", "old values are not reported");
  int failed = 0;
  for (int i = 0; i < 100; i++, t += 1000)
    if (e.next(t, false, r, tok)) { failed++; e.result(tok, nullptr, isotp::TIMEOUT, false, t); }
  CHECK(failed == 5, "given up after 5 failures: " + std::to_string(failed));
  e.drive();
  e.listened(e.generation(), nullptr, 0);
  CHECK(e.next(t, true, r, tok) && r.tx == 0x770, "next drive: tested again");

  // an answer that arrives after a new profile is dropped
  CHECK(e.command("set", set, out), "set again");
  e.listened(e.generation(), nullptr, 0);
  e.result(tok, door.data(), door.size(), false, t);
  CHECK(obd(e, t) == "{}", "late answer dropped");

  // --- bound to one car
  uint8_t A[8] = {1}, B[8] = {2}, none[8] = {0};
  int saves = fl.saves;
  e.setCar(none);
  CHECK(fl.saves == saves, "no VIN: not bound");
  e.setCar(A);
  e.setCar(A);
  CHECK(fl.saves == saves + 1 && !memcmp(fl.rec.car, A, 8), "bound to the first car, saved once");
  t += 1000;
  CHECK(e.next(t, true, r, tok), "asks in its car");
  e.setCar(B);
  CHECK(!e.next(t, true, r, tok) && obd(e, t) == "{}" && info(e).find("other_car") != std::string::npos, "silent in another car");
  e.setCar(A);
  CHECK(e.next(t, true, r, tok), "works again when it is back");

  // --- restart, damaged file, withdrawn key
  {
    auto E2 = std::make_unique<car::Engine>(fl);
    E2->begin();
    CHECK(E2->active(), "profile survives a restart");
    E2->listened(E2->generation(), nullptr, 0);
    CHECK(E2->next(t, true, r, tok), "asks after a restart");
    E2->setCar(B);
    CHECK(!E2->next(t, true, r, tok), "binding survives a restart");
    Flash bad = fl;
    bad.rec.text[20] ^= 1;
    auto E3 = std::make_unique<car::Engine>(bad);
    E3->begin();
    CHECK(!E3->active() && !bad.has, "damaged file dropped");
  }
  CHECK(e.command("clear", "", out) && out == "cleared" && !fl.has && !e.active() && e.answerIds(ids, 16) == 0, "clear");
  CHECK(obd(e, t) == "{}" && info(e) == "{}" && !e.next(t, true, r, tok), "nothing left");
  CHECK(!e.command("write", "", out) && out.rfind("usage", 0) == 0, "unknown sub-command");

  printf("car: %d checks, %d failed\n", checks, fails);
  return fails ? 1 : 0;
}
