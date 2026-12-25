// Host test of "diag units" (src/services/obd/unit_scan.cpp): simulated cars with 29-bit and
// 11-bit diagnosis, and above all what the tracker must NOT send.
#include <ArduinoJson.h>
#include <stdio.h>
#include <string.h>

#include <map>
#include <set>

#include "services/obd/unit_scan.h"

using namespace unitscan;
typedef std::vector<uint8_t> Bytes;
static int g_fail = 0, g_pass = 0;
#define CHECK(c, what)                                      \
  do {                                                      \
    if (c) g_pass++;                                        \
    else { g_fail++; printf("FAIL %s:%d %s\n", __FILE__, __LINE__, what); } \
  } while (0)

struct Ecu {
  uint32_t rx;
  Bytes codes;  // full answer to 19 02, empty = refuses with nrc
  uint8_t nrc = 0x11;
  std::map<uint8_t, std::string> ids;  // 22 F1xx
};

struct Car {
  std::map<uint32_t, Ecu> ecus;  // by request id
  uint32_t clock = 1000, askMs = 70;
  std::vector<std::pair<uint32_t, Bytes>> sent;
  const char* stopWhy = nullptr;
  int stopAfter = -1;  // requests until stop() says stopWhy
  int fail = 0;        // R_TX_FAIL for everything

  Hooks hooks() {
    Hooks h;
    h.ask = [this](uint32_t tx, uint32_t rx, const uint8_t* q, uint8_t n, uint8_t* resp, size_t cap, uint32_t to,
                   uint32_t* from, uint8_t* nrc) -> int {
      sent.push_back({tx, Bytes(q, q + n)});
      clock += askMs;
      if (fail) return R_TX_FAIL;
      auto it = ecus.find(tx);
      if (it == ecus.end() || (rx && it->second.rx != rx)) return R_TIMEOUT;
      const Ecu& e = it->second;
      *from = e.rx;
      Bytes a;
      if (q[0] == 0x19) a = e.codes;
      else if (e.ids.count(q[2])) {
        a = {0x62, 0xF1, q[2]};
        for (char c : e.ids.at(q[2])) a.push_back((uint8_t)c);
      }
      if (a.empty()) {
        *nrc = q[0] == 0x19 ? e.nrc : 0x31;
        return R_NEGATIVE;
      }
      size_t k = a.size() < cap ? a.size() : cap;
      memcpy(resp, a.data(), k);
      return (int)k;
    };
    h.stop = [this]() -> const char* { return stopAfter >= 0 && (int)sent.size() >= stopAfter ? stopWhy : nullptr; };
    h.nowMs = [this]() { return clock; };
    return h;
  }

  void onlyReads() const {
    bool ok = true;
    for (auto& s : sent)
      ok &= (s.second.size() == 3) && ((s.second[0] == 0x19 && s.second[1] == 0x02) || (s.second[0] == 0x22 && s.second[1] == 0xF1));
    CHECK(ok, "nothing but 19 02 and 22 F1xx was sent");
  }
};

static void testDecode() {
  std::vector<Code> c;
  bool more = false;
  const uint8_t a[] = {0x59, 0x02, 0xFF, 0x92, 0x34, 0x13, 0x09, 0x40, 0x35, 0x00, 0x08, 0xC1, 0x00, 0x87, 0x40, 0, 0, 0, 0x09};
  CHECK(decodeCodes(a, sizeof a, c, 24, &more) && c.size() == 2 && !more, "wanted codes only");
  CHECK(!strcmp(c[0].c, "B1234-13") && c[0].status == 9 && !strcmp(c[1].c, "C0035-00"), "body and chassis code");
  c.clear();
  CHECK(decodeCodes(a, sizeof a, c, 1, &more) && c.size() == 1 && more, "limit is told");
  c.clear();
  const uint8_t none[] = {0x59, 0x02, 0xFF};
  CHECK(decodeCodes(none, 3, c, 24, nullptr) && c.empty(), "no codes is an answer");
  CHECK(!decodeCodes(none, 2, c, 24, nullptr) && !decodeCodes(a + 1, 4, c, 24, nullptr), "too short / other answer");
  CHECK(decodeCodes(a, 9, c, 24, nullptr) && c.size() == 1, "half a record is left out");
  const uint8_t n1[] = {0x62, 0xF1, 0x97, ' ', 'S', 'R', 'S', ' ', 0, 0xFF};
  CHECK(decodeName(n1, sizeof n1) == "SRS", "name trimmed");
  const uint8_t n2[] = {0x62, 0xF1, 0x97, 'A', 0x01};
  CHECK(decodeName(n2, sizeof n2).empty() && decodeName(n2, 3).empty(), "binary is no name");
}

static void test29bit() {
  Car car;
  car.ecus[0x18DA0EF1] = {0x18DAF10E, {0x59, 0x02, 0xFF}, 0, {{0x81, "37805-ABC"}}};
  car.ecus[0x18DA53F1] = {0x18DAF153, {0x59, 0x02, 0xFF, 0x92, 0x34, 0x13, 0x09}, 0, {{0x97, "PEDESTRIAN"}}};
  car.ecus[0x18DA28F1] = {0x18DAF128, {}, 0x7F, {}};
  Report r;
  r.ts = 5;
  r.req = "id-1";
  run(true, 500, Heard(), car.hooks(), r);
  CHECK(r.done && r.error.empty() && r.asked == 255 && r.units.size() == 3, "every address once");
  std::set<uint32_t> asked;
  for (auto& s : car.sent) asked.insert(s.first);
  CHECK(!asked.count(0x18DAF1F1), "never our own address");
  bool phys = true;
  for (uint32_t id : asked) phys &= (id & 0xFFFF00FF) == 0x18DA00F1;
  CHECK(phys, "only physical diagnostic addresses, no broadcast");
  car.onlyReads();
  JsonDocument d;
  CHECK(!deserializeJson(d, toJson(r)), "json");
  CHECK(d["units"][0]["addr"] == "18DAF10E" && d["units"][0]["st"] == "ok" && d["units"][0]["codes"].size() == 0 &&
            d["units"][0]["name"] == "37805-ABC", "unit without faults");
  CHECK(d["units"][1]["st"] == "refused" && d["units"][1]["nrc"] == "0x7F" && !d["units"][1]["codes"].is<JsonArray>(),
        "a refusal is not 'no faults'");
  CHECK(d["units"][2]["codes"][0]["c"] == "B1234-13" && d["units"][2]["codes"][0]["s"] == 9 &&
            d["units"][2]["name"] == "PEDESTRIAN", "unit with a fault");
  CHECK(d["done"] == true && d["asked"] == 255 && d["proto"] == "CAN29/500" && d["errors"].size() == 0, "head");
}

static void test11bit() {
  Car car;
  Bytes ok = {0x59, 0x02, 0xFF};
  car.ecus[0x7E0] = {0x7E8, ok, 0, {}};
  car.ecus[0x744] = {0x764, ok, 0, {}};  // 20 apart: 764 answers and must not be asked itself
  car.ecus[0x745] = {0x7E8, ok, 0, {}};  // the same unit behind a second address
  car.ecus[0x710] = {0x718, ok, 0, {}};  // in use by the car: stays unasked
  Heard heard;
  heard.add(0x710);
  heard.add(0x123);
  heard.add(0x18DAF10E);
  Report r;
  run(false, 500, heard, car.hooks(), r);
  std::set<uint32_t> asked;
  for (auto& s : car.sent) asked.insert(s.first);
  CHECK(r.done && r.units.size() == 2 && r.units[0].addr == 0x764 && r.units[1].addr == 0x7E8, "found by the answering id");
  CHECK(!asked.count(0x710) && !asked.count(0x7DF) && !asked.count(0x764), "in use, broadcast and answers not asked");
  bool range = true;
  for (uint32_t id : asked) range &= id >= 0x700 && id <= 0x7F7 && !(id & 8);
  CHECK(range && r.asked == 126, "diagnostic addresses only");
  car.onlyReads();
}

static void testStops() {
  Car car;
  car.stopWhy = "moving";
  car.stopAfter = 0;
  Report r;
  run(true, 500, Heard(), car.hooks(), r);
  CHECK(car.sent.empty() && !r.done && r.error == "moving", "moving: nothing is sent");
  Car b;
  b.ecus[0x18DA02F1] = {0x18DAF102, {0x59, 0x02, 0xFF}, 0, {}};
  b.stopWhy = "ignition off";
  b.stopAfter = 3;
  Report q;
  run(true, 500, Heard(), b.hooks(), q);
  CHECK(b.sent.size() == 3 && q.units.size() == 1 && q.error == "ignition off", "stops at once, keeps what it has");
  Car c;
  c.fail = 1;
  Report t;
  run(true, 500, Heard(), c.hooks(), t);
  CHECK(c.sent.size() == 3 && t.error == "bus fault", "bus without answer: three tries");
  Car e;
  e.askMs = 1000;
  Report u;
  run(true, 500, Heard(), e.hooks(), u);
  CHECK(e.clock - 1000 <= BUDGET_MS + 1000 && u.error == "timeout: report incomplete" && !u.done, "time limit");
}

static void testSize() {
  Car car;
  for (int a = 0; a < 0x80; a++) {
    Bytes x = {0x59, 0x02, 0xFF};
    for (int i = 0; i < 70; i++) x.insert(x.end(), {0x92, (uint8_t)i, 0x13, 0xFF});
    car.ecus[0x18DA00F1u | (a << 8)] = {0x18DAF100u | (uint32_t)a, x, 0, {{0x97, "ABCDEFGHIJKLMNOPQRSTUVWXYZ"}}};
  }
  Report r;
  r.ts = 0xFFFFFFFF;
  r.req = std::string(64, 'x');
  run(true, 500, Heard(), car.hooks(), r);
  size_t n = 0;
  for (auto& u : r.units) n += u.codes.size();
  std::string js = toJson(r);
  CHECK(r.units.size() == (size_t)MAX_UNITS && n == (size_t)MAX_CODES_ALL && r.units[0].more && r.units[39].more, "bounded");
  CHECK(r.error == "too many units" && !r.done, "said so");
  printf("largest report %u B\n", (unsigned)js.size());
  CHECK(js.size() <= 5600, "fits e2ee::MAX_PLAINTEXT");
}

int main() {
  testDecode();
  test29bit();
  test11bit();
  testStops();
  testSize();
  printf("units: %d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
