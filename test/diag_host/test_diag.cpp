// Host test: full vehicle diagnosis (src/services/obd/diag_engine.cpp), web portal
// docs/DIAGNOSTICS.md §1.
//
// A simulated vehicle answers physical requests per ECU from a table of recorded /
// synthetic (already ISO-TP reassembled) CAN responses; unknown requests get a negative
// response (NRC 0x12), like a real ECU. A fake clock advances per request. Covers every
// decoder, the whole sequence with 2 ECUs (spark engine + transmission), the compression
// monitor set, errors, the time budget, the size cap and truncation order, and the gate.
#include <ArduinoJson.h>
#include <stdio.h>
#include <string.h>

#include <map>
#include <string>
#include <vector>

#include "services/obd/diag_engine.h"

using namespace diag;

static int g_fail = 0, g_pass = 0;
#define CHECK(cond, what)                                                         \
  do {                                                                            \
    if (cond) { g_pass++; }                                                       \
    else { g_fail++; printf("FAIL  %s  (%s:%d)\n", what, __FILE__, __LINE__); }   \
  } while (0)

typedef std::vector<uint8_t> Bytes;

static Bytes cat(std::initializer_list<uint8_t> head, const char* ascii = "", size_t asciiLen = 0) {
  Bytes b(head);
  b.insert(b.end(), ascii, ascii + asciiLen);
  return b;
}

struct Vehicle {
  std::map<std::pair<uint32_t, Bytes>, Bytes> resp;
  std::map<std::pair<uint32_t, Bytes>, int> errs;  // forced results (timeout ...)
  uint32_t clock = 1000, costMs = 20;
  int requests = 0;
  void on(uint32_t ecu, Bytes req, Bytes r) { resp[{ecu, req}] = r; }
  void err(uint32_t ecu, Bytes req, int code) { errs[{ecu, req}] = code; }
  Request fn() {
    return [this](uint32_t rx, const uint8_t* q, uint8_t n, uint8_t* out, size_t cap, uint32_t) {
      requests++;
      clock += costMs;
      Bytes key(q, q + n);
      auto e = errs.find({rx, key});
      if (e != errs.end()) return e->second;
      auto it = resp.find({rx, key});
      if (it == resp.end()) return (int)R_NEGATIVE;
      size_t k = it->second.size() < cap ? it->second.size() : cap;
      memcpy(out, it->second.data(), k);
      return (int)k;
    };
  }
};

// ------------------------------------------------------------------ decoders
static void testDecoders() {
  char c[6];
  dtcCode(0x03, 0x01, c);
  CHECK(!strcmp(c, "P0301"), "dtc P0301");
  dtcCode(0x44, 0x20, c);
  CHECK(!strcmp(c, "C0420"), "dtc C0420");
  dtcCode(0xC1, 0x00, c);
  CHECK(!strcmp(c, "U0100"), "dtc U0100");
  CHECK(ecuName(false, 0x7E8) == "7E8" && ecuName(true, 0x18DAF110) == "18DAF110", "ecu names");

  // PID 01: B = 0x07 (common supported), C = 0x65, D = 0x01 (catalyst incomplete), spark
  uint8_t d[4] = {0x81, 0x07, 0x65, 0x01};
  uint16_t s, i;
  CHECK(!decodeMonitors(d, &s, &i) && s == (0x07 | (0x65 << 3)) && i == (0x01 << 3), "spark monitors decoded");
  uint8_t dz[4] = {0x00, 0x7F, 0x00, 0x00};  // B: compression bit + misfire..components incomplete
  CHECK(decodeMonitors(dz, &s, &i) && s == 0x07 && i == 0x07, "compression flag + common incomplete");
  CHECK(!strcmp(monitorName(false, 3), "catalyst") && !strcmp(monitorName(false, 10), "egr") &&
            !strcmp(monitorName(true, 3), "nmhc_catalyst") && !monitorName(true, 5) && !monitorName(true, 7) &&
            !strcmp(monitorName(true, 9), "pm_filter") && !strcmp(monitorName(true, 0), "misfire") &&
            !monitorName(false, 11),
        "J1979 monitor names per ignition type");

  uint8_t bm[32] = {0};
  uint8_t bits[4] = {0x80, 0x00, 0x00, 0x01};  // PID base+1 and base+32
  decodeSupported(bits, 0x20, bm);
  CHECK(isSupported(bm, 0x21) && isSupported(bm, 0x40) && !isSupported(bm, 0x22) && !isSupported(bm, 0x20),
        "supported bitmap ranges");
  uint8_t all[4] = {0xFF, 0xFF, 0xFF, 0xFF};
  uint8_t bm2[32] = {0};
  decodeSupported(all, 0xE0, bm2);
  CHECK(isSupported(bm2, 0xFF) && !isSupported(bm2, 0xE0), "last range stops at 0xFF");

  // Mode 06: unsigned record pass + fail, signed unit (0x96 = temperature, signed)
  Bytes m6 = {0x46, 0x01, 0x80, 0x0B, 0x00, 0x78, 0x00, 0x00, 0x01, 0x2C,
              0x01, 0x81, 0x0B, 0x01, 0xF4, 0x00, 0x00, 0x01, 0x2C};
  std::vector<TestResult> tr;
  CHECK(decodeMode06(m6.data(), (int)m6.size(), 0x01, 0x7E8, tr, 10) == 2 && tr[0].tid == 0x80 && tr[0].value == 120 &&
            tr[0].max == 300 && tr[0].pass && tr[1].value == 500 && !tr[1].pass,
        "mode06 unsigned records, pass = min <= value <= max");
  Bytes s6 = {0x46, 0x02, 0x01, 0x96, 0xFF, 0xF6, 0xFF, 0xEC, 0x00, 0x0A};  // -10 in [-20, 10]
  tr.clear();
  CHECK(decodeMode06(s6.data(), (int)s6.size(), 0x02, 0x7E8, tr, 10) == 1 && tr[0].value == -10 && tr[0].min == -20 &&
            tr[0].pass && unitSigned(0x96) && !unitSigned(0x0B),
        "mode06 signed unit ids");
  tr.clear();
  CHECK(decodeMode06(m6.data(), (int)m6.size(), 0x02, 0x7E8, tr, 10) == -1 && tr.empty(), "mode06 other MID refused");
  CHECK(decodeMode06(m6.data(), (int)m6.size(), 0x01, 0x7E8, tr, 1) == 1 && tr.size() == 1, "mode06 respects max");
  Bytes bad = {0x47, 0x01};
  CHECK(decodeMode06(bad.data(), 2, 0x01, 0x7E8, tr, 10) == -1, "mode06 wrong service refused");

  // Mode 09
  char vin[18] = "";
  Bytes v1 = cat({0x49, 0x02, 0x01}, "JTDBR32E720123456", 17);
  Bytes v2 = cat({0x49, 0x02}, "JTDBR32E720123456", 17);
  Bytes v3 = cat({0x49, 0x02, 0x01, 0x00, 0x00, 0x00}, "JTDBR32E720123456", 17);
  CHECK(decodeVin(v1.data(), (int)v1.size(), vin) && !strcmp(vin, "JTDBR32E720123456"), "VIN with NODI");
  CHECK(decodeVin(v2.data(), (int)v2.size(), vin) && decodeVin(v3.data(), (int)v3.size(), vin) &&
            !strcmp(vin, "JTDBR32E720123456"),
        "VIN without NODI / padded");
  Bytes v4 = cat({0x49, 0x02, 0x01}, "JTDBR32E72012345", 16);
  CHECK(!decodeVin(v4.data(), (int)v4.size(), vin), "short VIN refused");
  Bytes nm = cat({0x49, 0x0A, 0x01}, "ECM\0-EngineControl\0\0", 20);
  CHECK(decodeEcuName(nm.data(), (int)nm.size()) == "ECM-EngineControl", "ECU name (NUL separators stripped)");
  Bytes nm2 = cat({0x49, 0x0A}, "TCM\0-TransmissionCtrl", 21);
  CHECK(decodeEcuName(nm2.data(), (int)nm2.size()) == "TCM-TransmissionCtrl", "ECU name without NODI");
  Bytes cal = cat({0x49, 0x04, 0x03}, "37805RNAA720\0\0\0\0" "37805-XYZ-0100\0\0" "\0\0\0\0\0\0\0\0\0\0\0\0\0\0\0\0", 48);
  std::vector<std::string> items;
  CHECK(decodeCalIds(cal.data(), (int)cal.size(), items, 4) == 2 && items[0] == "37805RNAA720" &&
            items[1] == "37805-XYZ-0100",
        "CAL IDs: 3 items (multi-frame payload), empty one skipped");
  items.clear();
  CHECK(decodeCalIds(cal.data(), (int)cal.size(), items, 1) == 1, "CAL IDs respect max");
  Bytes cvn = {0x49, 0x06, 0x02, 0x1A, 0x2B, 0x3C, 0x4D, 0x00, 0x00, 0xBE, 0xEF};
  items.clear();
  CHECK(decodeCvns(cvn.data(), (int)cvn.size(), items, 4) == 2 && items[0] == "0x1A2B3C4D" && items[1] == "0x0000BEEF",
        "CVNs");
  Bytes cvn2 = {0x49, 0x06, 0x1A, 0x2B, 0x3C, 0x4D};  // no NODI
  items.clear();
  CHECK(decodeCvns(cvn2.data(), (int)cvn2.size(), items, 4) == 1 && items[0] == "0x1A2B3C4D", "CVN without NODI");
}

// ------------------------------------------------------------------ simulated vehicle
static const uint32_t ECM = 0x7E8, TCM = 0x7E9;

static void spark(Vehicle& v) {
  // DTCs
  v.on(ECM, {0x03}, {0x43, 0x01, 0x03, 0x01});
  v.on(ECM, {0x07}, {0x47, 0x00});
  v.on(ECM, {0x0A}, {0x4A, 0x01, 0x03, 0x01});
  v.on(TCM, {0x03}, {0x43, 0x00});
  v.on(TCM, {0x07}, {0x47, 0x01, 0x07, 0x00});  // pending P0700
  v.err(TCM, {0x0A}, R_NEGATIVE);              // older TCM: no permanent DTCs
  // readiness: MIL on; misfire/fuel/components + catalyst, evap, o2, o2 heater; catalyst incomplete
  v.on(ECM, {0x01, 0x01}, {0x41, 0x01, 0x81, 0x07, 0x65, 0x01});
  v.on(TCM, {0x01, 0x01}, {0x41, 0x01, 0x00, 0x04, 0x00, 0x00});
  v.on(ECM, {0x01, 0x41}, {0x41, 0x41, 0x00, 0x07, 0x61, 0x01});  // evap not enabled this cycle
  v.on(ECM, {0x01, 0x30}, {0x41, 0x30, 0x0C});
  v.on(ECM, {0x01, 0x31}, {0x41, 0x31, 0x01, 0x54});
  v.on(ECM, {0x01, 0x4E}, {0x41, 0x4E, 0x02, 0xAB});
  v.on(ECM, {0x01, 0x21}, {0x41, 0x21, 0x00, 0x05});
  v.on(ECM, {0x01, 0x4D}, {0x41, 0x4D, 0x00, 0x0A});
  // freeze frame 0 of the ECM: P0301 with load, coolant, rpm, speed
  v.on(ECM, {0x02, 0x02, 0x00}, {0x42, 0x02, 0x00, 0x03, 0x01});
  v.on(ECM, {0x02, 0x00, 0x00}, {0x42, 0x00, 0x00, 0x58, 0x18, 0x00, 0x00});
  v.on(ECM, {0x02, 0x04, 0x00}, {0x42, 0x04, 0x00, 0x7B});
  v.on(ECM, {0x02, 0x05, 0x00}, {0x42, 0x05, 0x00, 0x83});
  v.on(ECM, {0x02, 0x0C, 0x00}, {0x42, 0x0C, 0x00, 0x21, 0x20});
  v.on(ECM, {0x02, 0x0D, 0x00}, {0x42, 0x0D, 0x00, 0x40});
  v.on(TCM, {0x02, 0x02, 0x00}, {0x42, 0x02, 0x00, 0x00, 0x00});  // no frame stored
  // Mode 09
  v.on(ECM, {0x09, 0x02}, cat({0x49, 0x02, 0x01}, "JTDBR32E720123456", 17));
  v.on(ECM, {0x09, 0x00}, {0x49, 0x00, 0x54, 0x40, 0x00, 0x00});
  v.on(ECM, {0x09, 0x0A}, cat({0x49, 0x0A, 0x01}, "ECM\0-EngineControl\0\0", 20));
  v.on(ECM, {0x09, 0x04}, cat({0x49, 0x04, 0x01}, "37805RNAA720\0\0\0\0", 16));
  v.on(ECM, {0x09, 0x06}, {0x49, 0x06, 0x01, 0x1A, 0x2B, 0x3C, 0x4D});
  v.on(TCM, {0x09, 0x00}, {0x49, 0x00, 0x00, 0x40, 0x00, 0x00});
  v.on(TCM, {0x09, 0x0A}, cat({0x49, 0x0A, 0x01}, "TCM\0-TransmissionCtrl", 21));
  // Mode 06: ECM MID 01 (two tests), MID 21 (range 2); TCM: not supported
  v.on(ECM, {0x06, 0x00}, {0x46, 0x00, 0x80, 0x00, 0x00, 0x01});
  v.on(ECM, {0x06, 0x20}, {0x46, 0x20, 0x80, 0x00, 0x00, 0x00});
  v.on(ECM, {0x06, 0x01}, {0x46, 0x01, 0x80, 0x0B, 0x00, 0x78, 0x00, 0x00, 0x01, 0x2C,
                           0x01, 0x81, 0x0B, 0x01, 0xF4, 0x00, 0x00, 0x01, 0x2C});
  v.on(ECM, {0x06, 0x21}, {0x46, 0x21, 0x80, 0x24, 0x00, 0x10, 0x00, 0x05, 0xFF, 0xFF});
}

static Context ctx(Vehicle& v, const uint32_t* ecus, int n, uint8_t* sup01) {
  Context c;
  c.ext = false;
  c.kbps = 500;
  c.ecus = ecus;
  c.nEcus = n;
  c.vin = "";
  c.supported01 = sup01;
  c.request = v.fn();
  c.nowMs = [&v]() { return v.clock; };
  return c;
}

static void setPid(uint8_t* bm, uint8_t pid) { bm[pid >> 3] |= (uint8_t)(0x80 >> (pid & 7)); }

static void testFullRun() {
  Vehicle v;
  spark(v);
  uint32_t ecus[2] = {ECM, TCM};
  uint8_t sup[32] = {0};
  for (uint8_t p : {0x01, 0x0C, 0x0D, 0x21, 0x30, 0x31, 0x41, 0x4D, 0x4E}) setPid(sup, p);
  Context c = ctx(v, ecus, 2, sup);
  Report r;
  run(c, r);
  r.ts = 1762339200;
  r.req = "cmd-42";
  bool cut = true;
  std::string js = toJson(r, SPEC_MAX_BYTES, &cut);
  JsonDocument d;
  CHECK(!deserializeJson(d, js) && !cut && !d["truncated"].is<bool>(), "report parses, not truncated");
  CHECK(d["ts"] == 1762339200 && d["req"] == "cmd-42" && d["proto"] == "CAN11/500" && d["vin"] == "JTDBR32E720123456" &&
            d["mil"] == true,
        "header: ts req proto vin (read via 09 02) mil");
  CHECK(d["dtc"]["stored"].size() == 1 && d["dtc"]["stored"][0] == "P0301" && d["dtc"]["pending"][0] == "P0700" &&
            d["dtc"]["permanent"].size() == 1 && d["dtc"]["permanent"][0] == "P0301",
        "dtc stored / pending / permanent over both ECUs");
  JsonObject rd = d["readiness"];
  CHECK(rd["ignition"] == "spark" && rd["since_clear"]["warmups"] == 12 && rd["since_clear"]["km"] == 340 &&
            rd["since_clear"]["s"] == 683 * 60 && rd["mil_on"]["km"] == 5 && rd["mil_on"]["s"] == 600,
        "since_clear (PID 30/31/4E) + mil_on (PID 21/4D)");
  JsonObject m = rd["monitors"];
  CHECK(m.size() == 11 && m["misfire"] == "complete" && m["fuel"] == "complete" && m["components"] == "complete" &&
            m["catalyst"] == "incomplete" && m["evap"] == "complete" && m["o2_sensor"] == "complete" &&
            m["o2_heater"] == "complete" && m["egr"] == "unsupported" && m["heated_catalyst"] == "unsupported",
        "spark monitor set (PID 01)");
  CHECK(rd["this_cycle"]["evap"] == "disabled" && rd["this_cycle"]["catalyst"] == "incomplete" &&
            rd["this_cycle"]["egr"] == "unsupported" && rd["this_cycle"]["misfire"] == "complete",
        "this drive cycle (PID 41)");
  JsonArray fr = d["freeze"];
  CHECK(fr.size() == 1 && fr[0]["dtc"] == "P0301" && fr[0]["frame"] == 0 && fr[0]["ecu"] == "7E8" &&
            fr[0]["v"]["rpm"] == "2120.00" && fr[0]["v"]["speed"] == "64.00" && fr[0]["v"]["coolant"] == "91.00" &&
            fr[0]["v"]["load"] == "48.24" && fr[0]["v"].size() == 4,
        "freeze frame 0: pid_table keys + obd.v formatting, only answered PIDs, TCM without frame skipped");
  JsonArray m6 = d["mode06"];
  CHECK(m6.size() == 3 && m6[0]["mid"] == "0x01" && m6[0]["tid"] == "0x80" && m6[0]["ecu"] == "7E8" &&
            m6[0]["value"] == 120 && m6[0]["min"] == 0 && m6[0]["max"] == 300 && m6[0]["unit"] == "0x0B" &&
            m6[0]["pass"] == true && m6[1]["pass"] == false && m6[2]["mid"] == "0x21" && m6[2]["unit"] == "0x24",
        "mode06 raw records over two MID ranges");
  JsonArray ec = d["ecus"];
  CHECK(ec.size() == 2 && ec[0]["addr"] == "7E8" && ec[0]["name"] == "ECM-EngineControl" &&
            ec[0]["cal_ids"][0] == "37805RNAA720" && ec[0]["cvns"][0] == "0x1A2B3C4D" && ec[1]["addr"] == "7E9" &&
            ec[1]["name"] == "TCM-TransmissionCtrl" && ec[1]["cal_ids"].size() == 0 && ec[1]["cvns"].size() == 0,
        "ecus: names, CAL IDs, CVNs (arrays may be empty)");
  JsonArray er = d["errors"];
  bool m6err = false, m0a = false;
  for (JsonVariant e : er) {
    m6err |= e == "mode06 7E9: not supported";
    m0a |= e == "mode0A 7E9: not supported";
  }
  CHECK(m6err && m0a && er.size() == 2, "errors: unsupported sections listed, report still complete");
  CHECK(js.size() < 3000, "typical report is small");

  // cached VIN: no 09 02 request
  Vehicle v2;
  spark(v2);
  v2.err(ECM, {0x09, 0x02}, R_TIMEOUT);
  Context c2 = ctx(v2, ecus, 2, sup);
  c2.vin = "WVWZZZ1JZXW000001";
  Report r2;
  run(c2, r2);
  CHECK(!strcmp(r2.vin, "WVWZZZ1JZXW000001"), "cached VIN used");

  // unknown supported bitmap (nullptr): since_clear PIDs are still tried
  Vehicle v3;
  spark(v3);
  Context c3 = ctx(v3, ecus, 1, nullptr);
  Report r3;
  run(c3, r3);
  CHECK(r3.readiness.warmups == 12 && r3.readiness.cycleValid && r3.ecus.size() == 1, "no bitmap: PIDs tried");

  // PID claimed but not answered (timeout) -> error, other sections continue
  Vehicle v4;
  spark(v4);
  v4.err(ECM, {0x01, 0x31}, R_TIMEOUT);
  Context c4 = ctx(v4, ecus, 2, sup);
  Report r4;
  run(c4, r4);
  bool pidErr = false;
  for (auto& e : r4.errors) pidErr |= e == "pid31 7E8: no response";
  CHECK(pidErr && r4.readiness.kmSinceClear == -1 && r4.readiness.warmups == 12 && !r4.mode06.empty(),
        "timeouts are reported per item");
}

static void testCompression() {
  Vehicle v;
  uint32_t ecus[1] = {ECM};
  // diesel: B bit 3; C: NMHC cat (0), NOx/SCR (1), boost (3), exhaust gas sensor (5), PM filter (6), EGR (7)
  v.on(ECM, {0x01, 0x01}, {0x41, 0x01, 0x00, 0x0F, 0xEB, 0x40});
  v.on(ECM, {0x03}, {0x43, 0x00});
  v.on(ECM, {0x07}, {0x47, 0x00});
  v.on(ECM, {0x0A}, {0x4A, 0x00});
  Context c = ctx(v, ecus, 1, nullptr);
  c.vin = "WDB9066331S123456";
  Report r;
  run(c, r);
  std::string js = toJson(r, SPEC_MAX_BYTES);
  JsonDocument d;
  deserializeJson(d, js);
  JsonObject m = d["readiness"]["monitors"];
  CHECK(d["readiness"]["ignition"] == "compression" && d["mil"] == false && m.size() == 9 &&
            m["nmhc_catalyst"] == "complete" && m["nox_scr"] == "complete" && m["boost_pressure"] == "complete" &&
            m["exhaust_gas_sensor"] == "complete" && m["pm_filter"] == "incomplete" && m["egr"] == "complete" &&
            !m["catalyst"].is<const char*>() && !m["evap"].is<const char*>(),
        "compression monitor set (reserved bits not reported)");
  CHECK(d["freeze"].size() == 0 && d["mode06"].size() == 0 && d["ecus"].size() == 1 && d["errors"].size() >= 2,
        "unsupported freeze / mode06 / mode09 -> errors, empty sections");
}

static void testNoAnswer() {
  Vehicle v;
  uint32_t ecus[1] = {ECM};
  Context c = ctx(v, ecus, 1, nullptr);
  c.mil = true;
  // every request times out
  c.request = [&v](uint32_t, const uint8_t*, uint8_t, uint8_t*, size_t, uint32_t to) {
    v.clock += to;
    v.requests++;
    return (int)R_TIMEOUT;
  };
  Report r;
  run(c, r);
  std::string js = toJson(r, SPEC_MAX_BYTES);
  JsonDocument d;
  deserializeJson(d, js);
  CHECK(!d["readiness"].is<JsonObject>() && d["mil"] == true && d["errors"].size() > 0 && d["ecus"].size() == 1,
        "silent ECU: errors, fallback MIL, report still built");
  CHECK(v.clock - 1000 <= BUDGET_MS + 2000, "time budget bounds a silent vehicle");

  Report e;
  Context none;
  run(none, e);
  CHECK(e.errors.size() == 1 && e.errors[0] == "no ecu", "no ECU / no bus -> error");
  JsonDocument ej;
  deserializeJson(ej, errorJson(5, "id-1", "ignition off"));
  CHECK(ej["ts"] == 5 && ej["req"] == "id-1" && ej["errors"][0] == "ignition off" && ej.as<JsonObject>().size() == 3,
        "error-only report");
}

static void testBudget() {
  Vehicle v;
  spark(v);
  v.costMs = 4000;  // very slow vehicle: 4 s per answer
  uint32_t ecus[2] = {ECM, TCM};
  Context c = ctx(v, ecus, 2, nullptr);
  Report r;
  run(c, r);
  bool t = false;
  for (auto& e : r.errors) t |= e == "timeout: report incomplete";
  CHECK(t && v.requests <= (int)(BUDGET_MS / 4000) + 2, "no request after the budget; reported once");
  CHECK(r.dtc[0].size() == 1 && r.mode06.empty(), "important sections first, mode06 last");
}

static void testTruncation() {
  Report r;
  r.ts = 1;
  r.req = "big";
  r.proto = "CAN11/500";
  r.readiness.valid = true;
  r.readiness.supported = 0x7FF;
  static std::vector<std::string> keys;  // distinct keys (FreezeFrame keeps pointers)
  for (int k = 0; k < 40; k++) keys.push_back("key_" + std::to_string(k));
  for (int i = 0; i < 8; i++) {
    FreezeFrame f;
    f.ecu = 0x7E8 + i;
    strcpy(f.dtc, "P0301");
    for (int k = 0; k < 40; k++) f.v.emplace_back(keys[k].c_str(), "12345.00");
    r.freeze.push_back(f);
  }
  for (int i = 0; i < MAX_MODE06; i++) r.mode06.push_back({0x7E8, (uint8_t)(i + 1), 0x80, 0x0B, 65535, 0, 65535, true});
  for (int i = 0; i < 8; i++) r.ecus.push_back({(uint32_t)(0x7E8 + i), "ECM-EngineControl", {"37805RNAA720"}, {"0x1A2B3C4D"}});
  bool cut = false;
  std::string full = toJson(r, 1 << 20, &cut);
  CHECK(!cut && full.size() > SPEC_MAX_BYTES, "fixture exceeds 11 KB");

  std::string js = toJson(r, SPEC_MAX_BYTES, &cut);
  JsonDocument d;
  CHECK(cut && js.size() <= SPEC_MAX_BYTES && !deserializeJson(d, js) && d["truncated"] == true, "11 KB cap");
  CHECK(d["mode06"].size() < (size_t)MAX_MODE06 && d["freeze"].size() == 8 && d["ecus"].size() == 8,
        "mode06 truncated first, freeze kept");
  CHECK(d["mode06"][0]["mid"] == "0x01", "records dropped from the end");
  // tight cap: the 7168 B device limit drops all mode06 and then freeze frames
  js = toJson(r, 4000, &cut);
  deserializeJson(d, js);
  CHECK(cut && js.size() <= 4000 && d["mode06"].size() == 0 && d["freeze"].size() < 8 && d["truncated"] == true,
        "then freeze is truncated");
  // the estimate is exact: the report uses the space (no needless loss)
  CHECK(js.size() > 4000 - 600, "truncation keeps as much as fits");
  // cap below anything sensible: still never above cap (minimal or empty)
  js = toJson(r, 1500, &cut);
  CHECK(js.size() <= 1500, "never above the cap (fallback)");
  js = toJson(r, 20, &cut);
  CHECK(js.empty(), "cap smaller than the minimal report -> nothing");
  // exact boundary: a report of exactly cap bytes is not truncated
  std::string exact = toJson(r, 1 << 20);
  js = toJson(r, exact.size(), &cut);
  CHECK(!cut && js == exact, "report == cap not truncated");
}

static void testErrorsBounded() {
  Report r;
  for (int i = 0; i < 40; i++) r.error("mode06 " + std::to_string(i) + std::string(80, 'x'));
  r.error("mode06 0" + std::string(80, 'x'));
  CHECK(r.errors.size() == (size_t)MAX_ERRORS && r.errors[0].size() == MAX_ERROR_LEN, "errors bounded");
  Report r2;
  r2.error("a");
  r2.error("a");
  CHECK(r2.errors.size() == 1, "errors deduplicated");
}

static void testGate() {
  Gate g;
  CHECK(!g.tryStart(1000) && g.running(), "first diagnosis starts");
  CHECK(g.tryStart(2000) && !strcmp(g.tryStart(2000), "busy"), "one at a time");
  g.finish();
  CHECK(g.tryStart(1000 + MIN_INTERVAL_MS - 1), "at most one per minute");
  CHECK(!g.tryStart(1000 + MIN_INTERVAL_MS), "next minute ok");
  g.finish();
  Gate w;
  CHECK(!w.tryStart(0xFFFFF000u), "start near the millis wrap");
  w.finish();
  CHECK(w.tryStart(0x00000100u) && !w.tryStart(0xFFFFF000u + MIN_INTERVAL_MS), "wrap-safe interval");
}

int main() {
  testDecoders();
  testFullRun();
  testCompression();
  testNoAnswer();
  testBudget();
  testTruncation();
  testErrorsBounded();
  testGate();
  printf("diag: %d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
