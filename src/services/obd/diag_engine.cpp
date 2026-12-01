// Full vehicle diagnosis - see diag_engine.h for the rules (web portal docs/DIAGNOSTICS.md §1).
#include "services/obd/diag_engine.h"

#include <ArduinoJson.h>
#include <stdio.h>
#include <string.h>

#include <initializer_list>

#include "services/obd/pid_table.h"

namespace diag {

// ------------------------------------------------------------------ decoders
void dtcCode(uint8_t a, uint8_t b, char out[6]) {
  static const char T[] = "PCBU";
  static const char H[] = "0123456789ABCDEF";
  out[0] = T[a >> 6];
  out[1] = H[(a >> 4) & 3];
  out[2] = H[a & 0x0F];
  out[3] = H[b >> 4];
  out[4] = H[b & 0x0F];
  out[5] = 0;
}

std::string ecuName(bool ext, uint32_t rxId) {
  char h[12];
  // same text as info.obd.ecus: "7E8" (11-bit) / "18DAF110" (29-bit)
  snprintf(h, sizeof h, ext ? "%08lX" : "%lX", (unsigned long)rxId);
  return h;
}

// SAE J1979 PID 01 bytes B (common), C (supported) and D (incomplete). Bits of C/D mean
// different monitors for spark and compression ignition engines.
static const char* const COMMON[3] = {"misfire", "fuel", "components"};
static const char* const SPARK[8] = {"catalyst",      "heated_catalyst", "evap",      "secondary_air",
                                     "ac_refrigerant", "o2_sensor",      "o2_heater", "egr"};
static const char* const COMPRESSION[8] = {"nmhc_catalyst", "nox_scr",   nullptr, "boost_pressure",
                                           nullptr,         "exhaust_gas_sensor", "pm_filter", "egr"};

const char* monitorName(bool compression, int idx) {
  if (idx < 0 || idx >= MONITORS) return nullptr;
  if (idx < 3) return COMMON[idx];
  return compression ? COMPRESSION[idx - 3] : SPARK[idx - 3];
}

bool decodeMonitors(const uint8_t d[4], uint16_t* supported, uint16_t* incomplete) {
  // B: bits 0-2 supported (PID 41: enabled), bits 4-6 incomplete; bit 3 compression
  if (supported) *supported = (uint16_t)((d[1] & 0x07) | (d[2] << 3));
  if (incomplete) *incomplete = (uint16_t)(((d[1] >> 4) & 0x07) | (d[3] << 3));
  return d[1] & 0x08;
}

void decodeSupported(const uint8_t bits[4], uint8_t base, uint8_t bitmap[32]) {
  for (int i = 0; i < 32; i++) {
    if (!(bits[i / 8] & (0x80 >> (i % 8)))) continue;
    int pid = base + 1 + i;
    if (pid > 0xFF) break;
    bitmap[pid >> 3] |= (uint8_t)(0x80 >> (pid & 7));
  }
}

bool isSupported(const uint8_t bitmap[32], uint8_t pid) { return bitmap[pid >> 3] & (0x80 >> (pid & 7)); }

bool unitSigned(uint8_t unitId) { return unitId >= 0x80 && unitId != 0xFF; }

int decodeMode06(const uint8_t* r, int n, uint8_t mid, uint32_t ecu, std::vector<TestResult>& out, size_t max) {
  if (n < 2 || r[0] != 0x46) return -1;
  int added = 0;
  for (int i = 1; i + 9 <= n && out.size() < max; i += 9) {
    if (r[i] != mid) return added ? added : -1;  // records of another MID: malformed
    TestResult t{};
    t.ecu = ecu;
    t.mid = mid;
    t.tid = r[i + 1];
    t.unit = r[i + 2];
    uint16_t v = (uint16_t)((r[i + 3] << 8) | r[i + 4]);
    uint16_t lo = (uint16_t)((r[i + 5] << 8) | r[i + 6]);
    uint16_t hi = (uint16_t)((r[i + 7] << 8) | r[i + 8]);
    if (unitSigned(t.unit)) {
      t.value = (int16_t)v;
      t.min = (int16_t)lo;
      t.max = (int16_t)hi;
    } else {
      t.value = v;
      t.min = lo;
      t.max = hi;
    }
    t.pass = t.min <= t.value && t.value <= t.max;
    out.push_back(t);
    added++;
  }
  return added;
}

static bool printable(uint8_t c) { return c >= 0x20 && c < 0x7F; }

bool decodeVin(const uint8_t* r, int n, char vin[18]) {
  if (n < 19 || r[0] != 0x49 || r[1] != 0x02) return false;
  // 49 02 [NODI] <17 chars>; some ECUs pad with 00 before the VIN - non-printables skipped
  char v[18];
  int j = 0;
  for (int i = 2; i < n && j < 17; i++)
    if (printable(r[i])) v[j++] = (char)r[i];
  if (j != 17) return false;
  v[17] = 0;
  memcpy(vin, v, 18);
  return true;
}

std::string decodeEcuName(const uint8_t* r, int n) {
  if (n < 3 || r[0] != 0x49 || r[1] != 0x0A) return "";
  // 49 0A NODI "ECM\0-EngineControl\0\0" (5-byte acronym incl. '-', 15-byte name, NUL padded)
  std::string s;
  int start = printable(r[2]) ? 2 : 3;
  for (int i = start; i < n && s.size() < 20; i++)
    if (printable(r[i])) s += (char)r[i];
  return s;
}

// Start of the data items of a Mode 09 multi-item response (NODI present or not).
static int itemStart(const uint8_t* r, int n, int itemLen) {
  if ((n - 3) > 0 && (n - 3) % itemLen == 0 && r[2] == (n - 3) / itemLen) return 3;
  if ((n - 2) > 0 && (n - 2) % itemLen == 0) return 2;
  return 3;
}

int decodeCalIds(const uint8_t* r, int n, std::vector<std::string>& out, int max) {
  if (n < 3 || r[0] != 0x49 || r[1] != 0x04) return -1;
  int added = 0;
  for (int i = itemStart(r, n, 16); i + 16 <= n && (int)out.size() < max; i += 16) {
    std::string s;
    for (int k = 0; k < 16; k++)
      if (printable(r[i + k])) s += (char)r[i + k];
    while (!s.empty() && s.back() == ' ') s.pop_back();
    if (s.empty()) continue;
    out.push_back(s);
    added++;
  }
  return added;
}

int decodeCvns(const uint8_t* r, int n, std::vector<std::string>& out, int max) {
  if (n < 3 || r[0] != 0x49 || r[1] != 0x06) return -1;
  int added = 0;
  for (int i = itemStart(r, n, 4); i + 4 <= n && (int)out.size() < max; i += 4) {
    char h[12];
    snprintf(h, sizeof h, "0x%02X%02X%02X%02X", r[i], r[i + 1], r[i + 2], r[i + 3]);
    out.push_back(h);
    added++;
  }
  return added;
}

// ------------------------------------------------------------------ report
const char* monName(Mon m) {
  switch (m) {
    case Mon::Complete: return "complete";
    case Mon::Incomplete: return "incomplete";
    case Mon::Disabled: return "disabled";
    default: return "unsupported";
  }
}

Mon Readiness::state(int idx) const {
  if (!(supported & (1u << idx))) return Mon::Unsupported;
  return (incomplete & (1u << idx)) ? Mon::Incomplete : Mon::Complete;
}

Mon Readiness::cycleState(int idx) const {
  if (!(supported & (1u << idx))) return Mon::Unsupported;
  if (!(cycleEnabled & (1u << idx))) return Mon::Disabled;
  return (cycleIncomplete & (1u << idx)) ? Mon::Incomplete : Mon::Complete;
}

void Report::error(const std::string& e) {
  if ((int)errors.size() >= MAX_ERRORS) return;
  std::string s = e.size() > MAX_ERROR_LEN ? e.substr(0, MAX_ERROR_LEN) : e;
  for (auto& x : errors)
    if (x == s) return;
  errors.push_back(s);
}

// ------------------------------------------------------------------ bus sequence
namespace {

struct Runner {
  const Context& c;
  Report& r;
  uint32_t t0;
  bool budgetHit = false;
  uint8_t buf[256];

  Runner(const Context& ctx, Report& rep) : c(ctx), r(rep), t0(ctx.nowMs()) {}

  int ask(uint32_t ecu, std::initializer_list<uint8_t> q, uint32_t timeoutMs) {
    if (c.nowMs() - t0 > BUDGET_MS) {
      if (!budgetHit) r.error("timeout: report incomplete");
      budgetHit = true;
      return R_BUDGET;
    }
    uint8_t req[7];
    uint8_t n = 0;
    for (uint8_t b : q)
      if (n < sizeof req) req[n++] = b;
    return c.request(ecu, req, n, buf, sizeof buf, timeoutMs);
  }

  // positive answer of the expected mode (+ echo byte when given)?
  bool ok(int k, int need, uint8_t mode, int echo = -1) const {
    return k >= need && buf[0] == (uint8_t)(mode + 0x40) && (echo < 0 || buf[1] == (uint8_t)echo);
  }

  void fail(const char* section, uint32_t ecu, int k) {
    if (k == R_BUDGET) return;  // already reported once
    const char* why = k == R_NEGATIVE ? "not supported" : k == R_TIMEOUT ? "no response" : "bad response";
    r.error(std::string(section) + " " + ecuName(c.ext, ecu) + ": " + why);
  }

  void vin(uint32_t primary) {
    strncpy(r.vin, c.vin ? c.vin : "", 17);
    r.vin[17] = 0;
    if (strlen(r.vin) == 17) return;
    r.vin[0] = 0;
    int k = ask(primary, {0x09, 0x02}, 1500);
    if (!ok(k, 19, 0x09, 0x02) || !decodeVin(buf, k, r.vin)) fail("vin", primary, k > 0 ? 0 : k);
  }

  void dtcs() {
    static const uint8_t MODES[3] = {0x03, 0x07, 0x0A};
    static const char* const NAMES[3] = {"mode03", "mode07", "mode0A"};
    for (int m = 0; m < 3; m++) {
      for (int e = 0; e < c.nEcus; e++) {
        int k = ask(c.ecus[e], {MODES[m]}, 1000);
        if (!ok(k, 2, MODES[m])) {
          fail(NAMES[m], c.ecus[e], k > 0 ? 0 : k);
          continue;
        }
        auto& list = r.dtc[m];
        for (int i = 2; i + 1 < k && (int)list.size() < MAX_DTC; i += 2) {  // 4x NN a b a b ...
          if (!buf[i] && !buf[i + 1]) continue;
          char code[6];
          dtcCode(buf[i], buf[i + 1], code);
          bool dup = false;
          for (auto& x : list) dup |= x == code;
          if (!dup) list.push_back(code);
        }
      }
    }
  }

  bool claimed(uint8_t pid) const { return !c.supported01 || isSupported(c.supported01, pid); }

  int32_t pid01(uint32_t primary, uint8_t pid, int bytes) {
    if (!claimed(pid)) return -1;
    int k = ask(primary, {0x01, pid}, 300);
    if (!ok(k, 2 + bytes, 0x01, pid)) {
      char s[8];
      snprintf(s, sizeof s, "pid%02X", pid);
      fail(s, primary, k > 0 ? 0 : k);
      return -1;
    }
    return bytes == 1 ? buf[2] : (buf[2] << 8) | buf[3];
  }

  void readiness(uint32_t primary) {
    Readiness& rd = r.readiness;
    bool haveType = false;
    for (int e = 0; e < c.nEcus; e++) {
      int k = ask(c.ecus[e], {0x01, 0x01}, 300);
      if (!ok(k, 6, 0x01, 0x01)) {
        fail("readiness", c.ecus[e], k > 0 ? 0 : k);
        continue;
      }
      uint16_t sup, inc;
      bool comp = decodeMonitors(buf + 2, &sup, &inc);
      if (!haveType) {  // primary (engine) ECU first: it defines the monitor set
        rd.compression = comp;
        haveType = true;
      }
      if (comp == rd.compression) {
        rd.supported |= sup;
        rd.incomplete |= inc & sup;
      }
      rd.mil |= (buf[2] & 0x80) != 0;
      rd.valid = true;
    }
    r.mil = rd.valid ? rd.mil : c.mil;
    if (!rd.valid) return;
    if (claimed(0x41)) {
      int k = ask(primary, {0x01, 0x41}, 300);
      if (ok(k, 6, 0x01, 0x41)) {
        decodeMonitors(buf + 2, &rd.cycleEnabled, &rd.cycleIncomplete);
        rd.cycleValid = true;
      } else {
        fail("pid41", primary, k > 0 ? 0 : k);
      }
    }
    rd.warmups = pid01(primary, 0x30, 1);
    rd.kmSinceClear = pid01(primary, 0x31, 2);
    int32_t m = pid01(primary, 0x4E, 2);
    rd.sSinceClear = m < 0 ? -1 : m * 60;
    rd.kmMilOn = pid01(primary, 0x21, 2);
    m = pid01(primary, 0x4D, 2);
    rd.sMilOn = m < 0 ? -1 : m * 60;
  }

  void freeze() {
    size_t tn;
    const PidDef* t = pids::table(tn);
    for (int e = 0; e < c.nEcus; e++) {
      uint32_t ecu = c.ecus[e];
      int k = ask(ecu, {0x02, 0x02, 0x00}, 300);  // PID 02 of frame 0: DTC that stored it
      if (!ok(k, 5, 0x02, 0x02)) {
        fail("mode02", ecu, k > 0 ? 0 : k);
        continue;
      }
      if (!buf[3] && !buf[4]) continue;  // no freeze frame stored
      FreezeFrame f;
      f.ecu = ecu;
      dtcCode(buf[3], buf[4], f.dtc);
      uint8_t bm[32] = {0};
      for (int base = 0x00; base <= 0xA0; base += 0x20) {  // pid_table ends at 0xA6
        k = ask(ecu, {0x02, (uint8_t)base, 0x00}, 300);
        if (!ok(k, 7, 0x02, base)) {
          if (base == 0) fail("mode02", ecu, k > 0 ? 0 : k);
          break;
        }
        decodeSupported(buf + 3, (uint8_t)base, bm);
        if (!(buf[6] & 0x01)) break;  // next range not supported
      }
      for (size_t i = 0; i < tn && (int)f.v.size() < MAX_FREEZE_PIDS; i++) {
        if (!isSupported(bm, t[i].pid)) continue;
        k = ask(ecu, {0x02, t[i].pid, 0x00}, 300);
        if (k == R_BUDGET) break;
        if (!ok(k, 3 + t[i].len, 0x02, t[i].pid)) continue;  // only PIDs the ECU answers
        char v[24];
        snprintf(v, sizeof v, "%.2f", (double)t[i].decode(buf + 3));
        f.v.emplace_back(t[i].key, v);
      }
      r.freeze.push_back(std::move(f));
    }
  }

  void ecus() {
    for (int e = 0; e < c.nEcus; e++) {
      EcuInfo info;
      info.addr = c.ecus[e];
      int k = ask(info.addr, {0x09, 0x00}, 500);
      if (ok(k, 6, 0x09, 0x00)) {
        uint8_t bm[32] = {0};
        decodeSupported(buf + 2, 0x00, bm);
        if (isSupported(bm, 0x0A)) {
          k = ask(info.addr, {0x09, 0x0A}, 1500);
          if (ok(k, 3, 0x09, 0x0A)) info.name = decodeEcuName(buf, k);
          else fail("ecu name", info.addr, k > 0 ? 0 : k);
        }
        if (isSupported(bm, 0x04)) {
          k = ask(info.addr, {0x09, 0x04}, 1500);
          if (!ok(k, 3, 0x09, 0x04) || decodeCalIds(buf, k, info.calIds, MAX_ITEMS) < 0)
            fail("cal id", info.addr, k > 0 ? 0 : k);
        }
        if (isSupported(bm, 0x06)) {
          k = ask(info.addr, {0x09, 0x06}, 1500);  // CVN: the ECU may compute it (NRC 78)
          if (!ok(k, 3, 0x09, 0x06) || decodeCvns(buf, k, info.cvns, MAX_ITEMS) < 0)
            fail("cvn", info.addr, k > 0 ? 0 : k);
        }
      } else {
        fail("mode09", info.addr, k > 0 ? 0 : k);
      }
      r.ecus.push_back(std::move(info));
    }
  }

  void mode06() {
    for (int e = 0; e < c.nEcus && (int)r.mode06.size() < MAX_MODE06; e++) {
      uint32_t ecu = c.ecus[e];
      uint8_t bm[32] = {0};
      for (int base = 0x00; base <= 0xE0; base += 0x20) {
        int k = ask(ecu, {0x06, (uint8_t)base}, 500);
        if (!ok(k, 6, 0x06, base)) {
          if (base == 0) fail("mode06", ecu, k > 0 ? 0 : k);
          break;
        }
        decodeSupported(buf + 2, (uint8_t)base, bm);
        if (!(buf[5] & 0x01)) break;
      }
      for (int mid = 0x01; mid <= 0xFF && (int)r.mode06.size() < MAX_MODE06; mid++) {
        if (mid % 0x20 == 0 || !isSupported(bm, (uint8_t)mid)) continue;  // 20/40/..: range queries
        int k = ask(ecu, {0x06, (uint8_t)mid}, 500);
        if (k == R_BUDGET) break;
        if (!ok(k, 10, 0x06, mid) || decodeMode06(buf, k, (uint8_t)mid, ecu, r.mode06, MAX_MODE06) < 0) {
          char s[16];
          snprintf(s, sizeof s, "mode06 %02X", mid);
          fail(s, ecu, k > 0 ? 0 : k);
        }
      }
    }
  }
};

}  // namespace

void run(const Context& c, Report& r) {
  char p[16];
  snprintf(p, sizeof p, "CAN%s/%u", c.ext ? "29" : "11", (unsigned)c.kbps);
  r.proto = p;
  r.ext = c.ext;
  r.mil = c.mil;
  if (c.nEcus <= 0 || !c.ecus || !c.request || !c.nowMs) {
    r.error("no ecu");
    return;
  }
  Runner x(c, r);
  uint32_t primary = c.ecus[0];
  x.vin(primary);
  x.dtcs();
  x.readiness(primary);
  x.freeze();
  x.ecus();
  x.mode06();
}

// ------------------------------------------------------------------ JSON
static void hex2(JsonObject o, const char* key, uint8_t v) {
  char h[8];
  snprintf(h, sizeof h, "0x%02X", v);
  o[key] = h;
}

std::string toJson(const Report& r, size_t cap, bool* truncated) {
  JsonDocument d;
  d["ts"] = r.ts;
  d["req"] = r.req;
  d["proto"] = r.proto;
  if (r.vin[0]) d["vin"] = std::string(r.vin);
  d["mil"] = r.mil;
  static const char* const K[3] = {"stored", "pending", "permanent"};
  JsonObject dt = d["dtc"].to<JsonObject>();
  for (int m = 0; m < 3; m++) {
    JsonArray a = dt[K[m]].to<JsonArray>();
    for (auto& code : r.dtc[m]) a.add(code);
  }
  const Readiness& rd = r.readiness;
  if (rd.valid) {
    JsonObject o = d["readiness"].to<JsonObject>();
    o["ignition"] = rd.compression ? "compression" : "spark";
    JsonObject sc = o["since_clear"].to<JsonObject>();
    if (rd.warmups >= 0) sc["warmups"] = rd.warmups;
    if (rd.kmSinceClear >= 0) sc["km"] = rd.kmSinceClear;
    if (rd.sSinceClear >= 0) sc["s"] = rd.sSinceClear;
    if (rd.kmMilOn >= 0 || rd.sMilOn >= 0) {
      JsonObject mo = o["mil_on"].to<JsonObject>();
      if (rd.kmMilOn >= 0) mo["km"] = rd.kmMilOn;
      if (rd.sMilOn >= 0) mo["s"] = rd.sMilOn;
    }
    JsonObject mon = o["monitors"].to<JsonObject>();
    for (int i = 0; i < MONITORS; i++)
      if (const char* n = monitorName(rd.compression, i)) mon[n] = monName(rd.state(i));
    if (rd.cycleValid) {
      JsonObject cy = o["this_cycle"].to<JsonObject>();
      for (int i = 0; i < MONITORS; i++)
        if (const char* n = monitorName(rd.compression, i)) cy[n] = monName(rd.cycleState(i));
    }
  }
  JsonArray fr = d["freeze"].to<JsonArray>();
  for (auto& f : r.freeze) {
    JsonObject o = fr.add<JsonObject>();
    o["dtc"] = std::string(f.dtc);
    o["frame"] = 0;
    o["ecu"] = ecuName(r.ext, f.ecu);
    JsonObject v = o["v"].to<JsonObject>();
    for (auto& kv : f.v) v[kv.first] = kv.second;
  }
  JsonArray m6 = d["mode06"].to<JsonArray>();
  for (auto& t : r.mode06) {
    JsonObject o = m6.add<JsonObject>();
    hex2(o, "mid", t.mid);
    hex2(o, "tid", t.tid);
    o["ecu"] = ecuName(r.ext, t.ecu);
    o["value"] = t.value;
    o["min"] = t.min;
    o["max"] = t.max;
    hex2(o, "unit", t.unit);
    o["pass"] = t.pass;
  }
  JsonArray ec = d["ecus"].to<JsonArray>();
  for (auto& e : r.ecus) {
    JsonObject o = ec.add<JsonObject>();
    o["addr"] = ecuName(r.ext, e.addr);
    if (!e.name.empty()) o["name"] = e.name;
    JsonArray ci = o["cal_ids"].to<JsonArray>();
    for (auto& s : e.calIds) ci.add(s);
    JsonArray cv = o["cvns"].to<JsonArray>();
    for (auto& s : e.cvns) cv.add(s);
  }
  JsonArray er = d["errors"].to<JsonArray>();
  for (auto& e : r.errors) er.add(e);

  // size cap (§1 Limits): drop mode06 records from the end, then freeze frames
  bool cut = false;
  static const size_t TRUNC_LEN = sizeof(",\"truncated\":true") - 1;
  size_t n = measureJson(d);
  if (n > cap) {
    cut = true;
    size_t target = cap > TRUNC_LEN ? cap - TRUNC_LEN : 0;
    for (JsonArray a : {m6, fr}) {
      while (n > target && a.size()) {
        size_t last = a.size() - 1;
        size_t e = measureJson(a[last]) + (last ? 1 : 0);  // element + its comma
        a.remove(last);
        n = n > e ? n - e : 0;
      }
    }
    d["truncated"] = true;
    // the running estimate is exact for compact JSON; verify anyway (never exceed cap)
    while (measureJson(d) > cap && (m6.size() || fr.size())) {
      JsonArray a = m6.size() ? m6 : fr;
      a.remove(a.size() - 1);
    }
    if (measureJson(d) > cap) {  // bounded inputs make this unreachable; fail closed
      d.remove("ecus");
      d.remove("readiness");
      JsonArray e2 = d["errors"].to<JsonArray>();
      e2.add("report too large");
    }
    if (measureJson(d) > cap) {
      JsonDocument m;
      m["ts"] = r.ts;
      m["req"] = r.req;
      m["errors"].to<JsonArray>().add("report too large");
      m["truncated"] = true;
      d = m;
    }
  }
  if (truncated) *truncated = cut;
  std::string out;
  serializeJson(d, out);
  if (out.size() > cap) out.clear();  // cap smaller than the minimal report: send nothing
  return out;
}

std::string errorJson(uint64_t ts, const std::string& req, const char* error) {
  JsonDocument d;
  d["ts"] = ts;
  d["req"] = req;
  d["errors"].to<JsonArray>().add(error);
  std::string out;
  serializeJson(d, out);
  return out;
}

// ------------------------------------------------------------------ gate
const char* Gate::tryStart(uint32_t nowMs) {
  if (_running || (_started && nowMs - _last < MIN_INTERVAL_MS)) return "busy";
  _running = _started = true;
  _last = nowMs;
  return nullptr;
}

}  // namespace diag
