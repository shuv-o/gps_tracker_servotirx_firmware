#include "services/obd/obd.h"
#include "core/psram.h"
#include <Preferences.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include "core/clock.h"
#include "core/config.h"
#include "core/counters.h"
#include "core/deadline.h"
#include "core/log.h"
#include "core/privacy.h"
#include "core/msgbus.h"
#include "core/supervisor.h"
#include "drivers/tcan4550.h"
#include "services/e2ee/e2ee_engine.h"
#include "services/cellular.h"
#include "services/gnss.h"
#include "services/obd/car.h"
#include "services/obd/diag_engine.h"
#include "services/obd/unit_scan.h"
#include "services/obd/isotp.h"
#include "services/obd/obd_logic.h"
#include "services/obd/pid_table.h"
#include "services/reporter.h"

#include <ctype.h>
#include <algorithm>
#include <memory>
#include <new>
#include <string>
#include <vector>

namespace obd {

static const char* TAG = "OBD";
static Tcan4550 s_can;
static SemaphoreHandle_t s_mtx;
static int s_hb = -1;
static TaskHandle_t s_task = nullptr;  // the OBD task: requests wake it from its idle waits
// A request from another task (console, server command, raw TX): wake the OBD task now
// instead of after its idle wait (up to 1 s while the ignition is off, 5 s with no chip).
static inline void wakeTask() {
  if (TaskHandle_t t = s_task) xTaskNotifyGive(t);
}
// Idle wait that requests (wakeTask) cut short. Not for RX: use s_can.waitRx() for that.
static inline void idleWait(uint32_t ms) { ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(ms ? ms : 1)); }
// Milliseconds until millis() reaches `at` (0 if due), capped.
static inline uint32_t msUntil(uint32_t at, uint32_t cap) {
  int32_t d = (int32_t)(at - millis());
  return d <= 0 ? 0 : (uint32_t)d > cap ? cap : (uint32_t)d;
}
static volatile State s_state = State::NoChip;

// protocol
static bool s_ext = false;
static uint16_t s_kbps = 0;
static uint32_t s_ecus[8];
static uint8_t s_nEcus = 0;
static uint32_t s_primaryRx = 0;   // main unit = s_ecus[0]: the engine, if it answers (engineFirst)
static bool s_direct = false;      // answers only when the engine unit is asked by its own address
static ReplyWatch s_reply;         // OBD task; others read s_replyNow
static BusMemory s_bus;            // OBD task; NVS "obd"/"bus"
static ProbeWait s_probeWait;      // OBD task
static LeaveHint s_leave;          // OBD task
struct KeptWait { uint32_t magic; int32_t s; };
RTC_NOINIT_ATTR static KeptWait s_keptWait;  // survives a deliberate restart
static const uint32_t WAIT_MAGIC = 0x0BD0A17E;
static volatile Reply s_replyNow = Reply::Unknown;

// data
struct Val { float v; uint32_t ms; };
static Val* const s_vals = (Val*)psram::alloc(256 * sizeof(Val));  // 2 KB, PSRAM (core/psram.h)
static PidUnits s_units;           // mode 01: which unit has which value
static uint32_t s_tierNext[4];
static char s_vin[18] = "";
static uint32_t s_nextVinMs = 0, s_vinBackoffMs = 60000;  // VIN retry backoff (Running)
static uint8_t s_timeoutStreak = 0;
static uint32_t s_lastOkMs = 0;

// DTC
static const int MAX_DTC = 16;
static char s_dtc[3][MAX_DTC][6];   // stored, pending, permanent
static uint8_t s_nDtc[3];
static bool s_mil = false;
static uint8_t s_milCount = 0;
static uint32_t s_nextDtcMs = 0;
static volatile bool s_dtcChanged = false;
static uint32_t s_dtcSeq = 0;      // completed DTC reads (alert engine: dtc_new)

// trip
struct Trip {
  uint32_t startEpoch, startMs;
  float km, maxKmh, idleS;
  TripFuel fuel;
  uint16_t harshAccel, harshBrake, overRev;
} s_trip{};
static float s_prevSpeed = -1;
static uint32_t s_prevSpeedMs = 0, s_lastHarshMs = 0;
// last harsh driving event for the alert engine (guarded by s_mtx)
static struct { uint32_t seq; bool accel; float kmhS, kmh; } s_harsh{};

// custom requests
struct Custom { uint32_t tx; uint8_t req[7]; uint8_t len; uint32_t everyMs, next; char key[20]; char last[40]; };
static Custom s_custom[6];
static uint8_t s_nCustom = 0;
static char s_customCfg[200] = "\x01";

// requests from other tasks
static volatile bool r_dtcRead = false, r_dtcClear = false, r_rescan = false, s_sniff = false;
static volatile bool r_sleepTest = false;
static volatile uint32_t r_sleepHoldS = 0;
static char s_sleepTest[96] = "";  // last `can sleeptest` result
struct RawTx { uint32_t id; bool ext; uint8_t len; uint8_t d[8]; };
static QueueHandle_t s_rawQ;

// full diagnosis (diag_engine.h): requested on the cellular task, run on this task.
// s_diagGate / s_diagReq / r_diag are guarded by s_mtx.
static diag::Gate s_diagGate;
static char s_diagReq[e2ee::proto::MAX_ID_LEN + 1] = "";
static volatile bool r_diag = false;
static bool s_diagUnits = false;      // the request is "diag units" (unit_scan.h), not "diag read"
static bool s_unitsBusOff = false;    // the bus failed while reading all units: not again in this drive

// car profile (car_engine.h): generation whose answer ids are in the CAN filter
static uint32_t s_carGen = 0;
static std::vector<std::string> s_cal;  // calibration ids of the engine unit (s_mtx)
static_assert((int)diag::R_TIMEOUT == (int)isotp::TIMEOUT && (int)diag::R_NEGATIVE == (int)isotp::NEGATIVE,
              "bus result codes");

// diagnostics
static uint32_t s_detectAttempts = 0, s_busOffs = 0;
static char s_lastErr[48] = "";

struct Lock {
  Lock() { xSemaphoreTake(s_mtx, portMAX_DELAY); }
  ~Lock() { xSemaphoreGive(s_mtx); }
};

static bool supported(uint8_t pid) { return s_units.unit(pid) >= 0; }

static const char* nameOf(State st) {
  switch (st) {
    case State::Disabled: return "disabled";
    case State::NoChip:   return "no_can_chip";
    case State::Detect:   return "detecting";
    case State::Running:  return "running";
    case State::IgnOff:   return "ignition_off";
  }
  return "?";
}
const char* stateName() { return nameOf(s_state); }
State state() { return s_state; }
bool ignitionOn() { return s_state == State::Running; }
static volatile bool s_waking = false;  // WakePace, for other tasks
bool wakingUp() { return s_waking && s_state == State::IgnOff; }
bool ignitionReadable() { return ignitionOn() || !replyNever(s_replyNow); }

static bool fresh(uint8_t pid, uint32_t maxAgeMs) {
  return s_vals[pid].ms && millis() - s_vals[pid].ms < maxAgeMs;
}
bool engineRunning() { return ignitionOn() && fresh(0x0C, 5000) && s_vals[0x0C].v > 300; }
float speedKmh(bool* valid) {
  bool ok = ignitionOn() && fresh(0x0D, 5000);
  if (valid) *valid = ok;
  return ok ? s_vals[0x0D].v : 0;
}
float rpm(bool* valid) {
  bool ok = ignitionOn() && fresh(0x0C, 5000);
  if (valid) *valid = ok;
  return ok ? s_vals[0x0C].v : 0;
}

static void sniffHook(const CanFrame& f) {
  if (!s_sniff) return;
  if (privacy::active()) {  // frame payloads are vehicle data (VIN, speed ...): E2EE-class once paired
    LOGI("CANRX", "%s %08lX [%u] %s", f.ext ? "X" : "S", (unsigned long)f.id, f.dlc, privacy::REDACTED);
    return;
  }
  LOGI("CANRX", "%s %08lX [%u] %02X %02X %02X %02X %02X %02X %02X %02X", f.ext ? "X" : "S", (unsigned long)f.id, f.dlc,
       f.data[0], f.data[1], f.data[2], f.data[3], f.data[4], f.data[5], f.data[6], f.data[7]);
}

static void tripEnd();

// Every way out of a drive (ignition off, unplugged, chip reset, repeated bus-off, rescan)
// closes it here: before 1.8.6 only "ignition off" did, the other trips were lost.
static void setState(State s) {
  if (s != s_state) LOGI(TAG, "%s -> %s", nameOf(s_state), nameOf(s));
  if (s_state == State::Running && s != State::Running) {
    tripEnd();
    bus::event("ignition_off", nullptr);
    Lock l;
    for (int i = 0; i < 256; i++) s_vals[i].ms = 0;  // stale
  }
  s_state = s;
}

// ------------------------------------------------------------------ requests
static int req(uint32_t txId, const uint8_t* r, uint8_t n, uint8_t* resp, size_t cap, uint32_t rxFilter,
               uint32_t timeoutMs = 150, uint8_t* nrcOut = nullptr) {
  CNT_INC(obd_requests);
  uint8_t nrc = 0;
  int k = isotp::request(s_can, s_ext, txId, r, n, resp, cap, rxFilter, timeoutMs, nullptr, &nrc);
  if (nrcOut) *nrcOut = nrc;
  if (k == isotp::TIMEOUT) CNT_INC(obd_timeouts);
  else if (k == isotp::NEGATIVE) CNT_INC(obd_neg_resp);
  return k;
}

static uint32_t primaryTx() { return isotp::requestIdFor(s_ext, s_primaryRx); }

// One value from one unit. Only the main unit (0) tells whether the car is on: another unit may
// stay awake for a while after the ignition went off, or miss a question without any meaning.
static bool readFrom(int unit, uint8_t pid, uint8_t* d, uint8_t need) {
  uint8_t r[2] = {0x01, pid}, resp[16];
  uint8_t nrc = 0;
  const uint32_t rx = s_ecus[unit];
  int k = req(isotp::requestIdFor(s_ext, rx), r, 2, resp, sizeof resp, rx, 150, &nrc);
  if (k == isotp::NEGATIVE) {
    // "busy" is no reason to stop asking; 31 = not available (now)
    if ((finalRefusal(nrc) || nrc == 0x31) && s_units.unit(pid) == unit) {
      Lock l;
      s_units.refused(pid, finalRefusal(nrc), millis());
    }
    return false;
  }
  if (k < 2 + need) {
    if (k == isotp::TIMEOUT) {
      if (unit == 0) s_timeoutStreak++;
      else s_units.pause(pid, millis());  // do not spend 150 ms on it in every round
    }
    return false;
  }
  if (unit == 0) {
    s_timeoutStreak = 0;
    s_lastOkMs = millis();
  }
  memcpy(d, resp + 2, need);
  return true;
}

static bool readMode01(uint8_t pid, uint8_t* d, uint8_t need) {
  const int unit = s_units.unit(pid);
  return unit >= 0 && unit < s_nEcus && s_units.due(pid, millis()) && readFrom(unit, pid, d, need);
}

// The general question reaches every unit, but some cars' gateways let only one answer through.
// The engine has most of the values, so it is then asked once by its own address.
static void addEngineUnit() {
  const uint32_t engine = engineId(s_ext);
  if (!s_nEcus || s_nEcus >= 8 || s_ecus[0] == engine) return;
  uint8_t r[2] = {0x01, 0x00}, resp[16];
  int k = req(isotp::requestIdFor(s_ext, engine), r, 2, resp, sizeof resp, engine, 300);
  if (k < 6 || resp[0] != 0x41 || resp[1] != 0x00) return;
  Lock l;
  s_ecus[s_nEcus++] = engine;
  engineFirst(s_ecus, s_nEcus, s_ext);
  s_primaryRx = s_ecus[0];
  LOGI(TAG, "engine unit answers only to its own address");
}

static void readUnitMaps() {
  {
    Lock l;
    s_units.clear();
  }
  for (int u = 0; u < s_nEcus && u < PidUnits::UNITS; u++) {
    sup::feed();
    for (uint8_t base = 0x00;; base += 0x20) {
      uint8_t d[4];
      // asked twice: one lost frame here would hide values for the whole drive
      if (!readFrom(u, base, d, 4) && !readFrom(u, base, d, 4)) break;
      Lock l;
      s_units.claim(u, base, d);
      if (!(d[3] & 0x01) || base == 0xE0) break;  // next range not supported
    }
  }
}

static void discoverPids() {
  addEngineUnit();
  readUnitMaps();
  if (const int m = s_units.main()) {  // the first unit has neither engine speed nor speed
    {
      Lock l;
      const uint32_t id = s_ecus[m];
      for (int i = m; i > 0; i--) s_ecus[i] = s_ecus[i - 1];
      s_ecus[0] = s_primaryRx = id;
    }
    s_timeoutStreak = 0;
    readUnitMaps();
  }
  int n = 0;
  size_t tn;
  const PidDef* t = pids::table(tn);
  for (size_t i = 0; i < tn; i++) n += supported(t[i].pid);
  LOGI(TAG, "vehicle supports %d of %u decoded PIDs", n, (unsigned)tn);
}

// VIN from mode 09 PID 02. Standard vehicles answer 17 characters (ISO 3779). Japanese
// domestic-market cars (e.g. a JDM 2019 Honda Insight, ZE4) have no VIN, only a chassis
// "frame number" like ZE4-1234567, which their ECUs return padded with 00 or spaces.
// Accepted: exactly 17 of [A-Z0-9], or a frame number [A-Z0-9]{2,6}-[0-9]{4,8}. Anything
// else (a truncated multi-frame answer, garbage) is ignored and retried later.
static bool plausibleVin(const char* v) {
  size_t n = strlen(v);
  const char* dash = strchr(v, '-');
  if (!dash) {
    if (n != 17) return false;
    for (size_t i = 0; i < n; i++)
      if (!isupper((unsigned char)v[i]) && !isdigit((unsigned char)v[i])) return false;
    return true;
  }
  size_t pre = dash - v, post = n - pre - 1;
  if (pre < 2 || pre > 6 || post < 4 || post > 8 || strchr(dash + 1, '-')) return false;
  for (size_t i = 0; i < pre; i++)
    if (!isupper((unsigned char)v[i]) && !isdigit((unsigned char)v[i])) return false;
  for (size_t i = pre + 1; i < n; i++)
    if (!isdigit((unsigned char)v[i])) return false;
  return true;
}

// Mode 09 PID 02 from one ECU. Not every car answers on the engine ECU: hybrids and
// Japanese-market cars may answer on another ECU, or only with a frame number ("ZE4-1234567"),
// or not at all - so readVin() asks the primary first, then every other ECU found.
static bool readVinFrom(uint32_t rx, bool announce) {
  uint8_t r[2] = {0x09, 0x02}, resp[40];
  int k = req(isotp::requestIdFor(s_ext, rx), r, 2, resp, sizeof resp, rx, 1500);
  if (k < 3 + 7 || resp[0] != 0x49 || resp[1] != 0x02) return false;
  // 49 02 01 <chars>; padding (00, space) skipped, lower case folded
  char vin[18];
  int j = 0;
  for (int i = 3; i < k; i++) {
    char ch = (char)resp[i];
    if (ch == 0 || ch == ' ') continue;
    if (j >= 17) return false;  // longer than any VIN / frame number
    vin[j++] = (char)toupper((unsigned char)ch);
  }
  vin[j] = 0;
  if (!plausibleVin(vin)) return false;
  bool changed;
  {
    Lock l;
    changed = strcmp(vin, s_vin) != 0;
    if (changed) LOGI(TAG, "VIN %s (ECU 0x%lX)", privacy::active() ? privacy::REDACTED : vin, (unsigned long)rx);
    strlcpy(s_vin, vin, sizeof s_vin);
  }
  // The sealed e2e/info envelope (VIN + PIDs) is otherwise sent only at MQTT connect - usually
  // before the car is switched on - so a VIN learned now would never reach the owner.
  if (changed && announce) report::sendVehicleInfo();
  return true;
}

// announce: send the sealed info envelope when the VIN changed (false when the caller
// sends it anyway, e.g. at ignition on).
static bool readVin(bool announce = true) {
  if (readVinFrom(s_primaryRx, announce)) return true;
  for (uint8_t e = 0; e < s_nEcus; e++)
    if (s_ecus[e] != s_primaryRx && readVinFrom(s_ecus[e], announce)) return true;
  LOGD(TAG, "no ECU reported a VIN (mode 09 PID 02)");
  return false;
}

// Cars without a 17-character VIN (Japanese market): the calibration ids of the engine unit
// tell the model apart (web portal docs/CAR_PROFILES.md §5). Sealed info only.
static void readCalIds() {
  bool need;
  {
    Lock l;
    need = strlen(s_vin) != 17;
    if (!need) s_cal.clear();
  }
  if (!need) return;
  uint8_t r[2] = {0x09, 0x04}, resp[72];
  int k = req(primaryTx(), r, 2, resp, sizeof resp, s_primaryRx, 1000);
  std::vector<std::string> ids;
  if (k > 0) diag::decodeCalIds(resp, k, ids, diag::MAX_ITEMS);
  Lock l;
  s_cal.swap(ids);
}

// The stored profile belongs to one car: tell the engine which one this is (hash only).
static void announceCar() {
  char vin[sizeof s_vin];
  {
    Lock l;
    strlcpy(vin, s_vin, sizeof vin);
  }
  car::setVin(vin);
}

static void dtcStr(uint8_t a, uint8_t b, char* out) {
  static const char T[] = "PCBU";
  static const char H[] = "0123456789ABCDEF";
  out[0] = T[a >> 6];
  out[1] = H[(a >> 4) & 3];
  out[2] = H[a & 0x0F];
  out[3] = H[b >> 4];
  out[4] = H[b & 0x0F];
  out[5] = 0;
}

static void readDtcs() {
  static const uint8_t MODES[3] = {0x03, 0x07, 0x0A};
  char found[3][MAX_DTC][6] = {};
  uint8_t cnt[3] = {0, 0, 0};
  // A unit that answered this question before and is silent now (busy, key just turned off) must
  // not read as "no fault codes": the list of that mode stays as it was and is asked again soon.
  static uint8_t answers[3];  // bit per unit in s_ecus
  static uint32_t units[8];
  if (memcmp(units, s_ecus, sizeof units)) {
    memcpy(units, s_ecus, sizeof units);
    memset(answers, 0, sizeof answers);
  }
  bool ok[3] = {true, true, true};
  for (int m = 0; m < 3; m++) {
    for (uint8_t e = 0; e < s_nEcus; e++) {          // every ECU (engine, transmission, ...)
      uint8_t r[1] = {MODES[m]}, resp[64];
      const uint8_t bit = 1u << e;
      int k = 0;
      for (int t = 0; t < 2 && k < 2; t++) {
        uint8_t nrc = 0;
        k = req(isotp::requestIdFor(s_ext, s_ecus[e]), r, 1, resp, sizeof resp, s_ecus[e], 1000, &nrc);
        if (k == isotp::NEGATIVE && finalRefusal(nrc)) break;
        if (!(answers[m] & bit) && t == 0 && m) break;  // never answered this mode: ask once
      }
      if (k < 2) {
        ok[m] &= !(answers[m] & bit);
        continue;
      }
      answers[m] |= bit;
      for (int i = 2; i + 1 < k && cnt[m] < MAX_DTC; i += 2) {  // 4x NN a b a b ...
        if (!resp[i] && !resp[i + 1]) continue;
        char c[6];
        dtcStr(resp[i], resp[i + 1], c);
        bool dup = false;
        for (int x = 0; x < cnt[m]; x++) dup |= !strcmp(found[m][x], c);
        if (!dup) strcpy(found[m][cnt[m]++], c);
      }
    }
  }
  ok[0] &= answers[0] != 0;  // nobody has ever told: unknown, not "none"
  if (!ok[0] && answers[0]) s_nextDtcMs = after(30000);
  uint8_t d[4];
  bool mil = s_mil;
  uint8_t milCount = s_milCount;
  if (s_nEcus && s_units.has(0, 0x01) && readFrom(0, 0x01, d, 4)) { mil = d[0] & 0x80; milCount = d[0] & 0x7F; }
  Lock l;
  for (int m = 0; m < 3; m++) {
    if (ok[m]) continue;
    memcpy(found[m], s_dtc[m], sizeof found[m]);
    cnt[m] = s_nDtc[m];
  }
  bool changed = mil != s_mil || memcmp(cnt, s_nDtc, 3) || memcmp(found, s_dtc, sizeof found);
  memcpy(s_dtc, found, sizeof found);
  memcpy(s_nDtc, cnt, 3);
  if (ok[0]) s_dtcSeq++;  // a read the alert rules may compare with
  s_mil = mil;
  s_milCount = milCount;
  if (changed) {
    s_dtcChanged = true;
    LOGI(TAG, "DTC stored %u pending %u permanent %u MIL %s", cnt[0], cnt[1], cnt[2], mil ? "ON" : "off");
  }
}

// Erasing codes is a write to the car: only standing, with the engine off (SAE J1979), and now or
// not at all - a request must never wait for the next drive. nullptr = may go ahead.
static const char* clearRefused() {
  if (s_state != State::Running) return "ignition off";
  if (!fresh(0x0D, 3000)) return "speed unknown";
  if (s_vals[0x0D].v >= 1) return "moving";
  if (fresh(0x0C, 3000) && s_vals[0x0C].v >= 1) return "engine running";
  return nullptr;
}

static void clearDtcs() {
  if (const char* why = clearRefused()) {
    LOGW(TAG, "clear DTC refused: %s", why);
    char ev[64];
    snprintf(ev, sizeof ev, "{\"ok\":false,\"why\":\"%s\"}", why);
    bus::event("dtc_clear", ev);
    return;
  }
  uint8_t r[1] = {0x04}, resp[8];
  // a car that ignores the general address is asked where it answers
  int k = s_direct ? req(primaryTx(), r, 1, resp, sizeof resp, s_primaryRx, 2000)
                   : req(isotp::functionalId(s_ext), r, 1, resp, sizeof resp, 0, 2000);
  LOGW(TAG, "clear DTC (mode 04) -> %s", k > 0 ? "ok" : "failed (engine must be off, ignition on)");
  bus::event("dtc_clear", k > 0 ? "{\"ok\":true}" : "{\"ok\":false}");
  s_nextDtcMs = after(2000);
}

// Custom requests may only READ (the tracker must never change a car): OBD-II modes 01 02
// 05 06 09, UDS 19 ReadDTCInformation and 22 ReadDataByIdentifier, KWP2000 1A / 21. Refused:
// session control (10), ECU reset (11), clear (04, 14), security access (27), writes (2E 3B),
// routines (31), I/O control (2F 30), downloads (34-37), communication control (28), ...
static bool readOnlyService(uint8_t sid) {
  switch (sid) {
    case 0x01: case 0x02: case 0x05: case 0x06: case 0x09:
    case 0x19: case 0x1A: case 0x21: case 0x22:
      return true;
    default:
      return false;
  }
}

static void parseCustom() {
  if (!strcmp(s_customCfg, cfg().obd_custom)) return;
  strlcpy(s_customCfg, cfg().obd_custom, sizeof s_customCfg);
  s_nCustom = 0;
  char buf[200];
  strlcpy(buf, s_customCfg, sizeof buf);
  for (char* item = strtok(buf, ";"); item && s_nCustom < 6; item = strtok(nullptr, ";")) {
    unsigned long tx = 0, every = 0;
    char hex[16] = "";
    if (sscanf(item, "%lx:%15[0-9A-Fa-f]:%lu", &tx, hex, &every) != 3 || strlen(hex) < 2 || strlen(hex) > 14) {
      LOGW(TAG, "bad custom request '%s'", item);
      continue;
    }
    char sb[3] = {hex[0], hex[1], 0};
    if (!readOnlyService((uint8_t)strtoul(sb, nullptr, 16))) {
      LOGW(TAG, "custom request '%s' refused: service %s is not read-only", item, sb);
      continue;
    }
    Custom& c = s_custom[s_nCustom];
    c.tx = tx;
    c.len = strlen(hex) / 2;
    for (int i = 0; i < c.len; i++) { char b[3] = {hex[2 * i], hex[2 * i + 1], 0}; c.req[i] = strtoul(b, nullptr, 16); }
    c.everyMs = max<unsigned long>(every, 2) * 1000UL;  // at most one request per 2 s each
    c.next = 0;
    snprintf(c.key, sizeof c.key, "%lX:%s", tx, hex);
    c.last[0] = 0;
    s_nCustom++;
  }
  LOGI(TAG, "%u custom requests configured", s_nCustom);
}

static void runCustom() {
  for (uint8_t i = 0; i < s_nCustom; i++) {
    Custom& c = s_custom[i];
    if (!due(c.next)) continue;
    c.next = after(c.everyMs);
    uint8_t resp[64];
    bool ext = c.tx > 0x7FF;
    uint32_t rx = ext ? (0x18DAF100 | ((c.tx >> 8) & 0xFF)) : c.tx + 8;
    int k = isotp::request(s_can, ext, c.tx, c.req, c.len, resp, sizeof resp, rx, 500);
    Lock l;
    if (k > 0) {
      int j = 0;
      for (int b = 0; b < k && j < (int)sizeof(c.last) - 3; b++) j += snprintf(c.last + j, sizeof(c.last) - j, "%02X", resp[b]);
    } else {
      snprintf(c.last, sizeof c.last, "ERR%d", k);
    }
  }
}

// Normal polling mode: OBD answers plus the control units of the car profile.
static void configurePolling(uint16_t kbps) {
  s_carGen = car::generation();  // before the ids: a change in between is seen next time
  uint32_t ids[Tcan4550::MAX_EXTRA_IDS];
  int n = car::answerIds(ids, Tcan4550::MAX_EXTRA_IDS);
  s_can.setExtraIds(ids, n);
  s_can.configure(kbps, false, s_sniff, false);
}

// Before the tracker sends to a maker-specific id for the first time in a drive it stays silent
// for a second and listens on exactly these ids (hardware filter, so none is missed on a busy
// bus). A diagnostic request id must be quiet without a tester: one that is not belongs to this
// car's own traffic, or to another tester that is plugged in, and is never used.
static void listenBeforeAsking() {
  uint32_t gen = car::generation();
  uint32_t ids[Tcan4550::MAX_EXTRA_IDS], used[Tcan4550::MAX_EXTRA_IDS];
  int n = car::requestIds(ids, Tcan4550::MAX_EXTRA_IDS), nUsed = 0;
  bool ok = true;
  if (n) {
    s_can.setExtraIds(ids, n);
    ok = s_can.configure(s_kbps, true, false, false);
    uint32_t t0 = millis();
    CanFrame f;
    while (ok && millis() - t0 < 1000) {
      while (s_can.receive(f)) {
        bool ours = false, known = false;
        for (int i = 0; i < n; i++) ours |= !f.ext && ids[i] == f.id;
        for (int i = 0; i < nUsed; i++) known |= used[i] == f.id;
        if (ours && !known) used[nUsed++] = f.id;
      }
      s_can.waitRx(20);
    }
    s_lastOkMs += millis() - t0;
  }
  configurePolling(s_kbps);
  if (!ok) return;  // could not listen: ask nothing, try again
  if (nUsed) LOGW(TAG, "car profile: %d address(es) used by the car itself - not asked", nUsed);
  car::listened(gen, used, nUsed);
  if (nUsed) report::sendVehicleInfo();  // fewer questions, maybe none
}

// One maker-specific question per pass at most (car_engine.h decides which and when). Outside
// req(): a control unit that stays silent is normal here and must not count as "ECU silent".
static void runCar() {
  if (s_carGen != car::generation()) configurePolling(s_kbps);  // new or removed profile
  if (!car::active()) return;
  if (s_timeoutStreak) return;  // the engine unit stopped answering: the car may be going off
  bool standing = fresh(0x0D, 3000) && s_vals[0x0D].v < 1;
  if (car::mustListen()) {
    if (standing) listenBeforeAsking();
    return;
  }
  car::Request r;
  uint32_t token;
  if (!car::next(standing, r, token)) return;
  static uint8_t resp[car::MAX_ANSWER];  // OBD task only
  uint8_t nrc = 0;
  isotp::Unit u{r.tx, r.rx, r.hasX, r.x, r.y};
  uint32_t t0 = millis();
  int k = isotp::requestUnit(s_can, u, r.q, r.qn, resp, sizeof resp, 300, &nrc);
  s_lastOkMs += millis() - t0;  // time spent here is no silence of the engine unit
  // 21 = busy, repeat: no refusal, try again
  bool changed = car::result(token, resp, k, k == isotp::NEGATIVE && nrc != 0x21);
  if (changed) report::sendVehicleInfo();  // sealed: which questions this car answers
}

// ------------------------------------------------------------------ trip / events
static void tripStart() {
  s_trip = Trip{};
  s_trip.startEpoch = clockx::now();
  s_trip.startMs = millis();
  s_prevSpeed = -1;
}

// Fuel flow now, L/h; < 0 = this car gives nothing to tell it from. The caller holds no lock:
// only the OBD task writes the values.
static float fuelNow(uint32_t maxAgeMs, bool* measured) {
  *measured = fresh(0x5E, maxAgeMs);
  if (*measured) return s_vals[0x5E].v;
  float maf = -1;
  if (fresh(0x10, maxAgeMs)) maf = s_vals[0x10].v;
  else if (!supported(0x10) && fresh(0x0C, maxAgeMs))  // no air flow sensor: from the engine size
    maf = airFlow(cfg().engine_cc, s_vals[0x0C].v, fresh(0x43, 12000) ? s_vals[0x43].v : -1,
                  fresh(0x0B, 12000) ? s_vals[0x0B].v : -1, fresh(0x0F, 62000) ? s_vals[0x0F].v : 30);
  if (maf < 0) return -1;
  if (supported(0x51) && !s_vals[0x51].ms) return -1;  // a diesel must not count as petrol meanwhile
  return fuelLph(maf, fresh(0x44, 12000) ? s_vals[0x44].v : 0, s_vals[0x51].ms ? (int)s_vals[0x51].v : -1);
}

static void tripEnd() {
  char d[288], fuel[48] = "";
  if (s_trip.fuel.known())
    snprintf(fuel, sizeof fuel, "\"fuel_l\":%.2f,\"fuel_src\":\"%s\",", s_trip.fuel.litres(), s_trip.fuel.source());
  snprintf(d, sizeof d,
           "{\"start\":%lu,\"dur_s\":%lu,\"km\":%.2f,\"max_kmh\":%.0f,\"idle_s\":%.0f,%s"
           "\"harsh_accel\":%u,\"harsh_brake\":%u,\"over_rev\":%u}",
           (unsigned long)s_trip.startEpoch, (unsigned long)((millis() - s_trip.startMs) / 1000), s_trip.km,
           s_trip.maxKmh, s_trip.idleS, fuel, s_trip.harshAccel, s_trip.harshBrake, s_trip.overRev);
  bus::event("trip_end", d);
}

static void updateTrip() {
  if (!fresh(0x0D, 3000)) return;
  float v = s_vals[0x0D].v;
  uint32_t now = s_vals[0x0D].ms;
  if (s_prevSpeed >= 0 && now != s_prevSpeedMs) {
    float dt = (now - s_prevSpeedMs) / 1000.0f;
    if (dt > 0 && dt < 5) {
      s_trip.km += (v + s_prevSpeed) / 2 * dt / 3600.0f;
      if (engineRunning() && v < 1) s_trip.idleS += dt;
      bool measured;
      float lph = fuelNow(3000, &measured);
      s_trip.fuel.add(lph, measured, dt);
      float acc = (v - s_prevSpeed) / dt;  // km/h per s
      if (millis() - s_lastHarshMs > 5000) {
        char d[64];
        bool accel = acc > 12, brake = acc < -14;
        if (accel || brake) {
          if (accel) s_trip.harshAccel++;
          else s_trip.harshBrake++;
          s_lastHarshMs = millis();
          snprintf(d, sizeof d, "{\"kmh_s\":%.1f,\"kmh\":%.0f}", acc, v);
          bus::event(accel ? "harsh_accel" : "harsh_brake", d);
          Lock l;
          s_harsh = {s_harsh.seq + 1, accel, acc, v};
        }
      }
    }
  }
  if (v > s_trip.maxKmh) s_trip.maxKmh = v;
  if (fresh(0x0C, 3000) && s_vals[0x0C].v > 4500 && millis() - s_lastHarshMs > 5000) {
    s_trip.overRev++;
    s_lastHarshMs = millis();
  }
  s_prevSpeed = v;
  s_prevSpeedMs = now;
}

// No position, and the surroundings changed: the car may have left its garage (LeaveHint).
static bool seemsToLeave() {
  static uint32_t next = 0, lastSky = 0;
  const uint32_t now = millis();
  if (s_reply.settled()) return false;  // never answers: trips come from the movement
  if (due(next)) {
    next = after(5000);
    LocInfo li{};
    gnss::snapshot(li);
    const bool fix = li.valid && li.src == LocSrc::Gnss;
    NetInfo n{};
    cell::snapshot(n);
    s_leave.cell(now, n.cellId, fix);
    uint32_t at = 0;
    const uint8_t sats = gnss::skySignal(&at);
    if (at != lastSky) {
      lastSky = at;
      if (!fix) s_leave.sky(now, sats);
    }
  }
  return s_leave.ask(now);
}

// ------------------------------------------------------------------ detection
// Listen without transmitting: frames received without errors => bitrate is right.
static int passiveListen(uint16_t kbps, uint32_t ms, bool* errors) {
  s_can.configure(kbps, true, true, false);
  const uint8_t recBefore = s_can.status().rec;  // also clears the last error code
  uint32_t t0 = millis();
  int n = 0;
  CanFrame f;
  while (millis() - t0 < ms) {
    while (s_can.receive(f)) { n++; sniffHook(f); }
    s_can.waitRx(5);
  }
  CanStatus st = s_can.status();
  *errors = listenErrors(recBefore, st.rec, st.lec);
  return n;
}

// Ask 01 00 and collect every ECU that answers: all units at once (functional address), or with
// `direct` only the engine unit by its own address - some cars ignore the general question.
// tries > 1 (only on a bus with clean traffic, so at the right bitrate): the frame goes out
// single-shot, and on a busy bus it can lose against the car's own frames - then ask again.
static bool probe(uint16_t kbps, bool ext, bool direct, int tries, bool* refused) {
  s_can.configure(kbps, false, false, true);  // OBD filters, single-shot transmit
  uint8_t sf[8] = {0x02, 0x01, 0x00, 0, 0, 0, 0, 0};
  const uint32_t engine = engineId(ext);
  CanFrame f{};
  f.id = direct ? isotp::requestIdFor(ext, engine) : isotp::functionalId(ext);
  f.ext = ext;
  f.dlc = 8;
  memcpy(f.data, sf, 8);
  CanFrame rx;
  while (s_can.receive(rx)) {}
  uint8_t n = 0;
  uint32_t ecus[8];
  for (int t = 0; t < tries && !n; t++) {
    if (!s_can.send(f)) return false;
    uint32_t t0 = millis();
    while (millis() - t0 < 300) {
      if (!s_can.receive(rx)) {
        uint32_t left = 300 - (millis() - t0);
        s_can.waitRx(left > 20 ? 20 : (left ? left : 1));
        continue;
      }
      if (rx.ext != ext || !isotp::isResponseId(ext, rx.id)) continue;
      if (rx.data[1] == 0x41 && rx.data[2] == 0x00) {
        bool dup = false;
        for (int i = 0; i < n; i++) dup |= ecus[i] == rx.id;
        if (!dup && n < 8) ecus[n++] = rx.id;
      } else if (direct && rx.id == engine && rx.data[1] == 0x7F && rx.data[2] == 0x01 && finalRefusal(rx.data[3])) {
        *refused = true;
      }
    }
    if (*refused || s_can.lastSent()) break;
  }
  CanStatus st = s_can.status();
  if (st.busOff) s_can.recoverBusOff();
  if (!n) return false;
  engineFirst(ecus, n, ext);
  Lock l;
  memcpy(s_ecus, ecus, sizeof ecus);
  s_nEcus = n;
  s_primaryRx = ecus[0];
  s_ext = ext;
  s_kbps = kbps;
  s_direct = direct;
  if (s_bus.found(kbps, ext)) {
    Preferences nv;
    if (nv.begin("obd", false)) {
      nv.putUInt("bus", s_bus.pack());
      nv.end();
    }
  }
  return true;
}

// The result of ReplyWatch changed: keep it over a restart (it is learned only while driving)
// and tell the owner and the console.
static void replyChanged() {
  s_replyNow = s_reply.get();
  Preferences nv;
  if (nv.begin("obd", false)) {
    nv.putUChar("reply", (uint8_t)s_replyNow);
    nv.end();
  }
  const char* name = replyName(s_replyNow);
  LOGI(TAG, "car answers: %s", name ? name : "not known yet");
  report::send("info");  // plain bus state + sealed vehicle info
}

static bool driving() {
  LocInfo li{};
  gnss::snapshot(li);
  return li.valid && li.src == LocSrc::Gnss && li.ageMs < 10000 && li.speedKmh > 10.0f;
}

static bool detect(bool quick) {
  s_detectAttempts++;
  const Config& c = cfg();
  // Hardware pre-check: if the controller cannot even enter configuration (TCAN4550
  // answers on SPI but never reaches INIT - typically no 12 V supply from the vehicle,
  // e.g. on a bench), sweeping every bitrate/ID mode only repeats the same failure and
  // floods the log (2 lines per attempt). Fail once and let the caller retry later.
  if (!s_can.configure(c.obd_bitrate ? c.obd_bitrate : 500, true, true, false)) {
    strlcpy(s_lastErr, "CAN not ready (no 12 V from vehicle?)", sizeof s_lastErr);
    return false;
  }
  uint16_t rates[2] = {500, 250};
  int nRates = 2;
  if (c.obd_bitrate) { rates[0] = c.obd_bitrate; nRates = 1; }
  else if (s_bus.kbps()) {
    rates[0] = s_bus.kbps();  // known vehicle: its bitrate first, or only
    rates[1] = rates[0] == 500 ? 250 : 500;
    if (quick) nRates = 1;
  }
  bool modes[2] = {false, true};
  int nModes = 2;
  if (c.obd_idmode == 1) { nModes = 1; }
  else if (c.obd_idmode == 2) { modes[0] = true; nModes = 1; }
  else if (quick && s_bus.kbps()) { modes[0] = s_bus.ext(); nModes = 1; }

  bool heard = false, refused = false;
  const bool moving = driving();
  for (int i = 0; i < nRates; i++) {
    bool errors = false;
    int frames = passiveListen(rates[i], 250, &errors);
    if (!frames && errors) {
      LOGD(TAG, "%u kbit/s: bus errors while listening -> wrong bitrate, not transmitting", rates[i]);
      if (quick) s_bus.doubt();  // maybe another car: the next attempt searches everything
      continue;
    }
    heard |= frames > 0;
    // all units at once first; the engine unit alone only when the car is awake (traffic, driving)
    for (int direct = 0; direct < (frames || moving ? 2 : 1); direct++) {
      for (int m = 0; m < nModes; m++) {
        sup::feed();
        if (probe(rates[i], modes[m], direct, frames ? 3 : 1, &refused)) {
          configurePolling(rates[i]);
          LOGI(TAG, "vehicle found: CAN %u kbit/s %s-bit, %u ECU(s), primary 0x%lX%s", rates[i], modes[m] ? "29" : "11",
               s_nEcus, (unsigned long)s_primaryRx, direct ? " (asked directly)" : "");
          if (s_reply.answered()) replyChanged();
          return true;
        }
      }
    }
  }
  if (s_reply.failed(moving, heard, refused)) replyChanged();
  return false;
}

static WakePace s_wake;

static void onIgnitionOn() {
  // "Running" first: what follows takes seconds (some cars answer the VIN slowly or not at all)
  // and the first position of the drive waits for the ignition (1.8.5). Values stay unknown
  // until they are read, as before.
  tripStart();
  setState(State::Running);
  s_unitsBusOff = false;
  s_timeoutStreak = 0;
  s_lastOkMs = millis();
  for (auto& t : s_tierNext) t = 0;
  discoverPids();
  if (!readVin(false) && !s_vin[0]) {  // re-read every drive: the tracker may move to another car
    s_vinBackoffMs = 60000;  // each drive starts the retry ladder again
    s_nextVinMs = after(s_vinBackoffMs);
  }
  readCalIds();
  announceCar();
  car::drive();
  // VIN + supported PIDs of this car to the owner (sealed e2e/info); the copy sent at MQTT
  // connect predates the drive (car off -> no VIN, no PIDs).
  report::sendVehicleInfo();
  s_nextDtcMs = after(3000);
  char d[96];
  snprintf(d, sizeof d, "{\"proto\":\"CAN%s/%u\",\"ecus\":%u,\"vin\":\"%s\"}", s_ext ? "29" : "11", s_kbps, s_nEcus, s_vin);
  bus::event("ignition_on", d);
}

static void onIgnitionOff() {
  s_wake.ignitionOff(millis());
  s_leave.parked(millis());
  setState(State::IgnOff);
  s_can.configure(s_bus.kbps() ? s_bus.kbps() : 500, true, true, false);  // listen only
}

// ------------------------------------------------------------------ full diagnosis
// Device limit of the e2e/diag plaintext: the spec allows 11 KB, but one MQTT publish of the
// A7672 is at most 10240 B (AT+CMQTTPAYLOAD), so the sealed envelope must stay below
// bus::MAX_PAYLOAD - see e2ee::MAX_DIAG_PLAINTEXT. diag::toJson truncates to this.
static constexpr size_t DIAG_MAX = e2ee::MAX_DIAG_PLAINTEXT < diag::SPEC_MAX_BYTES ? e2ee::MAX_DIAG_PLAINTEXT
                                                                                   : diag::SPEC_MAX_BYTES;

// Hand the report to the E2EE sink (sealed e2e/diag, QoS 1, offline-buffered) and release
// the gate. Exactly one call per accepted "diag read". Contents are never logged.
static void finishDiag(std::string& json, bool units) {
  bool ok = !json.empty() && bus::publishPrivate(units ? "units" : "diag", json.c_str(), 1, false, true);
  if (ok) CNT_INC(diag_sent);
  else CNT_INC(diag_fail);
  LOGI(TAG, "diagnosis report %s (%u B)", ok ? "queued" : "NOT queued", (unsigned)json.size());
  std::fill(json.begin(), json.end(), '\0');
  Lock l;
  r_diag = false;
  s_diagGate.finish();
}

static void runDiag() {
  char id[sizeof s_diagReq];
  uint32_t ecus[8];
  uint8_t nEcus;
  char vin[18];
  uint8_t sup01[32];
  bool mil;
  {
    Lock l;
    strlcpy(id, s_diagReq, sizeof id);
    memcpy(ecus, s_ecus, sizeof ecus);
    nEcus = s_nEcus;
    strlcpy(vin, s_vin, sizeof vin);
    memcpy(sup01, s_units.of(0), sizeof sup01);  // the report asks these from the main unit
    mil = s_mil;
  }
  sup::setNote(s_hb, "diag");
  LOGI(TAG, "full diagnosis started (%u ECU)", nEcus);
  uint32_t t0 = millis();
  std::string json;
  {
    std::unique_ptr<diag::Report> rep(new (std::nothrow) diag::Report());
    if (!rep) {
      json = diag::errorJson(clockx::now(), id, "out of memory");
    } else {
      diag::Context c;
      c.ext = s_ext;
      c.kbps = s_kbps;
      c.ecus = ecus;
      c.nEcus = nEcus;
      c.vin = vin;
      c.mil = mil;
      c.supported01 = sup01;
      c.request = [](uint32_t rx, const uint8_t* q, uint8_t n, uint8_t* resp, size_t cap, uint32_t to) {
        int k = req(isotp::requestIdFor(s_ext, rx), q, n, resp, cap, rx, to);
        if (k > 0) s_lastOkMs = millis();  // a long diagnosis is not "ECU silent"
        return k;
      };
      c.nowMs = []() { return (uint32_t)millis(); };
      diag::run(c, *rep);
      rep->ts = clockx::now();
      rep->req = id;
      bool cut = false;
      json = diag::toJson(*rep, DIAG_MAX, &cut);
      if (cut) LOGW(TAG, "diagnosis report truncated to %u B", (unsigned)DIAG_MAX);
    }
  }
  LOGI(TAG, "full diagnosis done in %lu ms", (unsigned long)(millis() - t0));
  finishDiag(json, false);
}

// ---- fault codes of all control units (unit_scan.h has the rules)
// Asked before every request: may the tracker go on? Reads the speed itself, because the
// normal polling pauses meanwhile (trips, alerts and the immobilizer need it too).
static const char* unitsStop() {
  if (s_can.status().busOff) {
    s_unitsBusOff = true;
    s_busOffs++;
    if (car::active()) car::suspend();  // as in checkBus(): only standard questions in this drive
    sup::report("can", "bus_off", "CAN controller bus-off while reading all units");
    return "bus fault";
  }
  if (!fresh(0x0D, 1000)) {
    uint8_t d[1];
    if (readMode01(0x0D, d, 1)) {
      Lock l;
      s_vals[0x0D] = {(float)d[0], millis()};
    }
  }
  if (s_timeoutStreak >= 3) return "ignition off";
  if (!fresh(0x0D, 3000)) return "speed unknown";  // never guess that it stands
  return s_vals[0x0D].v < 1 ? nullptr : "moving";
}

// Silent for 3 s: which 11-bit diagnostic ids does the car use itself, is another tester
// plugged in (it would get our answers and we its)? nullptr = free to ask.
static const char* unitsListen(unitscan::Heard& heard) {
  if (!s_can.configure(s_kbps, true, false, false)) return "bus fault";
  bool tester = false;
  uint32_t t0 = millis();
  CanFrame f;
  while (millis() - t0 < 3000) {
    while (s_can.receive(f)) {
      if (f.ext || isotp::isResponseId(false, f.id)) tester |= isotp::isResponseId(f.ext, f.id);
      if (!f.ext) heard.add(f.id);
    }
    sup::feed();
    s_can.waitRx(20);
  }
  s_lastOkMs = millis();
  if (!s_can.configure(s_kbps, false, false, false)) return "bus fault";
  return tester ? "other tester" : nullptr;
}

static void runUnits() {
  sup::setNote(s_hb, "units");
  uint32_t t0 = millis();
  std::string json;
  {
    std::unique_ptr<unitscan::Report> rep(new (std::nothrow) unitscan::Report());
    char id[sizeof s_diagReq];
    {
      Lock l;
      strlcpy(id, s_diagReq, sizeof id);
    }
    if (!rep) {
      json = diag::errorJson(clockx::now(), id, "out of memory");
    } else {
      unitscan::Heard heard;
      const char* why = unitsStop();
      if (!why) {
        s_can.setDiagRange(true);
        why = unitsListen(heard);
        if (!why) {
          unitscan::Hooks h;
          h.ask = [](uint32_t tx, uint32_t rx, const uint8_t* q, uint8_t n, uint8_t* resp, size_t cap, uint32_t to,
                     uint32_t* from, uint8_t* nrc) {
            int k = isotp::requestAny(s_can, tx, rx, q, n, resp, cap, to, from, nrc);
            s_lastOkMs = millis();  // a unit that is not there is no silence of the engine unit
            return k;
          };
          h.stop = unitsStop;
          h.nowMs = []() { return (uint32_t)millis(); };
          unitscan::run(s_ext, s_kbps, heard, h, *rep);
        }
        s_can.setDiagRange(false);
        configurePolling(s_kbps);
      }
      if (why) rep->error = why;
      rep->ts = clockx::now();
      rep->req = id;
      json = unitscan::toJson(*rep);
      // counts only: which units and codes there are is the owner's business
      LOGI(TAG, "all units: %d addresses in %lu ms%s", rep->asked, (unsigned long)(millis() - t0),
           rep->error.empty() ? "" : ", ended early");
    }
  }
  finishDiag(json, true);
}

// A scheduled diagnosis that can no longer run (ignition off, OBD disabled, chip lost)
// still gets its one report - with the reason in errors - and releases the gate.
static void abortDiagIfIdle() {
  if (!r_diag || s_state == State::Running || s_state == State::Detect) return;
  char id[sizeof s_diagReq];
  bool units;
  {
    Lock l;
    strlcpy(id, s_diagReq, sizeof id);
    units = s_diagUnits;
  }
  std::string json = diag::errorJson(clockx::now(), id, s_state == State::IgnOff ? "ignition off" : "no obd");
  finishDiag(json, units);
}

bool diagCommand(const std::string& id, const std::string& line, std::string& out) {
  // "diag <sub>": the sub-command is the second word (case-insensitive)
  std::string sub;
  size_t p = line.find_first_of(" \t");
  if (p != std::string::npos) {
    size_t q = line.find_first_not_of(" \t", p);
    if (q != std::string::npos) sub = line.substr(q, line.find_first_of(" \t", q) - q);
  }
  for (auto& ch : sub) ch = (char)tolower((unsigned char)ch);
  const bool units = sub == "units";
  if (!units && sub != "read") {
    out = "usage: diag read | diag units";
    return false;
  }
  State st = s_state;
  bool ok = false;
  if (st == State::Disabled || st == State::NoChip || !s_kbps) out = "no obd";  // no CAN OBD vehicle found
  else if (st != State::Running) out = "ignition off";                        // known vehicle, ECUs asleep
  else if (units && !(fresh(0x0D, 5000) && s_vals[0x0D].v < 1)) out = "moving";  // or not known: only standing
  else if (units && s_unitsBusOff) out = "bus fault";                         // not again in this drive
  else {
    Lock l;
    if (const char* busy = s_diagGate.tryStart(millis())) {
      out = busy;
    } else {
      strlcpy(s_diagReq, id.c_str(), sizeof s_diagReq);
      s_diagUnits = units;
      r_diag = true;
      out = units ? "units scheduled" : "diag scheduled";
      ok = true;
    }
  }
  if (!ok) CNT_INC(diag_refused);
  return ok;
}

// ------------------------------------------------------------------ task
static void pollTiers() {
  size_t tn;
  const PidDef* t = pids::table(tn);
  for (int tier = 0; tier < 4; tier++) {
    if (!due(s_tierNext[tier])) continue;
    s_tierNext[tier] = after(pids::TIER_MS[tier]);
    for (size_t i = 0; i < tn; i++) {
      if (t[i].tier != tier || !supported(t[i].pid)) continue;
      uint8_t d[4];
      if (readMode01(t[i].pid, d, t[i].len)) {
        float v = t[i].decode(d);
        Lock l;
        s_vals[t[i].pid] = {v, millis()};
      }
      sup::feed();
      if (s_timeoutStreak >= 6) return;
    }
  }
}

// ---- vehicle supply ------------------------------------------------------------------
// The TCAN4550's VSUP comes from the vehicle (OBD pin 16); the ESP32 and the modem can
// keep running from another supply (USB, bench). The board has no ADC on VSUP, so the chip
// is the sensor: without VSUP it does not answer SPI. Unplugging the tracker is normal
// operation, not a fault - it is reported once as the ops event vehicle_power (no
// warning to acknowledge); only a supply DIP while still plugged in (UVSUP latched, chip
// still powered) and a chip that stays silent while GNSS shows the vehicle driving are
// watchdog warnings (MQTT_PROTOCOL.md).
enum class VPow : uint8_t { Unknown, Present, Absent };
static volatile VPow s_vpow = VPow::Unknown;  // read by power + alerts (other tasks)
static uint32_t s_absentMovingMs = 0;  // since when absent while GNSS reports driving (0 = no)
static bool s_silentReported = false;
static bool s_uvsupRecheck = false;  // a lone UVSUP waits 3 s for a re-check (unplug or dip?)

Supply vehicleSupply() {
  VPow v = s_vpow;
  return v == VPow::Present ? Supply::Present : v == VPow::Absent ? Supply::Absent : Supply::Unknown;
}

static const char* vpowName() {
  return s_vpow == VPow::Present ? "present" : s_vpow == VPow::Absent ? "absent" : "unknown";
}

static void setVehiclePower(bool present) {
  VPow n = present ? VPow::Present : VPow::Absent;
  if (n == s_vpow) return;
  bool startInCar = s_vpow == VPow::Unknown && present;  // the normal start: nothing to tell
  s_vpow = n;
  s_absentMovingMs = 0;
  s_silentReported = false;
  if (present) LOGI(TAG, "vehicle supply present (CAN chip answers)");
  else LOGW(TAG, "no vehicle supply - CAN chip silent (tracker unplugged?)");
  if (present && !startInCar) {  // maybe another car now
    s_bus.doubt();
    if (s_reply.replugged()) replyChanged();
  }
  if (!startInCar) bus::event("vehicle_power", present ? "{\"state\":\"present\"}" : "{\"state\":\"absent\"}");
}

// Chip silent for 2 min while the vehicle drives: plugged into a running car VSUP must be
// there, so this is a chip / wiring fault, not an unplug. GNSS only (a network position
// does not prove driving). Once per absent period.
static void checkSilentWhileDriving() {
  if (s_vpow != VPow::Absent || s_silentReported) return;
  LocInfo li{};
  gnss::snapshot(li);
  bool driving = li.valid && li.src == LocSrc::Gnss && li.moving && li.speedKmh >= 15.0f;
  if (!driving) { s_absentMovingMs = 0; return; }
  if (!s_absentMovingMs) { s_absentMovingMs = millis() | 1; return; }
  if (millis() - s_absentMovingMs < 120000) return;
  s_silentReported = true;
  LOGE(TAG, "CAN chip silent while the vehicle drives - chip or wiring fault");
  sup::report("can", "silent", "TCAN4550 silent while driving (2 min)");
}

// The chip stopped answering SPI: no VSUP (unplugged) - re-probe from NoChip.
static void chipLost() {
  s_uvsupRecheck = false;  // the UVSUP was the start of the unplug, not a dip
  strlcpy(s_lastErr, "no vehicle supply", sizeof s_lastErr);
  CNT_INC(obd_reinit);
  setVehiclePower(false);
  setState(State::NoChip);
}

static void checkBus() {
  static uint32_t next = 0, busOffWindow = 0;
  static uint8_t busOffCount = 0;
  if (!due(next)) return;
  next = after(1000);
  CanStatus st = s_can.status();
  if (st.busOff) {
    s_busOffs++;
    if (car::active()) {  // whatever the reason: only the standard questions for the rest of the drive
      car::suspend();
      report::sendVehicleInfo();
    }
    s_can.recoverBusOff();
    sup::report("can", "bus_off", "CAN controller bus-off, recovered");
    if (millis() - busOffWindow > 60000) { busOffWindow = millis(); busOffCount = 0; }
    if (++busOffCount >= 3) {
      LOGE(TAG, "repeated bus-off -> re-detect");
      sup::report("can", "reinit", "repeated bus-off");
      strlcpy(s_lastErr, "repeated bus-off", sizeof s_lastErr);
      CNT_INC(obd_reinit);
      setState(State::Detect);
    }
  }
  static uint8_t spiCheck = 0;
  if (++spiCheck >= 10) {
    spiCheck = 0;
    if (!s_can.alive()) chipLost();
  }
}

static void task(void*) {
  s_hb = sup::registerTask("obd", 60000);
  {
    Preferences nv;
    if (nv.begin("obd", true)) {  // absent before 1.8.3: not known yet
      s_reply.load(nv.getUChar("reply", 0));
      s_replyNow = s_reply.get();
      s_bus.load(nv.getUInt("bus", 0));  // absent before 1.8.4
      nv.end();
    }
  }
  const bool kept = esp_reset_reason() == ESP_RST_SW && s_keptWait.magic == WAIT_MAGIC;
  s_probeWait.start(kept ? s_keptWait.s : 0, cfg().obd_off_probe_s, cfg().obd_off_max_s);
  s_task = xTaskGetCurrentTaskHandle();
  isotp::setHook(sniffHook);
  uint32_t nextProbe = 0, nextChipTry = 0, nextChipFull = 0;
  // Seconds until the next question while the ignition is off; kept for the next start.
  auto keepWait = [](int32_t s) {
    s_keptWait = {WAIT_MAGIC, s};
    return s * 1000UL;
  };
  for (;;) {
    sup::beat(s_hb);
    if (!cfg().obd_enable) {
      if (s_state != State::Disabled) setState(State::Disabled);
      abortDiagIfIdle();
      vTaskDelay(pdMS_TO_TICKS(1000));
      continue;
    }
    RawTx rt;
    while (xQueueReceive(s_rawQ, &rt, 0) == pdTRUE) {
      CanFrame f{};
      f.id = rt.id; f.ext = rt.ext; f.dlc = rt.len;
      memcpy(f.data, rt.d, rt.len);
      LOGI(TAG, "raw tx %lX -> %s", (unsigned long)rt.id, s_can.send(f) ? "ok" : "fail");
    }
    abortDiagIfIdle();
    if (r_dtcClear) { r_dtcClear = false; clearDtcs(); }

    // PCB v0.3 has no wired WAKE pin (RST is the substitute): keep the TCAN4550 awake and
    // notice a dead, reset or faulted chip within 30 s, in every state where it should
    // answer (also ignition off, where probes are minutes apart).
    if (r_sleepTest) {  // console diagnosis: runs here, the OBD task owns the SPI bus
      r_sleepTest = false;
      uint32_t us = 0, ms = 0;
      bool slept = s_state != State::NoChip && s_can.sleepNow();
      for (uint32_t t0 = millis(); slept && millis() - t0 < r_sleepHoldS * 1000UL;) {
        sup::beat(s_hb);  // hold the chip asleep (deep sleep after minutes?)
        vTaskDelay(pdMS_TO_TICKS(500));
      }
      bool ok = slept && s_can.wakeTest(us, ms);
      snprintf(s_sleepTest, sizeof s_sleepTest, "%s: %s, %s", ok ? "PASS" : "FAIL",
               slept ? "sleep confirmed (SPI silent)" : "sleep NOT confirmed",
               ok ? "" : "chip still asleep (power cycle or CAN traffic needed)");
      if (ok) {
        size_t n = strlen(s_sleepTest);
        snprintf(s_sleepTest + n, sizeof s_sleepTest - n, "woke %lu ms after a %lu us RST pulse",
                 (unsigned long)ms, (unsigned long)us);
      }
      LOGW(TAG, "sleep test %s", s_sleepTest);
      setState(ok ? State::Detect : State::NoChip);
    }
    static uint32_t nextAwakeCheck = 0;
    if (s_state != State::NoChip && s_state != State::Disabled && due(nextAwakeCheck)) {
      nextAwakeCheck = after(30000);
      // A lone UVSUP is either the start of an unplug (VSUP falling) or a dip while plugged
      // in (cranking). Look again 3 s later: chip gone = unplug (vehicle_power, no warning),
      // chip still powered = a real dip -> report it.
      int k = s_can.keepAwake();
      uint32_t f = k >= 0 ? s_can.lastFaults() : 0;
      if (s_uvsupRecheck) {
        s_uvsupRecheck = false;
        if (k >= 0) f |= Tcan4550::FAULT_UVSUP;  // still powered: it was a dip, report it
      } else if (k == 0 && f == Tcan4550::FAULT_UVSUP) {
        s_uvsupRecheck = true;
        nextAwakeCheck = after(3000);
        f = 0;
      }
      if (k >= 0 && f) {
        // the chip saw a supply / thermal / watchdog / wake fault since the last check
        char names[40];
        Tcan4550::faultNames(f, names, sizeof names);
        LOGW(TAG, "TCAN4550 fault flags: %s", names);
        sup::report("can", "fault", names);
      }
      if (k < 0) {
        chipLost();  // VSUP gone: an unplug, the pending UVSUP was its start
      } else if (k > 0) {
        LOGW(TAG, "TCAN4550 had reset (supply dip?) -> sleep timer off again, re-detect");
        sup::report("can", "chip_reset", "TCAN4550 reset to defaults - re-initialised");
        CNT_INC(obd_reinit);
        setState(State::Detect);  // its CAN configuration is gone too
      }
    }

    switch (s_state) {
      case State::Disabled:
        setState(State::NoChip);
        break;

      case State::NoChip:
        checkSilentWhileDriving();
        // Must sleep: this task runs at priority 6 on core 1. Spinning here (chip absent
        // or unpowered) starved the "app" task and tripped the task watchdog every ~60 s.
        // Wait for the next try (requests wake it); GNSS "silent while driving" is a 2-min
        // check, so looking once a second is plenty.
        if (!due(nextChipTry)) { idleWait(msUntil(nextChipTry, 1000)); break; }
        // Unplugged (on battery): a cheap ID read every 5 s notices the supply coming back
        // within seconds (power_restored duration, battery mode off). The full init with
        // reset pulses (~0.5 s) runs at once when the chip answers, else every 30 s.
        nextChipTry = after(5000);
        if (s_vpow == VPow::Absent && !s_can.answers() && !due(nextChipFull)) break;  // waits above
        nextChipFull = after(30000);
        sup::setNote(s_hb, "chip init");
        if (s_can.begin()) {
          setVehiclePower(true);
          // flags from before (e.g. why it had stopped answering): report them. UVSUP is
          // always latched while VSUP ramps up after a plug-in - not a fault.
          uint32_t f = s_can.lastFaults() & ~Tcan4550::FAULT_UVSUP;
          if (f) {
            char names[40];
            Tcan4550::faultNames(f, names, sizeof names);
            sup::report("can", "fault", names);
          }
          s_lastErr[0] = 0;
          setState(State::Detect);
        } else {
          strlcpy(s_lastErr, "no vehicle supply", sizeof s_lastErr);
          setVehiclePower(false);
        }
        break;

      case State::Detect:
        sup::setNote(s_hb, "detect");
        if (detect(s_bus.certain())) onIgnitionOn();
        else {
          LOGI(TAG, "no ECU answered (ignition off or non-CAN vehicle)");
          setState(State::IgnOff);
          s_can.configure(s_bus.kbps() ? s_bus.kbps() : 500, true, true, false);
          nextProbe = after(keepWait(s_probeWait.get()));
        }
        break;

      case State::IgnOff: {
        sup::setNote(s_hb, "ign off");
        // wake on bus activity (listen-only) or periodic probe
        CanFrame f;
        int seen = 0;
        while (s_can.receive(f)) { seen++; sniffHook(f); }
        // Probing transmits on the bus and can wake parked control units (and drain the
        // 12 V battery), so the interval doubles after every unanswered probe, from
        // obd_off_probe_s up to obd_off_max_s. Listening is passive: bus traffic (doors,
        // key, ignition), GNSS movement or new surroundings (LeaveHint) trigger a probe at once
        // (rate limited, WakePace).
        static uint32_t lastWakeProbe = 0;
        if (seen > 3) s_wake.heard(millis());
        s_waking = s_wake.waking(millis());
        bool wakeOk = millis() - lastWakeProbe >
                      s_wake.retryMs(millis(), s_reply.retryMs(), s_reply.settled(), s_bus.certain());
        bool activity = seen > 3 && wakeOk;
        bool moving = wakeOk && !activity && driving();
        bool leaving = wakeOk && !activity && !moving && seemsToLeave();
        if (r_rescan || activity || moving || leaving || due(nextProbe)) {
          bool timed = !(r_rescan || activity || moving || leaving);
          if (!timed) lastWakeProbe = millis();
          if (r_rescan) s_bus.doubt();
          r_rescan = false;
          // known car: only its own bitrate and id mode. While driving everything, its own first
          // (the tracker may sit in another car since the last stop).
          if (detect(s_bus.certain() && !driving())) onIgnitionOn();
          else {
            s_can.configure(s_bus.kbps() ? s_bus.kbps() : 500, true, true, false);
            if (timed) s_probeWait.unanswered(cfg().obd_off_probe_s, cfg().obd_off_max_s);
            nextProbe = after(keepWait(s_probeWait.get()));
            sup::setNote(s_hb, "ign off");
          }
        }
        // Event-driven listening (1.1.25): sleep until a frame arrives (nINT), a request
        // (wakeTask), the next probe or keep-awake check, or 1 s for the GNSS movement
        // check - instead of reading the RX FIFO over SPI every 50 ms. After a frame, give
        // the burst 50 ms to collect so "activity" (> 3 frames) means what it did before.
        // If waitRx returns at once without a frame (nINT held low, polling fallback, a
        // request) the old 50 ms period applies, so this can never spin.
        {
          uint32_t waitMs = msUntil(nextProbe, 1000);
          uint32_t check = msUntil(nextAwakeCheck, 1000);
          if (check < waitMs) waitMs = check;
          uint32_t t0 = millis();
          bool frame = s_can.waitRx(waitMs ? waitMs : 1);
          if (frame || millis() - t0 < 20) vTaskDelay(pdMS_TO_TICKS(50));
        }
        break;
      }

      case State::Running:
        sup::setNote(s_hb, "poll");
        parseCustom();
        pollTiers();
        updateTrip();
        if (r_dtcRead || due(s_nextDtcMs)) {
          r_dtcRead = false;
          s_nextDtcMs = after(300000UL);
          readDtcs();
        }
        // VIN: retry 60 s, 2, 4 ... 30 min (some ECUs never answer mode 09; don't nag them)
        if (!s_vin[0] && due(s_nextVinMs)) {
          if (!readVin()) {
            s_nextVinMs = after(s_vinBackoffMs);
            s_vinBackoffMs = s_vinBackoffMs >= 1800000UL ? 1800000UL : s_vinBackoffMs * 2;
          } else {
            announceCar();
          }
        }
        runCustom();
        runCar();
        if (r_diag) s_diagUnits ? runUnits() : runDiag();  // on demand: one sealed e2e/diag or e2e/units
        checkBus();
        if (r_rescan) { r_rescan = false; s_bus.doubt(); setState(State::Detect); }
        if (s_timeoutStreak >= 6 || millis() - s_lastOkMs > 15000) {
          LOGI(TAG, "ECU silent -> ignition off");
          onIgnitionOff();
          nextProbe = after(10000);  // quick re-check in case it was a glitch
          keepWait(s_probeWait.reset(cfg().obd_off_probe_s));
        }
        if (s_sniff) { CanFrame f; while (s_can.receive(f)) sniffHook(f); }
        vTaskDelay(pdMS_TO_TICKS(20));
        break;
    }
    // Safety net: never let a state that forgot to sleep starve lower-priority tasks on
    // this core (app task, supervisor) - always give up the CPU at least one tick.
    vTaskDelay(1);
  }
}

void begin() {
  s_mtx = xSemaphoreCreateMutex();
  s_rawQ = xQueueCreate(4, sizeof(RawTx));
}

void start() {
  xTaskCreatePinnedToCore(task, "obd", 8192, nullptr, 6, nullptr, 1);
}

// ------------------------------------------------------------------ reports
void toJson(JsonObject o) {
  Lock l;
  o["ign"] = ignitionOn();
  o["eng"] = engineRunning();
  if (s_vin[0]) o["vin"] = s_vin;
  o["mil"] = s_mil;
  o["dtc_n"] = s_nDtc[0];
  JsonObject v = o["v"].to<JsonObject>();
  size_t tn;
  const PidDef* t = pids::table(tn);
  for (size_t i = 0; i < tn; i++) {
    uint8_t p = t[i].pid;
    if (supported(p) && fresh(p, pids::TIER_MS[t[i].tier] * 3 + 2000)) v[t[i].key] = serialized(String(s_vals[p].v, 2));
  }
  bool measured;
  float lph = fuelNow(5000, &measured);
  if (!measured && lph >= 0) v["fuel_lph_est"] = serialized(String(lph, 2));
  if (ignitionOn()) {
    JsonObject tr = o["trip"].to<JsonObject>();
    tr["km"] = serialized(String(s_trip.km, 2));
    tr["max_kmh"] = (int)s_trip.maxKmh;
    tr["idle_s"] = (int)s_trip.idleS;
    if (s_trip.fuel.known()) {  // absent = this car gives nothing to tell it from
      tr["fuel_l"] = serialized(String(s_trip.fuel.litres(), 2));
      tr["fuel_src"] = s_trip.fuel.source();
    }
    tr["dur_s"] = (millis() - s_trip.startMs) / 1000;
  }
  if (ignitionOn()) car::obdJson(o);
  if (s_nCustom) {
    JsonObject cu = o["custom"].to<JsonObject>();
    for (uint8_t i = 0; i < s_nCustom; i++) if (s_custom[i].last[0]) cu[s_custom[i].key] = s_custom[i].last;
  }
}

void dtcJson(JsonObject o) {
  Lock l;
  static const char* K[3] = {"stored", "pending", "permanent"};
  o["mil"] = s_mil;
  for (int m = 0; m < 3; m++) {
    JsonArray a = o[K[m]].to<JsonArray>();
    for (int i = 0; i < s_nDtc[m]; i++) a.add(s_dtc[m][i]);
  }
}

float ecuVoltage(bool* valid) {
  Lock l;
  bool ok = ignitionOn() && fresh(0x42, 60000);
  if (valid) *valid = ok;
  return ok ? s_vals[0x42].v : 0;
}

uint32_t storedDtcs(char (*codes)[6], int max, int* n) {
  Lock l;
  int k = s_nDtc[0] < max ? s_nDtc[0] : max;
  for (int i = 0; i < k; i++) memcpy(codes[i], s_dtc[0][i], 6);
  if (n) *n = k;
  return s_dtcSeq;
}

uint32_t lastHarsh(bool* accel, float* kmhS, float* kmh) {
  Lock l;
  if (accel) *accel = s_harsh.accel;
  if (kmhS) *kmhS = s_harsh.kmhS;
  if (kmh) *kmh = s_harsh.kmh;
  return s_harsh.seq;
}

bool dtcChanged() {
  bool c = s_dtcChanged;
  s_dtcChanged = false;
  return c;
}

// Plaintext info (ops): bus state only. VIN and supported PIDs identify the vehicle
// and are E2EE-class -> vehicleJson(), sent sealed as an "info" envelope.
void infoJson(JsonObject o) {
  Lock l;
  o["state"] = stateName();
  if (const char* r = replyName(s_replyNow)) o["reply"] = r;
  if (s_kbps) {
    char p[16];
    snprintf(p, sizeof p, "CAN%s/%u", s_ext ? "29" : "11", s_kbps);
    o["proto"] = p;
  }
  JsonArray e = o["ecus"].to<JsonArray>();
  for (int i = 0; i < s_nEcus; i++) { char h[12]; snprintf(h, sizeof h, "%lX", (unsigned long)s_ecus[i]); e.add(h); }
}

void vehicleJson(JsonObject o) {
  Lock l;
  if (s_vin[0]) o["vin"] = s_vin;
  if (const char* r = replyName(s_replyNow)) o["reply"] = r;
  JsonArray a = o["pids"].to<JsonArray>();
  size_t tn;
  const PidDef* t = pids::table(tn);
  for (size_t i = 0; i < tn; i++) if (supported(t[i].pid)) a.add(t[i].key);
  if (!s_cal.empty()) {
    JsonArray c = o["cal"].to<JsonArray>();
    for (auto& id : s_cal) c.add(id);
  }
  car::infoJson(o);  // which maker-specific values work (web portal docs/CAR_PROFILES.md §5)
}

void healthJson(JsonObject o) {
  o["st"] = stateName();
  o["vpow"] = vpowName();
  o["kbps"] = s_kbps;
  o["detect"] = s_detectAttempts;
  o["busoff"] = s_busOffs;
  if (s_state != State::NoChip && s_state != State::Disabled) {
    CanStatus st = s_can.status();
    o["tec"] = st.tec;
    o["rec"] = st.rec;
  }
  if (s_lastErr[0]) o["err"] = s_lastErr;
}

void requestDtcRead() { r_dtcRead = true; wakeTask(); }
void requestDtcClear() { r_dtcClear = true; wakeTask(); }
void requestRescan() { r_rescan = true; wakeTask(); }
void requestSleepTest(uint32_t holdS) {
  s_sleepTest[0] = 0;
  r_sleepHoldS = holdS > 900 ? 900 : holdS;
  r_sleepTest = true;
  wakeTask();
}
const char* sleepTestResult() { return s_sleepTest; }
void setSniff(bool on) { s_sniff = on; if (on) LOGW(TAG, "sniff on: OBD response IDs only while polling, all IDs while ignition off"); }

bool sendRaw(uint32_t id, bool ext, const uint8_t* data, uint8_t len) {
  RawTx r{id, ext, (uint8_t)min<uint8_t>(len, 8), {0}};
  memcpy(r.d, data, r.len);
  if (xQueueSend(s_rawQ, &r, 0) != pdTRUE) return false;
  wakeTask();
  return true;
}

void print(Print& out) {
  bool red = privacy::redactOutput();  // VIN + trip are E2EE-class once paired
  out.printf("OBD state=%s protocol=%s%s/%u ECUs=%u primary=0x%lX VIN=%s\n", stateName(), s_kbps ? "CAN" : "-",
             s_ext ? "29" : "11", s_kbps, s_nEcus, (unsigned long)s_primaryRx,
             red ? privacy::REDACTED : s_vin[0] ? s_vin : "-");
  out.printf("  vehicle supply %s (CAN chip VSUP)\n", vpowName());
  const char* reply = replyName(s_replyNow);
  out.printf("  car answers: %s%s\n", reply ? reply : "not known yet", s_direct ? " (engine unit asked directly)" : "");
  out.printf("  MIL %s  DTC stored %u pending %u permanent %u  timeouts streak %u\n", s_mil ? "ON" : "off", s_nDtc[0],
             s_nDtc[1], s_nDtc[2], s_timeoutStreak);
  if (!red)
    out.printf("  trip %.2f km  max %.0f km/h  idle %.0f s  harsh accel %u brake %u\n", s_trip.km, s_trip.maxKmh,
               s_trip.idleS, s_trip.harshAccel, s_trip.harshBrake);
  if (s_state != State::NoChip && s_state != State::Disabled) {
    CanStatus st = s_can.status();
    out.printf("  CAN TEC %u REC %u LEC %u %s%s%s  bus-offs %lu  detect attempts %lu  last error '%s'\n", st.tec, st.rec,
               st.lec, st.busOff ? "BUS-OFF " : "", st.errPassive ? "ERR-PASSIVE " : "", st.errWarn ? "WARN" : "",
               (unsigned long)s_busOffs, (unsigned long)s_detectAttempts, s_lastErr);
    Tcan4550::RxWaitStats w = Tcan4550::rxWaitStats();
    out.printf("  RX wait: nINT %s, interrupts %lu, woken %lu, timed out %lu, polled %lu\n",
               w.irqOk ? "in use" : "NOT WORKING (polling)", (unsigned long)w.irqs, (unsigned long)w.woken,
               (unsigned long)w.timeouts, (unsigned long)w.polled);
  }
}

void printPids(Print& out) {
  size_t tn;
  const PidDef* t = pids::table(tn);
  out.printf("%-4s %-16s %12s %-6s %s\n", "PID", "key", "value", "unit", "age");
  for (size_t i = 0; i < tn; i++) {
    uint8_t p = t[i].pid;
    if (!supported(p)) continue;
    if (s_vals[p].ms)
      out.printf("%02X   %-16s %12.2f %-6s %lus\n", p, t[i].key, s_vals[p].v, t[i].unit,
                 (unsigned long)((millis() - s_vals[p].ms) / 1000));
    else
      out.printf("%02X   %-16s %12s %-6s\n", p, t[i].key, "-", t[i].unit);
  }
}

}  // namespace obd
