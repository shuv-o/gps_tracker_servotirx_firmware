#pragma once
// Full vehicle diagnosis ("diag read" -> sealed e2e/diag) - normative spec: web portal
// docs/DIAGNOSTICS.md §1. Behaviourally identical to tools/virtual_tracker.py (shape).
//
// Business logic in one place:
//
//   Trigger       E2EE command "diag read" (member class: signer group or org). The command
//                 is answered at once ("diag scheduled" / "no obd" / "busy" / "ignition off");
//                 the bus work runs later on the OBD task (never on the cellular / MQTT task)
//                 and ends with exactly ONE sealed e2e/diag envelope, also when the ignition
//                 goes off before the read could start (report with only `errors`).
//   Gate          one diagnosis at a time and at most one start per 60 s per tracker; both
//                 refusals answer "busy" (Gate below).
//   Sections      run() reads, in this order (cheap + important first, so a slow vehicle
//                 that exhausts the time budget loses the least useful data):
//                   vin        cached by the OBD service, else Mode 09 PID 02 (primary ECU)
//                   dtc        Mode 03 / 07 / 0A on every responding ECU (deduplicated)
//                   readiness  Mode 01 PID 01 on every ECU, combined like a scan tool (a
//                              monitor is supported if any ECU supports it, incomplete if any
//                              supporting ECU says incomplete); spark vs compression monitor
//                              set from PID 01 byte B bit 3 of the primary (engine) ECU, per
//                              SAE J1979. PID 41 (this drive cycle) and PIDs 30/31/4E
//                              (since_clear) and 21/4D (mil_on) on the primary ECU when the
//                              vehicle reports them supported.
//                   freeze     Mode 02 frame 0 per ECU: PID 02 = the DTC that stored the frame
//                              (0000 = no frame -> skipped), supported-PID bitmaps 00/20/..,
//                              then every pid_table PID the frame supports - same keys and
//                              "%.2f" formatting as obd.v.
//                   ecus       Mode 09 PID 00 bitmap, then 0A (ECU name), 04 (CAL IDs),
//                              06 (CVNs) per ECU; multi-frame ISO-TP like the VIN.
//                   mode06     Mode 06 per ECU: supported-MID bitmaps 00/20/..E0, then every
//                              supported MID; raw records (MID, TID, unit-and-scaling id,
//                              value, min, max). `pass` = min <= value <= max, with value /
//                              limits signed when the unit id is >= 0x80 (J1979 signed ids).
//                 Everything that fails or is unsupported adds a short line to `errors`; the
//                 report is still sent.
//   Time budget   no new bus request is started after BUDGET_MS (45 s), so with the slowest
//                 single request the report is out within ~60 s ("timeout: ..." in errors).
//   Size          the plaintext JSON is capped (cap argument; spec maximum 11 KB, the device
//                 passes the smaller limit of its modem - see obd.cpp): `mode06` records are
//                 dropped from the end first, then `freeze` frames, and "truncated":true is
//                 added. The result never exceeds the cap.
//   Privacy       VIN, codes and values are E2EE-class: this module never logs anything; the
//                 glue only logs sizes.
//
// Pure C++ (ArduinoJson + std, no Arduino / RTOS / CAN driver): bus access is a callback,
// so the host test (test/diag_host) replays recorded / synthetic ECU responses.
// Memory is bounded by the MAX_* limits below (a full report is a few KB of heap, freed
// after publishing).
#include <stddef.h>
#include <stdint.h>

#include <functional>
#include <string>
#include <vector>

namespace diag {

constexpr size_t SPEC_MAX_BYTES = 11 * 1024;  // DIAGNOSTICS.md §1 plaintext limit
constexpr int MAX_ECUS = 8;                   // as many as the OBD service detects
constexpr int MAX_DTC = 16;                   // per list (stored / pending / permanent)
constexpr int MAX_FREEZE_PIDS = 64;           // values per freeze frame
constexpr int MAX_MODE06 = 128;               // test results per report
constexpr int MAX_ITEMS = 4;                  // CAL IDs / CVNs per ECU
constexpr int MAX_ERRORS = 16;
constexpr size_t MAX_ERROR_LEN = 48;
constexpr uint32_t BUDGET_MS = 45000;         // no new bus request after this
constexpr uint32_t MIN_INTERVAL_MS = 60000;   // 1 diagnosis per minute

// Bus results (same values as isotp::Result in the firmware).
enum : int { R_TIMEOUT = -1, R_NEGATIVE = -2, R_BUDGET = -100 };

// Physical request to the ECU that answers on rxId (0x7E8 / 0x18DAF110 ...). Returns the
// reassembled response length (> 0, truncated to cap) or a negative R_* / isotp result.
typedef std::function<int(uint32_t rxId, const uint8_t* req, uint8_t len, uint8_t* resp, size_t cap,
                          uint32_t timeoutMs)>
    Request;

// ------------------------------------------------------------------ decoders (pure)
void dtcCode(uint8_t a, uint8_t b, char out[6]);   // 2 bytes -> "P0301"
std::string ecuName(bool ext, uint32_t rxId);      // "7E8" / "18DAF110"

// Readiness monitors: index 0 misfire, 1 fuel, 2 components, 3 + k = PID 01 byte C bit k.
constexpr int MONITORS = 11;
// JSON key of a monitor in the spark (gasoline) or compression (diesel) set; nullptr for a
// bit that is reserved in that set (never reported).
const char* monitorName(bool compression, int idx);
// PID 01 / PID 41 data bytes A B C D -> supported (PID 41: enabled this cycle) and
// incomplete bit sets (bit i = monitor i). Returns compression ignition (byte B bit 3).
bool decodeMonitors(const uint8_t d[4], uint16_t* supported, uint16_t* incomplete);

// Supported-PID bitmap (4 bytes) of the range starting at base -> bits base+1 .. base+32
// set in bitmap[32] (bit order as Mode 01 PID 00).
void decodeSupported(const uint8_t bits[4], uint8_t base, uint8_t bitmap[32]);
bool isSupported(const uint8_t bitmap[32], uint8_t pid);

struct TestResult {
  uint32_t ecu;
  uint8_t mid, tid, unit;
  int32_t value, min, max;
  bool pass;
};
bool unitSigned(uint8_t unitId);  // J1979 unit-and-scaling ids 0x80..0xFE are signed
// Mode 06 response "46 [MID TID UASID VH VL MINH MINL MAXH MAXL]..." (CAN format: one
// 9-byte record per test, MID repeated). Appends up to max - out.size() records whose MID
// equals mid; returns the number appended (-1 = malformed).
int decodeMode06(const uint8_t* r, int n, uint8_t mid, uint32_t ecu, std::vector<TestResult>& out, size_t max);

// Mode 09 responses "49 PID NODI data..." (CAN). Some ECUs omit NODI; both are accepted.
bool decodeVin(const uint8_t* r, int n, char vin[18]);                         // PID 02
std::string decodeEcuName(const uint8_t* r, int n);                             // PID 0A, "" = none
int decodeCalIds(const uint8_t* r, int n, std::vector<std::string>& out, int max);  // PID 04
int decodeCvns(const uint8_t* r, int n, std::vector<std::string>& out, int max);    // PID 06, "0x1A2B3C4D"

// ------------------------------------------------------------------ report
enum class Mon : uint8_t { Unsupported, Complete, Incomplete, Disabled };
const char* monName(Mon m);

struct Readiness {
  bool valid = false;        // PID 01 answered by at least one ECU
  bool compression = false;  // monitor set
  bool mil = false;
  uint16_t supported = 0, incomplete = 0;          // combined over ECUs
  bool cycleValid = false;                         // PID 41 (primary ECU)
  uint16_t cycleEnabled = 0, cycleIncomplete = 0;
  int32_t warmups = -1, kmSinceClear = -1, sSinceClear = -1;  // -1 = not reported
  int32_t kmMilOn = -1, sMilOn = -1;
  Mon state(int idx) const;       // monitors (PID 01)
  Mon cycleState(int idx) const;  // this_cycle (PID 41)
};

struct FreezeFrame {
  uint32_t ecu = 0;
  char dtc[6] = "";
  std::vector<std::pair<const char*, std::string>> v;  // pid_table key -> "%.2f"
};

struct EcuInfo {
  uint32_t addr = 0;
  std::string name;
  std::vector<std::string> calIds, cvns;
};

struct Report {
  uint64_t ts = 0;
  std::string req;    // command id
  std::string proto;  // "CAN11/500"
  bool ext = false;
  char vin[18] = "";
  bool mil = false;
  std::vector<std::string> dtc[3];  // stored, pending, permanent
  Readiness readiness;
  std::vector<FreezeFrame> freeze;
  std::vector<TestResult> mode06;
  std::vector<EcuInfo> ecus;
  std::vector<std::string> errors;
  void error(const std::string& e);  // bounded, deduplicated
};

struct Context {
  bool ext = false;
  uint16_t kbps = 0;
  const uint32_t* ecus = nullptr;  // responding ECUs, primary (engine) first
  int nEcus = 0;
  const char* vin = "";             // cached VIN ("" = read it)
  bool mil = false;                 // last MIL state (fallback when PID 01 fails)
  const uint8_t* supported01 = nullptr;  // Mode 01 supported bitmap[32] (nullptr = unknown)
  Request request;
  std::function<uint32_t()> nowMs;  // monotonic milliseconds
};

// Performs every bus request (OBD task) and fills r (ts / req are the caller's).
void run(const Context& c, Report& r);

// Report -> compact JSON (DIAGNOSTICS.md §1), never longer than cap bytes (truncation order
// mode06, then freeze, "truncated":true). *truncated reports whether anything was dropped.
std::string toJson(const Report& r, size_t cap, bool* truncated = nullptr);

// Error-only report (ignition went off before the read could start, ...).
std::string errorJson(uint64_t ts, const std::string& req, const char* error);

// ------------------------------------------------------------------ gate
// One diagnosis at a time, one start per MIN_INTERVAL_MS. Not thread safe (caller locks).
class Gate {
 public:
  // nullptr = started (caller must finish() later), else "busy".
  const char* tryStart(uint32_t nowMs);
  void finish() { _running = false; }
  bool running() const { return _running; }

 private:
  bool _running = false, _started = false;
  uint32_t _last = 0;
};

}  // namespace diag
