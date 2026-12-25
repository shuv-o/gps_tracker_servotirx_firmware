#pragma once
// Fault codes of ALL control units ("diag units" -> sealed e2e/units, since 1.8.0) -
// normative spec: web portal docs/DIAGNOSTICS.md §1b. Same shape as tools/virtual_tracker.py.
//
// Standard OBD-II (diag_engine.h) only knows engine and exhaust faults. Airbag, brakes, body
// and the others keep their codes in their own units, which are read here with UDS (ISO 14229).
//
// Why this is safe for the car:
//   Reads only   The only services that can be sent are 19 02 (ReadDTCInformation) and 22
//                (ReadDataByIdentifier, three standard "who are you" ids). No session change,
//                no security access, no clear, no write: they do not exist in this file.
//   One by one   Every unit is asked by its own diagnostic address, never by broadcast.
//   Standing     The caller's stop() is asked before every request: the car moves, the ignition
//                goes off or the bus has errors -> nothing more is sent.
//   Listens      The caller listened first. An 11-bit address that the car itself uses is not
//                asked; another tester on the bus -> nothing is asked at all.
//
// Addresses   29-bit cars: 18DAxxF1 for every xx (ISO 15765-4 reserves them for diagnosis),
//             answer 18DAF1xx. 11-bit cars: 700-7F7 without the ids x8-xF (answers) - the
//             answer may come from any id in 700-7FF, because makers use different distances
//             (+8 most, +20 Nissan, +6A Volkswagen). A unit is named by the id it ANSWERS on,
//             like in the full diagnosis ("7E8", "18DAF110").
//
// Pure C++ (ArduinoJson + std): bus access is a callback, host test test/diag_host.
#include <stddef.h>
#include <stdint.h>

#include <functional>
#include <string>
#include <vector>

namespace unitscan {

constexpr int MAX_UNITS = 40;
constexpr int MAX_CODES = 24;            // per unit
constexpr int MAX_CODES_ALL = 64;        // the report must fit e2ee::MAX_PLAINTEXT (5600 B)
constexpr size_t MAX_NAME = 24;
constexpr uint32_t WAIT_MS = 70;         // ISO 14229: a unit starts to answer within 50 ms
constexpr uint32_t BUDGET_MS = 60000;    // no new request after this
constexpr uint8_t WANTED = 0x09;         // status bits: failing now (01) | confirmed (08)

// Results of ask() below 0, same values as isotp::Result.
enum : int { R_TIMEOUT = -1, R_NEGATIVE = -2, R_TX_FAIL = -3 };

struct Hooks {
  // One request to `tx`. rx = the only id that may answer; 0 = any id in 700-7FF. *from = who
  // answered, also for a refusal (R_NEGATIVE, *nrc = why). Returns the length or R_*.
  std::function<int(uint32_t tx, uint32_t rx, const uint8_t* q, uint8_t n, uint8_t* resp, size_t cap,
                    uint32_t timeoutMs, uint32_t* from, uint8_t* nrc)>
      ask;
  std::function<const char*()> stop;  // nullptr = go on, else why not ("moving", ...)
  std::function<uint32_t()> nowMs;
};

struct Code {
  char c[9];       // "B1234-13": SAE J2012 code, failure type byte
  uint8_t status;  // ISO 14229 status byte
};

struct Unit {
  uint32_t addr = 0;     // id it answers on
  bool read = false;     // false = it refused (nrc)
  uint8_t nrc = 0;
  bool more = false;     // more codes than reported
  std::string name;      // what it calls itself, "" = it does not say
  std::vector<Code> codes;
};

struct Report {
  uint64_t ts = 0;
  std::string req, proto;
  bool ext = false;
  int asked = 0;      // addresses tried
  bool done = false;  // all of them
  std::vector<Unit> units;
  std::string error;  // why it ended early, "" = it did not
};

// 11-bit ids 700-7FF heard while the tracker was silent.
class Heard {
 public:
  void add(uint32_t id) {
    if (id >= 0x700 && id <= 0x7FF) _bits[(id & 0xFF) >> 3] |= (uint8_t)(1 << (id & 7));
  }
  bool has(uint32_t id) const {
    return id >= 0x700 && id <= 0x7FF && (_bits[(id & 0xFF) >> 3] & (1 << (id & 7)));
  }

 private:
  uint8_t _bits[32] = {0};
};

// 59 02 <mask> {3 bytes code, 1 byte status}... -> codes with a WANTED bit, at most `max`.
// false = not such an answer. *more = some did not fit (or the answer itself was cut).
bool decodeCodes(const uint8_t* r, int n, std::vector<Code>& out, size_t max, bool* more);

// 62 <id> <text> -> the printable text, "" when it is none.
std::string decodeName(const uint8_t* r, int n);

// Asks every address (OBD task). ts / req are the caller's.
void run(bool ext, uint16_t kbps, const Heard& heard, const Hooks& h, Report& r);

std::string toJson(const Report& r);

}  // namespace unitscan
