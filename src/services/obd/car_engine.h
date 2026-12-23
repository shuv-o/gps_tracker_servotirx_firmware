#pragma once
// Car profiles - maker-specific values (doors, AC, cabin temperature). Normative spec: web
// portal docs/CAR_PROFILES.md; reference implementation tools/car_profile.py there. Both run
// the shared vectors docs/car-profile-vectors.json.
//
// Why data and not code: every make asks its control units differently. A profile is a small
// signed file with the questions and how to decode the answers, chosen by the browser / app
// (which alone knows the VIN), so a new car needs a profile and no new firmware.
//
// Business logic in one place:
//   Read only   parse() knows services 01, 21 and 22 with one identifier and diagnostic
//               addresses, nothing else - also for a correctly signed profile.
//   Signature   checked by the Platform over the exact bytes, before parsing, at every load.
//   Binding     the profile belongs to the first VIN / frame number read after "car set"
//               (only a hash is stored); in another car it is silent ("other_car").
//   Listening   before the first question of a drive the glue listens without sending: a
//               request id that is already used on this car's bus is never sent (block).
//   Bus fault   a bus-off stops all questions for this drive (suspend).
//   Testing     each question is tried while the car stands (3 tries); only those with a
//               possible answer are asked again in this drive.
//   Privacy     profile, id and values are E2EE-class: this module never logs them.
//
// Pure C++ (ArduinoJson + std): the glue (car.cpp) adds flash, keys and the CAN bus, the host
// test (test/car_host) a fake clock. Thread safe: commands run on the cellular task, next() /
// result() on the OBD task. Memory is fixed (one Profile, ~3 KB); "car set" briefly
// allocates a second one and the parse document (input <= MAX_BYTES).
#include <ArduinoJson.h>
#include <stddef.h>
#include <stdint.h>

#include <mutex>
#include <string>

namespace car {

constexpr size_t MAX_BYTES = 2816;  // profile text
constexpr int MAX_REQ = 16, MAX_SIG = 48, MAX_SIG_REQ = 24;
constexpr size_t SIG_LEN = 64, CAR_LEN = 8;
constexpr uint32_t GAP_MS = 200;      // between two questions
constexpr uint32_t RETRY_MS = 2000;   // between two tries of a test
constexpr int TRIES = 3, LOST = 5;    // failures before a question is given up
constexpr size_t MAX_ANSWER = 260;    // 3 echo bytes + bits 0..2047 + margin

struct Signal {
  char key[17];
  uint16_t bit;
  uint8_t bits;
  bool le, sg, flag, hasLo, hasHi;  // flag: 1-bit unscaled -> "0" / "1"
  float mul, div, add, lo, hi;
};

struct Request {
  uint32_t tx, rx;
  bool hasX;
  uint8_t x, y;     // extended addressing: first byte of request / answer frames
  uint8_t q[3], qn;
  uint16_t every;   // seconds
  uint8_t first, n; // signals
};

struct Profile {
  char id[41];
  uint16_t rev;
  uint8_t nReq, nSig;
  Request req[MAX_REQ];
  Signal sig[MAX_SIG];
};

// Complete check of a profile text; nullptr = valid, else "invalid <field>".
const char* parse(const char* text, size_t len, Profile& out);

// Bits of one signal; `data` starts after the echo. false = answer too short.
bool rawValue(const Signal& s, const uint8_t* data, size_t len, int64_t& raw);
// Positive answer to r with a possible value? Writes "0"/"1" or "%.2f".
bool decode(const Request& r, const Signal& s, const uint8_t* resp, int len, char (&out)[24]);

// What is stored: profile text, signature, the car it is bound to (zero = none yet).
struct Record {
  std::string text;
  uint8_t sig[SIG_LEN];
  uint8_t car[CAR_LEN];
};

class Platform {
 public:
  virtual ~Platform() {}
  virtual bool load(Record& r) = 0;
  virtual bool save(const Record& r) = 0;
  virtual void erase() = 0;
  virtual bool verify(const uint8_t* text, size_t len, const uint8_t sig[SIG_LEN]) = 0;
};

class Engine {
 public:
  explicit Engine(Platform& p) : _p(p) {}
  void begin();  // loads the stored profile (dropped when it no longer verifies)

  // "car set|get|test|clear"; sub = lower-case second word, args = compact JSON.
  bool command(const std::string& sub, const std::string& args, std::string& out);
  void erase();
  bool active();

  // --- OBD task
  void drive();                               // ignition on: test everything again
  void setCar(const uint8_t car[CAR_LEN]);    // SHA-256 prefix of the VIN / frame number
  // Changes when the set of addresses changes (the CAN filter must follow).
  uint32_t generation();
  int answerIds(uint32_t* ids, int max);      // 11-bit answer ids, without duplicates
  // True until listened() was called in this drive / since the last reset: next() stays empty.
  bool mustListen();
  int requestIds(uint32_t* ids, int max);     // 11-bit request ids, without duplicates
  // ids that were seen on the bus while the tracker was silent; gen = generation() before.
  void listened(uint32_t gen, const uint32_t* used, int n);
  void suspend();                             // bus fault: no more questions in this drive
  // Question to ask now. `token` goes back into result(): an answer that arrives after a
  // new "car set" is dropped.
  bool next(uint32_t nowMs, bool standing, Request& r, uint32_t& token);
  // len > 0: answer; otherwise none (refused = the unit answered 7F). true = state changed.
  bool result(uint32_t token, const uint8_t* resp, int len, bool refused, uint32_t nowMs);

  // --- reports (absent members when there is nothing to say)
  void obdJson(JsonObject o, uint32_t nowMs);
  void infoJson(JsonObject o);
  std::string summary();  // console: counts only

 private:
  enum class St : uint8_t { Wait, Ok, No };
  struct ReqState { St st; uint8_t fail; bool asked; uint32_t next; };
  struct Val { char v[24]; uint32_t ms; bool set; };
  int idsLocked(bool answers, uint32_t* ids, int max) const;
  void resetLocked();
  bool otherLocked() const;
  const char* stateLocked() const;
  bool saveLocked();
  std::string describeLocked() const;

  Platform& _p;
  std::mutex _m;
  bool _has = false;
  uint32_t _gen = 1, _lastAsk = 0;
  bool _askedAny = false, _listened = false;
  Profile _prof{};
  Record _rec{};
  uint8_t _car[CAR_LEN] = {0};  // the car the tracker is in (zero = unknown)
  ReqState _rs[MAX_REQ]{};
  Val _val[MAX_SIG]{};
};

}  // namespace car
