// Car profiles - device glue. Rules: car_engine.h, spec: web portal docs/CAR_PROFILES.md.
#include "services/obd/car.h"

#include <LittleFS.h>
#include <ctype.h>

#include <new>

#include "core/log.h"
#include "core/psram.h"
#include "fw_signing_keys.h"
#include "services/e2ee/e2ee_crypto.h"
#include "services/fw_sig.h"
#include "services/offline_store.h"
#include "services/reporter.h"

namespace car {

static const char* TAG = "CAR";
static const char* PATH = "/car.bin";
static const char* PATH_NEW = "/car.new";
static const char MAGIC[4] = {'C', 'A', 'R', 1};  // last byte = layout version

// File: magic, car hash, signature, profile text (to the end). The signature covers the text,
// so a damaged file is noticed; a damaged car hash only makes the profile silent.
class DevicePlatform : public Platform {
 public:
  bool load(Record& r) override {
    if (!offline::ready() || !LittleFS.exists(PATH)) return false;
    File f = LittleFS.open(PATH, "r");
    if (!f) return false;
    size_t head = sizeof MAGIC + CAR_LEN + SIG_LEN, size = f.size();
    char m[sizeof MAGIC];
    bool ok = size > head && size <= head + MAX_BYTES && f.read((uint8_t*)m, sizeof m) == sizeof m &&
              !memcmp(m, MAGIC, sizeof m) && f.read(r.car, CAR_LEN) == CAR_LEN && f.read(r.sig, SIG_LEN) == SIG_LEN;
    if (ok) {
      r.text.resize(size - head);
      ok = f.read((uint8_t*)&r.text[0], r.text.size()) == r.text.size();
    }
    f.close();
    return ok;
  }
  bool save(const Record& r) override {
    if (!offline::ready()) return false;
    File f = LittleFS.open(PATH_NEW, "w");
    if (!f) return false;
    bool ok = f.write((const uint8_t*)MAGIC, sizeof MAGIC) == sizeof MAGIC && f.write(r.car, CAR_LEN) == CAR_LEN &&
              f.write(r.sig, SIG_LEN) == SIG_LEN &&
              f.write((const uint8_t*)r.text.data(), r.text.size()) == r.text.size();
    f.close();
    // rename replaces the old file in one step: a power cut leaves the old or the new one
    ok = ok && LittleFS.rename(PATH_NEW, PATH);
    if (!ok) LittleFS.remove(PATH_NEW);
    return ok;
  }
  void erase() override {
    if (!offline::ready()) return;
    if (LittleFS.exists(PATH)) LittleFS.remove(PATH);
    if (LittleFS.exists(PATH_NEW)) LittleFS.remove(PATH_NEW);
  }
  bool verify(const uint8_t* text, size_t len, const uint8_t sig[SIG_LEN]) override {
    return fwsig::verifyCarProfile(text, len, sig, FW_SIGNING_KEYS, sizeof(FW_SIGNING_KEYS) / sizeof(FW_SIGNING_KEYS[0]));
  }
};

static DevicePlatform s_plat;
// ~5 KB: lives in PSRAM (core/psram.h), constructed once, never destroyed.
static Engine& s_eng = *new (psram::alloc(sizeof(Engine))) Engine(s_plat);

void begin() {
  s_eng.begin();
  LOGI(TAG, "%s", s_eng.summary().c_str());
}

bool command(const std::string& line, const std::string& args, std::string& out) {
  std::string sub;  // second word, lower case
  size_t p = line.find_first_of(" \t");
  if (p != std::string::npos && (p = line.find_first_not_of(" \t", p)) != std::string::npos)
    sub = line.substr(p, line.find_first_of(" \t", p) - p);
  for (auto& c : sub) c = (char)tolower((unsigned char)c);
  bool ok = s_eng.command(sub, args, out);
  LOGI(TAG, "command %s", ok ? "ok" : "refused");
  // the owner sees the new state at once, also while the car is parked (sealed e2e/info)
  if (ok && sub != "get") report::sendVehicleInfo();
  return ok;
}

void console(int, char**, Print& out) {
  out.println(s_eng.summary().c_str());
  out.println("car set|get|test|clear are E2EE commands only (the profile tells which car this is)");
}

void eraseAll() { s_eng.erase(); }
bool active() { return s_eng.active(); }
uint32_t generation() { return s_eng.generation(); }
int answerIds(uint32_t* ids, int max) { return s_eng.answerIds(ids, max); }
void drive() { s_eng.drive(); }
bool mustListen() { return s_eng.mustListen(); }
int requestIds(uint32_t* ids, int max) { return s_eng.requestIds(ids, max); }
void listened(uint32_t gen, const uint32_t* used, int n) { s_eng.listened(gen, used, n); }
void suspend() { s_eng.suspend(); }

void setVin(const char* vin) {
  uint8_t h[32] = {0};
  if (vin && vin[0]) e2ee::crypto::sha256((const uint8_t*)vin, strlen(vin), h);
  s_eng.setCar(h);
}

bool next(bool standing, Request& r, uint32_t& token) { return s_eng.next(millis(), standing, r, token); }
bool result(uint32_t token, const uint8_t* resp, int len, bool refused) {
  return s_eng.result(token, resp, len, refused, millis());
}
void obdJson(JsonObject o) { s_eng.obdJson(o, millis()); }
void infoJson(JsonObject o) { s_eng.infoJson(o); }

}  // namespace car
