// E2EE service - see e2ee.h. NVS / bus / clock implementation of e2ee::Platform.
#include "services/e2ee/e2ee.h"

#include <Preferences.h>
#include <bootloader_random.h>
#include <esp_timer.h>
#include "fw_version.h"

#include "core/clock.h"
#include "core/counters.h"
#include "core/log.h"
#include "core/msgbus.h"
#include "core/privacy.h"
#include "core/supervisor.h"
#include "services/alerts/alerts.h"
#include "services/obd/car.h"
#include "services/cellular.h"
#include "services/cmd_class.h"
#include "services/commands.h"
#include "services/e2ee/e2ee_engine.h"
#include "services/immob/immob.h"
#include "services/obd/obd.h"
#include "services/offline_store.h"
#include "services/phone.h"
#include "services/uplink/uplink.h"
#include "services/reporter.h"

namespace e2ee {

static const char* TAG = "E2EE";

class DevicePlatform : public Platform {
 public:
  Preferences nv;
  bool open = false;

  bool load(const char* key, void* buf, size_t len) override {
    if (!open || !nv.isKey(key) || nv.getBytesLength(key) != len) return false;
    return nv.getBytes(key, buf, len) == len;
  }
  bool save(const char* key, const void* buf, size_t len) override {
    return open && nv.putBytes(key, buf, len) == len;
  }
  void eraseAll() override {
    if (open) nv.clear();
  }
  bool remove(const char* key) override { return open && (!nv.isKey(key) || nv.remove(key)); }
  bool publish(const char* suffix, const std::string& payload, uint8_t qos, bool retain, bool persist) override {
    return bus::publish(suffix, payload.c_str(), qos, retain, persist);
  }
  uint64_t now() override { return clockx::now(); }
  uint32_t uptimeS() override { return (uint32_t)(esp_timer_get_time() / 1000000); }  // no wrap
  bool bufferEmpty() override { return offline::count() == 0 && bus::pending() == 0; }
  void count(Ctr c) override {
    switch (c) {
      case Ctr::Sealed: CNT_INC(e2ee_sealed); break;
      case Ctr::Withheld: CNT_INC(e2ee_withheld); break;
      case Ctr::Keyx: CNT_INC(e2ee_keyx); break;
      case Ctr::PairOk: CNT_INC(e2ee_pair_ok); break;
      case Ctr::PairFail: CNT_INC(e2ee_pair_fail); break;
      case Ctr::BundleOk: CNT_INC(e2ee_bundle_ok); break;
      case Ctr::BundleRej: CNT_INC(e2ee_bundle_rej); break;
      case Ctr::CmdOk: CNT_INC(e2ee_cmd_ok); break;
      case Ctr::CmdRej: CNT_INC(e2ee_cmd_rej); break;
    }
  }
  void log(int lvl, const char* msg) override {
    if (lvl <= 1) LOGE(TAG, "%s", msg);
    else if (lvl == 2) LOGW(TAG, "%s", msg);
    else LOGI(TAG, "%s", msg);
  }
  void stateChanged(bool paired) override {
    privacy::setPaired(paired);
    if (paired) logx::purge();  // drop lines logged before pairing (positions, cell ids)
    report::send("info");       // plaintext info (new info.e2ee) + sealed vehicle info
  }
};

static DevicePlatform s_plat;
static Engine s_eng(s_plat);
static bool s_ok = false;
// Keys unreadable although an owner is stored: nothing works, but nobody may use the commands
// that are open on a tracker without an owner either (1.8.6).
static bool s_locked = false;
static bool s_rng = false;

static bool sink(const char* type, const char* payload, size_t len, uint8_t qos, bool retain, bool persist) {
  return s_eng.seal(type, payload, len, qos, retain, persist);
}

bool begin() {
  s_plat.open = s_plat.nv.begin("e2ee", false);
  // True RNG: RF is not up yet, so enable the SAR-ADC entropy source while the DRBG is
  // seeded and a first-boot identity (DK, DS, pairing code) is generated.
  bootloader_random_enable();
  bool rng = crypto::rngInit();
  s_rng = rng;
  s_ok = rng && s_plat.open && s_eng.begin();
  bootloader_random_disable();
  if (!s_ok) LOGE(TAG, "E2EE unavailable (rng %d, nvs %d) - car data stays withheld", rng, s_plat.open);
  s_locked = !s_ok && (!s_plat.open || s_plat.nv.isKey("pin"));
  privacy::setPaired(paired());
  bus::setPrivateSink(sink);  // withholds while unpaired / unavailable
  return s_ok;
}

void tick() {
  static uint32_t last = 0;
  if (!s_ok || millis() - last < 1000) return;
  last = millis();
  const char* id = cell::deviceId();
  if (id[0] && strncmp(id, "esp-", 4)) s_eng.setImei(id);
  s_eng.tick();
}

bool paired() { return s_locked || (s_ok && s_eng.paired()); }

std::string pinnedOrg() { return s_ok ? s_eng.pinnedOrg() : std::string(); }

void infoJson(JsonObject o) {
  if (s_ok) s_eng.infoJson(o);
}

void onPair(const char* json, size_t len) {
  if (!s_ok) return;
  const char* err = s_eng.onPair(json, len);
  if (err) LOGW(TAG, "PairRequest rejected: %s", err);
}

const char* pairLocal(const char* json, size_t len, std::string& resp) {
  if (!s_ok) return "not ready";
  const char* err = s_eng.onPair(json, len, &resp);
  if (err) LOGW(TAG, "PairRequest over local link rejected: %s", err);
  else LOGI(TAG, "paired over the local link");
  return err;
}

bool claimTag(uint8_t tag[8]) {
  uint8_t pk[32];
  std::string imei;
  if (!s_ok || !s_eng.claimKey(pk, imei)) return false;
  local::claimTag(pk, imei, tag);
  crypto::wipe(pk, sizeof pk);
  return true;
}

// Executor of authenticated, class-checked commands - E2EE commands (e2e/cmd) and local
// link sessions (services/local) share it, so both behave exactly alike.
bool execCommand(const std::string& id, const std::string& line, const std::string& args, std::string& out) {
  // Commands with their own executor (class already checked by the caller):
  //   alerts set|get|clear  needs the args object (the config) - not a console line
  //   car set|get|...       needs the args object too (signed car profile)
  //   diag read             needs the command id (echoed as "req" in the e2e/diag report)
  //   immobilize ...        needs the handler's own ok ("immobilizer not fitted" is ok:false)
  auto first = [&](const char* w) {
    size_t n = strlen(w);
    return line.size() >= n && !strncasecmp(line.c_str(), w, n) &&
           (line.size() == n || line[n] == ' ' || line[n] == '\t');
  };
  if (first("alerts")) return alerts::command(line, args, out);
  if (first("car")) return car::command(line, args, out);
  if (first("diag")) return obd::diagCommand(id, line, out);
  if (first("immobilize")) return immob::command(line, out);
  if (first("ussd") || (first("phone") && line.size() > 5)) return phone::command(id, line, args, out);
  if (first("wifi") && line.size() > 5) return uplink::command(line, args, out);
  String o;
  bool ok = cmd::runCaptured(line.c_str(), o);
  out.assign(o.c_str(), o.length());
  return ok;
}

void onCmd(const char* json, size_t len) {
  if (!s_ok) return;
  s_eng.onCmdEnvelope(json, len, execCommand);
}

bool localPins(local::Pins& out) {
  out = local::Pins();
  return s_ok && s_eng.localPins(out);
}

bool signDs(const uint8_t* msg, size_t len, uint8_t sig[64]) { return s_ok && s_eng.signDs(msg, len, sig); }

bool keyUpdate(const char* bundleJson, String& out) {
  std::string o;
  bool ok = s_ok && !s_eng.onKeyUpdate(bundleJson, o);
  out = s_ok ? o.c_str() : "e2ee unavailable";
  if (!ok) LOGW(TAG, "keyupdate rejected: %s", out.c_str());
  return ok;
}

bool osRotate(const char* json, String& out) {
  std::string o;
  bool ok = s_ok && !s_eng.onOsRotate(json, o);
  out = s_ok ? o.c_str() : "e2ee unavailable";
  return ok;
}

// ---- console `e2ee bench`: how long the tracker's crypto takes on this build / CPU clock.
// Throwaway key and data only - the device's own keys are never touched. Runs in its own
// short-lived task (12 KB stack: ECDSA needs more than the console task has spare), at
// priority 1 so it never delays real work; results are wall-clock (preemption included).
struct BenchResult {
  uint32_t shaUs, gcmUs, signUs, verifyUs, ecdhUs, keygenUs;
  bool ok;
};
static BenchResult s_bench;
static SemaphoreHandle_t s_benchDone = nullptr;

static void benchTask(void*) {
  BenchResult r{};
  r.ok = true;
  static uint8_t buf[1024];
  crypto::randomBytes(buf, sizeof buf);
  uint8_t h[32], key[crypto::KEY_LEN], nonce[crypto::NONCE_LEN], sig[crypto::SIG_LEN], z[32];
  crypto::randomBytes(key, sizeof key);
  crypto::randomBytes(nonce, sizeof nonce);
  int64_t t = esp_timer_get_time();
  for (int i = 0; i < 50; i++) crypto::sha256(buf, sizeof buf, h);
  r.shaUs = (uint32_t)((esp_timer_get_time() - t) / 50);
  crypto::Bytes ct;
  t = esp_timer_get_time();
  for (int i = 0; i < 50; i++) r.ok &= crypto::aeadEncrypt(key, nonce, buf, sizeof buf, nullptr, 0, ct);
  r.gcmUs = (uint32_t)((esp_timer_get_time() - t) / 50);
  crypto::KeyPair a, b;
  t = esp_timer_get_time();
  r.ok &= crypto::generateKeyPair(a);
  r.keygenUs = (uint32_t)(esp_timer_get_time() - t);
  r.ok &= crypto::generateKeyPair(b);
  t = esp_timer_get_time();
  for (int i = 0; i < 4; i++) r.ok &= crypto::sign(a.d, buf, 256, sig);
  r.signUs = (uint32_t)((esp_timer_get_time() - t) / 4);
  t = esp_timer_get_time();
  for (int i = 0; i < 4; i++) r.ok &= crypto::verify(a.pub, buf, 256, sig);
  r.verifyUs = (uint32_t)((esp_timer_get_time() - t) / 4);
  t = esp_timer_get_time();
  for (int i = 0; i < 4; i++) r.ok &= crypto::ecdh(a.d, b.pub, z);
  r.ecdhUs = (uint32_t)((esp_timer_get_time() - t) / 4);
  a.wipe();
  b.wipe();
  crypto::wipe(key, sizeof key);
  crypto::wipe(z, sizeof z);
  crypto::wipe(ct);
  s_bench = r;
  xSemaphoreGive(s_benchDone);
  vTaskDelete(nullptr);
}

static void bench(Print& out) {
  if (!s_benchDone) s_benchDone = xSemaphoreCreateBinary();
  if (xTaskCreatePinnedToCore(benchTask, "bench", 12288, nullptr, 1, nullptr, 1) != pdPASS) {
    out.println("bench: no memory for the task");
    return;
  }
  if (xSemaphoreTake(s_benchDone, pdMS_TO_TICKS(20000)) != pdTRUE) {
    out.println("bench: timed out");
    return;
  }
  const BenchResult& r = s_bench;
  out.printf("crypto bench (%s build, cpu %u MHz)%s\n", FW_BUILD, (unsigned)getCpuFrequencyMhz(),
             r.ok ? "" : "  - SOME OPERATIONS FAILED");
  out.printf("  SHA-256 1 KB     %6lu us\n", (unsigned long)r.shaUs);
  out.printf("  AES-GCM 1 KB     %6lu us\n", (unsigned long)r.gcmUs);
  out.printf("  P-256 keygen     %6lu us\n", (unsigned long)r.keygenUs);
  out.printf("  ECDSA sign       %6lu us\n", (unsigned long)r.signUs);
  out.printf("  ECDSA verify     %6lu us\n", (unsigned long)r.verifyUs);
  out.printf("  ECDH             %6lu us\n", (unsigned long)r.ecdhUs);
}

// Remote release (E2EE_PROTOCOL.md §4 step 4b): plaintext "release <org-id>" from the
// server when staff release the tracker from its owner. Forgets the owner (pin, DEKs,
// alert rules + geofences, SMS control numbers / PIN) and keeps the identity, so the
// printed label pairs the next owner. The immobilizer is NOT touched: a server alone must
// never be able to set a car free that its owner immobilized (DIAGNOSTICS.md §2) - the
// next owner switches it off after pairing.
bool release(const char* id, String& out, bool byGroup) {
  if (!s_ok) { out = "error: e2ee unavailable"; return false; }
  std::string err;
  if (!s_eng.release(id, err, byGroup)) {
    out = (std::string("error: ") + err).c_str();  // unpaired | org | grp | args
    return false;
  }
  alerts::eraseAll();  // rules + fences belong to the previous owner
  car::eraseAll();     // the profile tells which car it was
  phone::eraseAll();   // SMS control numbers / PIN too
  uplink::eraseAll();  // saved Wi-Fi names and passwords
  bus::event("e2ee_released", "{}");
  out = "released";
  return true;
}

void console(int argc, char** argv, Print& out) {
  const char* sub = argc > 1 ? argv[1] : "info";
  // The reset must also work when the identity is unreadable: it is the only way out then.
  const bool reset = !strcasecmp(sub, "factory-reset") && argc > 2 && !strcasecmp(argv[2], "confirm");
  if (!s_ok && !(reset && s_rng && s_plat.open)) { out.println("E2EE unavailable (see log)"); return; }
  if (!strcasecmp(sub, "info")) {
    out.print(s_eng.describe().c_str());
  } else if (!strcasecmp(sub, "pairing-code")) {
    std::string code;
    if (s_eng.pairingCode(code)) out.println(code.c_str());
    else out.println("IMEI not known yet - wait for the modem, then retry");
    crypto::wipe(code);
  } else if (reset) {
    immob::factoryReset();  // DIAGNOSTICS.md §2 rule 4: relay released, state erased
    bool ok = s_eng.factoryReset();
    alerts::eraseAll();  // fences / rules / rev belong to the previous owner
    car::eraseAll();     // the profile tells which car it was
    phone::eraseAll();   // SMS control numbers / PIN too
    uplink::eraseAll();  // saved Wi-Fi names and passwords
    out.println(ok ? "E2EE keys, pins and DEKs erased; new identity generated - print a new label "
                     "('e2ee pairing-code')"
                   : "factory reset FAILED (see log)");
    if (ok && !s_ok) sup::reboot("new e2ee identity");  // the engine starts with it
  } else if (!strcasecmp(sub, "bench")) {
    bench(out);
  } else {
    out.println("e2ee info | pairing-code | bench | factory-reset confirm   (USB console only)");
  }
}

}  // namespace e2ee
