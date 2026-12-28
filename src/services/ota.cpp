#include "services/ota.h"
#include "core/psram.h"
#include <Update.h>
#include "core/clock.h"
#include "core/counters.h"
#include "core/log.h"
#include "core/msgbus.h"
#include "core/supervisor.h"
#include "drivers/status_led.h"
#include "fw_signing_keys.h"
#include "fw_version.h"
#include "services/gnss.h"
#include "services/mqtt_client.h"
#include "services/obd/obd.h"
#include "services/ota_phone.h"
#include "services/uplink/wifi_net.h"

namespace ota {

static const char* TAG = "OTA";
static const size_t CHUNK = 32 * 1024;
static const size_t READ_BLOCK = 2048;
static volatile bool s_busy = false;
static volatile uint8_t s_pct = 0;

bool inProgress() { return s_busy; }
uint8_t progress() { return s_pct; }

// Only one image at a time goes into the spare partition: s_mx guards who writes it.
static SemaphoreHandle_t mx() {
  static SemaphoreHandle_t m = xSemaphoreCreateMutex();
  return m;
}
struct Guard {
  Guard() { xSemaphoreTake(mx(), portMAX_DELAY); }
  ~Guard() { xSemaphoreGive(mx()); }
};
struct PartitionFlash : PhoneImage::Flash {
  bool begin(uint32_t size) override { return Update.begin(size); }
  bool write(const uint8_t* p, size_t n) override { return Update.write(const_cast<uint8_t*>(p), n) == n; }
  void abort() override { Update.abort(); }
};
static PartitionFlash s_flash;
static PhoneImage s_phone(s_flash);

// Same shape as every other event (bus::event): {"ts","up","ev":"ota","d":{state,pct,...}}.
static void notify(AtChannel& at, const char* state, const char* extra) {
  char buf[320];
  snprintf(buf, sizeof buf, "{\"ts\":%lu,\"up\":%lu,\"ev\":\"ota\",\"d\":{\"state\":\"%s\",\"pct\":%u%s%s}}",
           (unsigned long)clockx::now(), (unsigned long)(millis() / 1000), state, s_pct, extra ? "," : "",
           extra ? extra : "");
  // publish directly: the delivery loop is blocked while we download
  mqtt::publish(at, "event", buf, strlen(buf), 0, false);
}

// One HTTP GET of [from, to] into the modem buffer. Returns HTTP status, fills total size.
static int fetchRange(AtChannel& at, const char* url, size_t from, size_t to, long* bodyLen, long* total) {
  at.cmd(3000, nullptr, "AT+HTTPTERM");
  if (at.cmd(5000, nullptr, "AT+HTTPINIT") != At::OK) return -1;
  at.cmd(3000, nullptr, "AT+HTTPPARA=\"URL\",\"%s\"", url);
  if (!strncmp(url, "https", 5)) {
    at.cmd(3000, nullptr, "AT+CSSLCFG=\"sslversion\",0,4");
    at.cmd(3000, nullptr, "AT+CSSLCFG=\"authmode\",0,0");
    at.cmd(3000, nullptr, "AT+CSSLCFG=\"enableSNI\",0,1");
    at.cmd(3000, nullptr, "AT+HTTPPARA=\"SSLCFG\",0");
  }
  at.cmd(3000, nullptr, "AT+HTTPPARA=\"USERDATA\",\"Range: bytes=%u-%u\"", (unsigned)from, (unsigned)to);
  char urc[64];
  if (at.cmdUrc(90000, "+HTTPACTION:", urc, sizeof urc, nullptr, "AT+HTTPACTION=0") != At::OK) return -2;
  int method = 0, status = 0;
  *bodyLen = 0;
  sscanf(urc, "+HTTPACTION: %d,%d,%ld", &method, &status, bodyLen);
  *total = 0;
  if (status == 206) {
    AtResp h;
    if (at.cmd(5000, &h, "AT+HTTPHEAD") == At::OK) {
      const char* p = strcasestr(h.buf, "Content-Range:");
      if (p) {
        const char* slash = strchr(p, '/');
        if (slash) *total = atol(slash + 1);
      }
    }
  } else if (status == 200) {
    *total = *bodyLen;  // server ignored Range: whole file is in the modem buffer
  }
  return status;
}

// The same over a saved Wi-Fi: the piece is read into memory at once and handed out from there.
static uint8_t* s_piece = nullptr;
static size_t s_pieceLen = 0;
static int fetchWifi(const char* url, size_t from, size_t to, long* bodyLen, long* total) {
  if (!s_piece) s_piece = (uint8_t*)heap_caps_malloc(CHUNK, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!s_piece) return -1;
  const int status = uplink::httpRange(url, from, to, s_piece, CHUNK, &s_pieceLen, total);
  *bodyLen = (long)s_pieceLen;
  return status;
}
static bool readWifi(size_t ofs, uint8_t* dst, size_t want) {
  if (ofs + want > s_pieceLen) return false;
  memcpy(dst, s_piece + ofs, want);
  return true;
}

static const float STILL_KMH = 5.0f;  // same threshold as the immobilizer

// Moving by GNSS (live fix) or by the OBD speed PID. Unknown speed counts as stationary:
// the vehicle may simply have no GNSS antenna / OBD; the reboot only interrupts tracking.
bool vehicleMoving() {
  LocInfo l;
  gnss::snapshot(l);
  if (l.valid && l.src == LocSrc::Gnss && l.ageMs < 10000 && l.speedKmh >= STILL_KMH) return true;
  bool ok = false;
  float kmh = obd::speedKmh(&ok);
  return ok && kmh >= STILL_KMH;
}

bool check(const Request& req, String& err) {
  const size_t nKeys = sizeof(FW_SIGNING_KEYS) / sizeof(FW_SIGNING_KEYS[0]);
  if (req.remote && !req.hasSig) { err = "remote update needs a signed image (version, size, sha256, sig)"; return false; }
  if (req.hasSig) {
    if (!fwsig::verifySignature(FW_NAME, HW_REVISION, req.sig, FW_SIGNING_KEYS, nKeys)) {
      err = "signature invalid (not a " FW_NAME " " HW_REVISION " release)";
      return false;
    }
    if (req.sig.size == 0) { err = "bad size"; return false; }
  }
  const char* v = req.sig.version;
  if (v[0]) {
    bool ok = false;
    int c = fwsig::compareVersion(v, FW_VERSION, &ok);
    if (!ok) { err = "bad version (x.y.z)"; return false; }
    if (c == 0 && !req.force) { err = "already on version " FW_VERSION; return false; }
    if (c < 0 && !req.force) { err = "downgrade refused (running " FW_VERSION ")"; return false; }
    if (c <= 0 && req.remote) { err = "remote update must be newer than " FW_VERSION; return false; }
  } else if (req.remote) {
    err = "version missing";
    return false;
  }
  if (req.remote && vehicleMoving()) { err = "vehicle is moving - retry when parked"; return false; }
  return true;
}

bool run(AtChannel& at, const Request& req, String& err) {
  if (s_busy) { err = "already running"; return false; }
  if (!check(req, err)) {
    char e[160];
    snprintf(e, sizeof e, "\"err\":\"%s\"", err.c_str());
    notify(at, "refused", e);
    LOGW(TAG, "refused: %s", err.c_str());
    return false;
  }
  bool phone;
  {
    Guard g;
    phone = s_phone.ready() || s_phone.receiving(millis());
    if (!phone) {
      s_phone.drop();  // half an image nobody continues
      s_busy = true;
    }
  }
  if (phone) {
    err = "a phone is bringing an update";
    notify(at, "refused", "\"err\":\"a phone is bringing an update\"");
    return false;
  }
  s_pct = 0;
  led::forceOta();
  LOGI(TAG, "start %s (%s)", req.url, req.hasSig ? "signed" : "unsigned, console");
  {
    char e[64];
    snprintf(e, sizeof e, "\"version\":\"%s\",\"signed\":%s", req.sig.version, req.hasSig ? "true" : "false");
    notify(at, "start", e);
  }
  const bool wifi = mqtt::viaWifi();  // one way for the whole file
  static fwsig::Sha256Stream hash;  // static: the mbedTLS context stays off the task stack
  hash.reset();

  static uint8_t* const buf = (uint8_t*)psram::alloc(READ_BLOCK);  // download block, PSRAM
  size_t done = 0;
  long total = -1;
  bool wholeFileMode = false;
  bool ok = true;

  while (ok && (total < 0 || done < (size_t)total)) {
    size_t to = done + CHUNK - 1;
    if (total > 0 && to >= (size_t)total) to = total - 1;
    long bodyLen = 0, t = 0;
    int status = -1;
    for (int attempt = 1; attempt <= 3; attempt++) {
      status = wifi ? fetchWifi(req.url, done, to, &bodyLen, &t) : fetchRange(at, req.url, done, to, &bodyLen, &t);
      if (status == 206 || status == 200) break;
      LOGW(TAG, "range %u-%u attempt %d: status %d", (unsigned)done, (unsigned)to, attempt, status);
      sup::feed();
      delay(2000);
    }
    if (status != 206 && status != 200) { err = "HTTP status " + String(status); ok = false; break; }

    if (total < 0) {  // first chunk: learn the size and open the partition
      total = t;
      wholeFileMode = status == 200;
      if (total <= 0) { err = "unknown file size"; ok = false; break; }
      if (req.hasSig && (size_t)total != req.sig.size) {
        err = "file size " + String(total) + " differs from the signed size " + String(req.sig.size);
        ok = false;
        break;
      }
      if (!Update.begin(total)) { err = "image too large / Update.begin failed"; ok = false; break; }
      if (req.md5[0] && !Update.setMD5(req.md5)) { err = "bad md5 string"; ok = false; break; }
      LOGI(TAG, "image %ld bytes%s", total, wholeFileMode ? " (no Range support, single download)" : "");
    }

    // copy this response out of the modem buffer
    size_t respLen = bodyLen;
    if (respLen == 0) { err = "server returned an empty range"; ok = false; break; }
    size_t ofs = 0;
    while (ofs < respLen) {
      size_t want = min(READ_BLOCK, respLen - ofs);
      size_t got = 0;
      At r = At::ERROR;
      if (wifi && readWifi(ofs, buf, want)) { r = At::OK; got = want; }
      for (int attempt = 0; !wifi && attempt < 3 && r != At::OK; attempt++)
        r = at.cmdReadBlock(10000, "+HTTPREAD:", buf, want, &got, "AT+HTTPREAD=%u,%u", (unsigned)ofs, (unsigned)want);
      if (r != At::OK || got == 0) { err = "HTTPREAD failed at " + String(done + ofs); ok = false; break; }
      if (done + ofs + got > (size_t)total) { err = "server sent more than the file size"; ok = false; break; }
      hash.update(buf, got);
      if (Update.write(buf, got) != got) { err = String("flash write: ") + Update.errorString(); ok = false; break; }
      ofs += got;
      uint8_t pct = (uint8_t)(((done + ofs) * 100ULL) / total);
      if (pct / 10 != s_pct / 10) { s_pct = pct; LOGI(TAG, "%u%%", pct); notify(at, "progress", nullptr); }
      s_pct = pct;
      sup::feed();
    }
    done += ofs;
    if (wholeFileMode) break;
  }
  if (!wifi) at.cmd(3000, nullptr, "AT+HTTPTERM");
  free(s_piece);
  s_piece = nullptr;
  s_pieceLen = 0;

  if (ok && done != (size_t)total) { err = "incomplete " + String(done) + "/" + String(total); ok = false; }
  if (ok && req.hasSig) {
    // the image must be exactly the signed one before it may become bootable
    uint8_t digest[fwsig::HASH_LEN];
    hash.finish(digest);
    if (!hash.ok()) { err = "sha256 failed"; ok = false; }
    else if (memcmp(digest, req.sig.sha256, sizeof digest) != 0) { err = "sha256 mismatch - image differs from the signed one"; ok = false; }
  }
  if (ok && !Update.end(true)) { err = String("verify failed: ") + Update.errorString(); ok = false; }
  if (!ok) {
    Update.abort();
    CNT_INC(ota_fail);
    LOGE(TAG, "failed: %s", err.c_str());
    char e[200];
    snprintf(e, sizeof e, "\"err\":\"%s\"", err.c_str());
    notify(at, "failed", e);
    s_busy = false;
    return false;
  }
  s_pct = 100;
  LOGI(TAG, "image written and verified, rebooting into new firmware");
  {
    char e[64];
    snprintf(e, sizeof e, "\"reboot\":true,\"version\":\"%s\"", req.sig.version);
    notify(at, "installed", e);
  }
  delay(1500);
  sup::reboot("ota installed");
  return true;
}

// ------------------------------------------------------------------ brought by a phone (§14.9)
static InstallGate s_gate;
static ServerContact s_server;
static volatile bool s_phoneBusy = false;

static void phoneEvent(const char* state, const char* version, const char* err) {
  char d[120];
  snprintf(d, sizeof d, "{\"state\":\"%s\",\"version\":\"%s\",\"via\":\"phone\"%s%s%s}", state, version,
           err ? ",\"err\":\"" : "", err ? err : "", err ? "\"" : "");
  bus::event("ota", d);
}

const char* phoneBegin(const fwsig::Signed& sig, uint32_t& at) {
  const size_t nKeys = sizeof(FW_SIGNING_KEYS) / sizeof(FW_SIGNING_KEYS[0]);
  if (!fwsig::verifySignature(FW_NAME, HW_REVISION, sig, FW_SIGNING_KEYS, nKeys)) return "sig";
  bool ok = false;
  const int c = fwsig::compareVersion(sig.version, FW_VERSION, &ok);
  if (!ok) return "bad";
  if (c <= 0) return "old";
  Guard g;
  if (s_busy) return "busy";
  const char* err = s_phone.begin(sig, millis(), at);
  if (!err && !at) {
    s_gate.reset();
    phoneEvent("start", sig.version, nullptr);
  }
  LOGI(TAG, "firmware %s from a phone: %s, at %lu of %lu", sig.version, err ? err : "ok", (unsigned long)at,
       (unsigned long)sig.size);
  return err;
}

const char* phonePiece(uint32_t offset, const uint8_t* p, size_t n, uint32_t& at) {
  Guard g;
  if (s_busy) return "busy";
  const char* err = s_phone.piece(offset, p, n, millis(), at);
  if (err && strcmp(err, "bad")) {
    CNT_INC(ota_fail);
    LOGE(TAG, "firmware from a phone: %s", err);
    phoneEvent("failed", s_phone.version(), err);
  }
  if (!err && s_phone.ready()) LOGI(TAG, "firmware %s complete and checked, waits until parked", s_phone.version());
  return err;
}

bool phoneReady() {
  Guard g;
  return s_phone.ready();
}

bool phoneBusy() { return s_phoneBusy; }

bool phoneDue() {
  const uint32_t now = millis();
  s_server.step(now, mqtt::connected());
  bool ready;
  {
    Guard g;
    ready = s_phone.ready();
    s_phoneBusy = ready || s_phone.receiving(now);
  }
  if (!ready) return false;
  const obd::State st = obd::state();
  // A car that never answers is "ignition off" also at a red light: not known, the longer wait
  const bool ignKnown = (st == obd::State::Running || st == obd::State::IgnOff) && obd::ignitionReadable();
  const bool parked = s_gate.step(now, vehicleMoving(), ignKnown, obd::ignitionOn());
  return parked && s_server.known(now);
}

void phoneInstall() {
  {
    Guard g;
    if (!s_phone.ready()) return;
    if (!Update.end(true)) {
      LOGE(TAG, "firmware from a phone refused: %s", Update.errorString());
      s_phone.drop();
      CNT_INC(ota_fail);
      phoneEvent("failed", s_phone.version(), "image");
      return;
    }
    s_phone.taken();
  }
  if (s_server.gone(millis())) sup::noteOfflineInstall();
  CNT_INC(local_fw);
  LOGI(TAG, "firmware %s from a phone installed, restarting", s_phone.version());
  phoneEvent("installed", s_phone.version(), nullptr);
  delay(1500);  // the app's last message and the event (queue -> flash) get out
  sup::reboot("ota installed");
}

}  // namespace ota
