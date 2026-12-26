#pragma once
// Firmware update over the cellular link (runs on the cellular task).
//
//  - Downloads with HTTP(S) Range requests in 32 KB chunks through the modem
//    (each chunk retried 3x, so a weak link does not restart the whole download)
//  - Streams into the inactive OTA partition while hashing (SHA-256)
//  - Reboots into the new image in PENDING_VERIFY state; the supervisor
//    confirms it after MQTT works, otherwise the bootloader rolls back.
//
// Signed images (web portal docs/E2EE_PROTOCOL.md §8.4, docs/MQTT_PROTOCOL.md "OTA"):
//  - remote (MQTT, plaintext or e2e): signature over (FW_NAME, HW_REVISION, version,
//    sha256, size) must verify with a key in include/fw_signing_keys.h, the version must
//    be strictly newer than FW_VERSION and the vehicle must be stationary. Checked BEFORE
//    the download; size and sha256 are checked again BEFORE Update.end(), so a server
//    that swaps the file never gets a bootable image.
//  - USB console (physical access): may also install unsigned images (optional MD5)
//    and, with `force`, the same or an older version. A signature given there is still
//    verified.
//
// Trigger: MQTT  {"cmd":"ota https://host/fw.bin version=1.1.0 size=N sha256=<hex> sig=<b64u>"}
//          console: ota <url> [md5] [force] [version=..] [size=..] [sha256=..] [sig=..]
#include <Arduino.h>
#include "drivers/at_channel.h"
#include "services/fw_sig.h"

namespace ota {
struct Request {
  char url[200];
  char md5[33];
  bool force;    // console only: allow same / older version
  bool remote;   // came over MQTT: signature, newer version and standstill required
  bool hasSig;   // signed fields below are present
  fwsig::Signed sig;  // version is used for the "already on" check even when unsigned
};
// Pre-download checks (signature, version, standstill). Returns false with reason.
bool check(const Request& req, String& err);
// Blocking. Returns false with reason on failure; on success it reboots.
bool run(AtChannel& at, const Request& req, String& err);
bool inProgress();
// Moving by GNSS or the OBD speed PID (>= 5 km/h); unknown speed counts as stationary.
bool vehicleMoving();
uint8_t progress();   // 0..100

// ---- image brought by a member's phone (E2EE_PROTOCOL §14.9, ota_phone.h); local task only.
// Both return nullptr or the reason code; `at` = next offset wanted.
const char* phoneBegin(const fwsig::Signed& sig, uint32_t& at);
const char* phonePiece(uint32_t offset, const uint8_t* p, size_t n, uint32_t& at);
bool phoneReady();    // complete and checked, waits until the vehicle is parked
bool phoneBusy();     // being received right now, or ready (any task)
bool phoneDue();      // ~1/s: ready, parked -> call phoneInstall()
void phoneInstall();  // restarts the tracker; returns only when the image was refused
}  // namespace ota
