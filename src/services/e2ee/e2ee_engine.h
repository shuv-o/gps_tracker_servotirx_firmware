#pragma once
// E2EE tracker engine - the stateful tracker role of docs/E2EE_PROTOCOL.md (web portal),
// behaviourally identical to the portal's tools/virtual_tracker.py.
//
// Business logic in one place:
//
//   Identity (§3)     DK (ECDH) + DS (ECDSA) P-256 keypairs and the 16-byte pairing code PC,
//                     created once with the hardware RNG and kept in storage (NVS "e2ee").
//                     Private scalars and PC are read from storage only for the operation
//                     that needs them and wiped right after; RAM holds public keys only.
//                     They never leave the device over MQTT - PC is printed on the USB console
//                     only (factory label "SVX1:<IMEI>:<base32>").
//   Pairing (§4)      Only while unpaired, max 5 PairRequests per hour (the counter survives
//                     reboots). The MAC is recomputed with the device's OWN dk/ds pub and PC
//                     and compared in constant time - a server that substituted device keys
//                     or os_pub fails here. Then the bundle signature under the offered os_pub
//                     and bundle.org == org. Success pins org, os_pub, group, epoch, gke/gks,
//                     answers PairResponse on pair/resp, publishes info, announces a DEK.
//   keyupdate (§6.2)  Plaintext cmd "keyupdate <GroupBundle>": signed by the pinned os_pub,
//                     same org, epoch strictly greater for the same group (rollback
//                     protection); a different group is accepted once at any epoch (still
//                     signed by OS). The previous gks_pub (same group) is kept so commands
//                     signed in the previous epoch still verify. New epoch -> new DEK.
//   OS rotation (§6.3) "osrotate <OsRotate>" signed by the current pinned OS key, higher osv.
//                     Firmware-defined wire format (the portal does not send it yet).
//   DEK (§7.1)        32 random bytes + 8-byte kid, announced on keyx (QoS1, retained, signed
//                     by DS, wrapped to GKe) at boot when paired, every 24 h, after 2^20
//                     envelopes and on every new epoch. Up to 4 DEKs are kept in storage
//                     while the offline buffer may still hold envelopes sealed with them; at
//                     boot those of the current group/epoch are re-announced if the buffer
//                     is not empty (their keyx might have been lost with the RAM queue).
//   Envelopes (§7.2)  E2EE-class payloads are sealed (per-kid sequence, random nonce) and
//                     published on e2e/<type>; the offline buffer stores them sealed. While
//                     unpaired they are withheld - there is no plaintext fallback.
//   Commands (§8)     e2e/cmd CmdEnvelope: signer "group" verified with the pinned gks_pub of
//                     the current (or previous) epoch, "org" with os_pub; unwrapped with DK;
//                     ts <= now+60, now <= exp <= ts+600 (the time check is skipped only while
//                     the clock is unknown); id must not be in the ring of the last 256 ids
//                     (persisted). Then the class check (services/cmd_class.h): admin-class
//                     commands need signer "org". The command's "args" object is passed to
//                     the executor (alerts set). The reply is a cmdresp envelope.
//
// Pure C++ (mbedTLS + ArduinoJson, no Arduino/NVS/MQTT): the device glue (e2ee.cpp)
// implements Platform with NVS, the message bus and the clock; the host test implements
// it in memory and drives every handler. Thread safe (one recursive mutex); callbacks into
// the command executor and Platform::stateChanged run outside the lock.
#include <ArduinoJson.h>
#include <stdint.h>
#include <string.h>

#include <functional>
#include <mutex>
#include <string>

#include "services/e2ee/e2ee_proto.h"
#include "services/local/local_proto.h"

namespace e2ee {

enum class Ctr : uint8_t { Sealed, Withheld, Keyx, PairOk, PairFail, BundleOk, BundleRej, CmdOk, CmdRej };

constexpr uint64_t DEK_MAX_MSGS = 1ULL << 20;
constexpr uint32_t DEK_MAX_AGE_S = 24 * 3600;
constexpr int KEPT_DEKS = 4;
constexpr int SEEN_IDS = 256;
constexpr int SEEN_CHUNK = 32;  // ids per storage record
constexpr int PAIR_MAX_ATTEMPTS = 5;
constexpr uint32_t PAIR_WINDOW_S = 3600;
constexpr size_t MAX_PLAINTEXT = 5600;  // envelope stays below the bus limit (8000 B)
// e2e/diag (web portal docs/DIAGNOSTICS.md §1): the spec allows 11 KB of plaintext, but one
// publish of the A7672 modem is at most 10240 B (AT+CMQTTPAYLOAD); 7168 B seal to ~9.7 KB
// (base64url of plaintext + 16-byte tag + ~80 B JSON), below bus::MAX_PAYLOAD (10000 B).
// The diagnosis report is truncated to this size before it is sealed.
constexpr size_t MAX_DIAG_PLAINTEXT = 7168;
// Plaintext limit of an envelope type.
inline size_t maxPlaintext(const char* type) {
  return type && !strcmp(type, "diag") ? MAX_DIAG_PLAINTEXT : MAX_PLAINTEXT;
}
constexpr size_t MAX_CMD_OUT = 4096;  // "alerts get" returns a config of up to 4096 B

// Storage records (NVS namespace "e2ee"). Layout is device-local (never exchanged).
namespace rec {
struct Identity {   // "id"
  uint8_t ver;
  uint8_t dk[32], ds[32];  // private scalars
  uint8_t pc[16];          // pairing code
};
struct Pin {        // "pin"
  uint8_t ver, hasPrev;
  char imei[20], org[65], grp[65];
  uint8_t os[65], gke[65], gks[65], prevGks[65];
  uint64_t epoch, prevEpoch, osv;
};
struct Epochs {     // "eps" (since 1.8.6): newest epoch ever accepted, per group
  uint8_t ver;
  struct { uint8_t grp[8]; uint64_t epoch; } g[6];  // hash of the group id; [0] = latest used
};
struct Dek {
  uint8_t used;
  uint8_t kid[8], dek[32];
  char grp[65];
  uint64_t epoch, seq, gen;
};
struct Deks {       // "deks"
  uint8_t ver;
  Dek r[KEPT_DEKS];
};
}  // namespace rec

class Platform {
 public:
  virtual ~Platform() {}
  // Persistent storage. load() succeeds only for a record of exactly len bytes.
  virtual bool load(const char* key, void* buf, size_t len) = 0;
  virtual bool save(const char* key, const void* buf, size_t len) = 0;
  virtual void eraseAll() = 0;
  // Delete one record (remote release). false = not supported: the caller overwrites it.
  virtual bool remove(const char* key) { return false; }
  // Outgoing MQTT message <root>/<imei>/<suffix> (queued; offline-buffered if persist).
  virtual bool publish(const char* suffix, const std::string& payload, uint8_t qos, bool retain, bool persist) = 0;
  virtual uint64_t now() = 0;        // UTC seconds, 0 = clock unknown
  virtual uint32_t uptimeS() = 0;
  virtual bool bufferEmpty() = 0;    // RAM + flash queue drained
  virtual void count(Ctr) {}
  virtual void log(int level, const char* msg) {}  // 1 error, 2 warn, 3 info
  // Pairing state or group changed (device: privacy flag, publish info). Never called
  // with the engine lock held.
  virtual void stateChanged(bool paired) {}
};

// Runs an authenticated, class-checked command line; returns ok + output. id = the command
// id (echoed in asynchronous results such as the e2e/diag report's "req"), args = compact
// JSON of the command's "args" object ("" when absent or empty) - used by "alerts set".
typedef std::function<bool(const std::string& id, const std::string& line, const std::string& args,
                           std::string& out)>
    CmdExec;

std::string base32(const uint8_t* p, size_t n);  // RFC 4648 alphabet, no padding

class Engine {
 public:
  explicit Engine(Platform& p) : _p(p) {}
  // Loads identity, pins, replay ring, DEKs; creates the identity at first boot.
  bool begin();
  // Modem IMEI (needed before pairing; stored so the pairing code works offline).
  void setImei(const std::string& imei);

  // Inbound. nullptr = accepted, otherwise a short reason (safe to log).
  // respOut (local link, §14.7): also receives the PairResponse JSON, which is still
  // published as pair/resp too (persisted) so the portal learns of it when online.
  const char* onPair(const char* json, size_t len, std::string* respOut = nullptr);
  const char* onKeyUpdate(const char* bundleJson, std::string& out);
  const char* onOsRotate(const char* json, std::string& out);
  const char* onCmdEnvelope(const char* json, size_t len, const CmdExec& exec);

  // Private sink: seal into e2e/<type> when paired, withhold otherwise.
  bool seal(const char* type, const char* payload, size_t len, uint8_t qos, bool retain, bool persist);
  // Periodic (cellular task): boot / 24 h DEK announcement, drop DEKs once the buffer is empty.
  void tick();

  bool paired();
  // Organization the tracker is paired with ("" when unpaired): settings bound to an owner
  // (services/phone SMS control) are only honoured for the organization that set them.
  std::string pinnedOrg();
  // Local link (E2EE_PROTOCOL §14, services/local): the pinned trust anchors (imei, group,
  // epoch, gks_pub, OS key + version) and a signature with the device key DS.
  bool localPins(local::Pins& out);
  bool signDs(const uint8_t* msg, size_t len, uint8_t sig[64]);
  void infoJson(JsonObject o);  // info.e2ee {"v":1,"dk","ds","paired","grp","ep"}
  bool pairingCode(std::string& out);
  // §14.7: the pairing key PK (from the label code) while UNPAIRED, for the BLE claim tag;
  // false when paired or the IMEI is not known yet. Caller wipes pk.
  bool claimKey(uint8_t pk[32], std::string& imei);
  std::string describe();       // console "e2ee info"
  bool factoryReset();
  // Remote release (E2EE_PROTOCOL.md §4 step 4b, since 1.3.0): forget the owner - pin,
  // DEKs, pairing-attempt count - but KEEP the identity (DK, DS, pairing code), so the
  // same label pairs the next owner. Refused unless `org` is the pinned organization.
  // byGroup (since 1.4.2): `id` is the pinned key group instead, which info.e2ee reports -
  // the server can name it even when the owner's account was deleted.
  // err: "unpaired" | "org" | "grp" | "args".
  bool release(const char* id, std::string& err, bool byGroup = false);

  // test hooks
  void testSetSeq(uint64_t s);
  bool testCurrentDek(uint8_t dek[32], uint8_t kid[8]);
  int testKeptDeks();

 private:
  bool createIdentity();
  void repairIdentity();
  bool loadIdentity(crypto::KeyPair* dk, crypto::KeyPair* ds, uint8_t* pc);
  bool rotate();
  bool announce(const rec::Dek& d);
  bool dekDue();
  void saveDeks();
  bool seen(const uint8_t h[8]);
  void remember(const uint8_t h[8]);
  const std::string& cryptoImei();
  void logf(int lvl, const char* fmt, ...) __attribute__((format(printf, 3, 4)));
  void wipeState();

  Platform& _p;
  std::recursive_mutex _mtx;
  bool _ready = false, _paired = false, _needRotate = false;
  uint8_t _dkPub[65] = {0}, _dsPub[65] = {0};
  std::string _imei, _pinImei;
  rec::Pin _pin{};
  rec::Deks _deks{};
  int _cur = -1;
  uint64_t _gen = 0;
  uint32_t _dekBornS = 0;
  uint8_t _seen[SEEN_IDS][8] = {{0}};
  uint32_t _seenN = 0;
  uint64_t _cmdTs = 0;  // newest ts of an accepted command ("cmd_ts"): the clock when there is none
  void forgetEpochs();
  bool epochOld(const std::string& grp, uint64_t epoch);
  void noteEpoch(const std::string& grp, uint64_t epoch);
  uint32_t _pairCount = 0, _pairWinStart = 0;
};

}  // namespace e2ee
