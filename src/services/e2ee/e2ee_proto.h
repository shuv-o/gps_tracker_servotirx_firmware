#pragma once
// E2EE protocol messages, tracker role (docs/E2EE_PROTOCOL.md §4, §6.2, §6.3, §7, §8).
//
// Pure functions over e2ee_crypto + ArduinoJson: they parse, verify and build the
// wire messages but keep no state and touch no NVS / MQTT / RTOS. The stateful
// device service (e2ee.cpp) decides *when* they are used; the host test
// (test/e2ee_host) runs every function here against the shared vectors.
//
// Byte strings that are signed / MAC'd / used as AAD are always built with Tlv,
// never from JSON (§2). Mirrors apps/keys/protocol.py of the web portal:
//   pairingKey / pairRequestMac / pairResponseMsg      <-> pairing_key / pair_request_mac / pair_response_msg
//   bundleMsg / osRotateMsg                             <-> bundle_msg / os_rotate_msg
//   dekContext / keyxMsg / dataAad / sealEnvelope       <-> dek_context / keyx_msg / data_aad / seal_envelope
//   cmdContext / cmdMsg                                 <-> cmd_context / cmd_msg
//
// Wire format (JSON, binary = base64url without padding) as agreed with the portal:
//   PairRequest   {"v":1,"imei","org","os_pub","bundle":<GroupBundle>,"nc","mac"}
//   GroupBundle   {"v":1,"org","grp","epoch","gke_pub","gks_pub","issued_at","sig"}
//   PairResponse  {"v":1,"imei","nd","mac","sig"}
//   KeyAnnounce   {"v":1,"imei","grp","epoch","kid","wrapped":{"e","n","c"},"ts","sig"}
//   Envelope      {"v":1,"kid","s","n","c"}
//   CmdEnvelope   {"v":1,"imei","id","signer":"group"|"org","epoch","wrapped":{e,n,c},"sig"}
//   OsRotate      {"v":1,"org","osv","os_pub","sig"}   (firmware-defined, see MQTT_PROTOCOL.md)
#include <ArduinoJson.h>
#include <string>
#include "services/e2ee/e2ee_crypto.h"

namespace e2ee {
namespace proto {

using crypto::Bytes;
using crypto::KeyPair;
using crypto::Tlv;
using crypto::Wrapped;
using crypto::PUB_LEN;
using crypto::SIG_LEN;

constexpr int VERSION = 1;
constexpr size_t KID_LEN = 8;
constexpr size_t PC_LEN = 16;
constexpr size_t PAIR_NONCE_LEN = 16;
constexpr size_t MAX_ID_LEN = 64;     // org / grp / imei / command id strings
constexpr uint64_t CMD_SKEW_S = 60;   // ts <= now + 60
constexpr uint64_t CMD_MAX_TTL_S = 600;
// Wrapped CmdPlain ciphertext limit: an "alerts set" carries up to 4096 B of config
// (web portal docs/ALERTS.md §2.1) plus id/cmd/ts/exp and the 16-byte tag. The CmdEnvelope
// of the largest "alerts set" is about 6 KB. A ciphertext at this limit would not fit the 8 KB
// MQTT RX buffer (drivers/at_channel.cpp) any more, so the portal limits the whole message.
constexpr size_t MAX_CMD_CIPHERTEXT = 6144;

// Error strings returned by the parse/check functions (nullptr = ok). Short ASCII,
// safe to publish in ops events.
typedef const char* Err;

// ------------------------------------------------------------------ §6.2 group bundle
struct Bundle {
  std::string org, grp;
  uint64_t epoch = 0, issuedAt = 0;
  uint8_t gke[PUB_LEN], gks[PUB_LEN], sig[SIG_LEN];
};
Err parseBundle(JsonVariantConst v, Bundle& b);
Bytes bundleMsg(const Bundle& b);
bool verifyBundle(const Bundle& b, const uint8_t osPub[PUB_LEN]);

// ------------------------------------------------------------------ §6.3 OS rotation
struct OsRotate {
  std::string org;
  uint64_t osv = 0;
  uint8_t osPub[PUB_LEN], sig[SIG_LEN];
};
Err parseOsRotate(JsonVariantConst v, OsRotate& r);
Bytes osRotateMsg(const std::string& org, uint64_t nextVersion, const uint8_t nextPub[PUB_LEN]);
bool verifyOsRotate(const OsRotate& r, const uint8_t currentOsPub[PUB_LEN]);

// ------------------------------------------------------------------ §4 pairing
void pairingKey(const uint8_t* pc, size_t pcLen, const std::string& imei, uint8_t pk[32]);
void pairRequestMac(const uint8_t pk[32], const std::string& imei, const uint8_t dkPub[PUB_LEN],
                    const uint8_t dsPub[PUB_LEN], const std::string& org, const uint8_t osPub[PUB_LEN],
                    const uint8_t bundleSig[SIG_LEN], const uint8_t nc[PAIR_NONCE_LEN], uint8_t out[32]);
Bytes pairResponseMsg(const std::string& imei, const uint8_t nc[PAIR_NONCE_LEN], const uint8_t nd[PAIR_NONCE_LEN],
                      const uint8_t bundleSig[SIG_LEN]);

struct PairRequest {
  std::string imei, org;
  uint8_t osPub[PUB_LEN];
  // Version of osPub (E2EE_PROTOCOL §6.5); optional, default 1. Not covered by the
  // pairing MAC: a lying server can only make later rotations look "not newer" (DoS).
  uint64_t osv = 1;
  Bundle bundle;
  uint8_t nc[PAIR_NONCE_LEN], mac[32];
};
Err parsePairRequest(JsonVariantConst v, PairRequest& r);
// Tracker-side §4 step 2: MAC recomputed with the device's OWN dk/ds pubs (detects a
// server that substituted device keys or os_pub), then the bundle signature under
// os_pub and bundle.org == org. On success pk holds the pairing key (caller wipes).
Err checkPairRequest(const PairRequest& r, const std::string& ownImei, const uint8_t* pc, size_t pcLen,
                     const uint8_t dkPub[PUB_LEN], const uint8_t dsPub[PUB_LEN], uint8_t pk[32]);
// PairResponse JSON. nd == nullptr -> fresh random nonce (ndOut receives it).
bool buildPairResponse(const uint8_t pk[32], const KeyPair& ds, const std::string& imei,
                       const uint8_t nc[PAIR_NONCE_LEN], const uint8_t bundleSig[SIG_LEN], const uint8_t* nd,
                       std::string& json, uint8_t ndOut[PAIR_NONCE_LEN] = nullptr);

// ------------------------------------------------------------------ §7.1 key announcement
Tlv dekContext(const std::string& imei, const std::string& grp, uint64_t epoch, const uint8_t kid[KID_LEN]);
Bytes keyxMsg(const std::string& imei, const std::string& grp, uint64_t epoch, const uint8_t kid[KID_LEN],
              const Wrapped& w, uint64_t ts);
struct KeyAnnouncement {
  std::string grp;
  uint64_t epoch = 0, ts = 0;
  uint8_t kid[KID_LEN];
  Wrapped w;
  uint8_t sig[SIG_LEN];
};
// wrap(GKe.pub, DEK, ("dek", imei, grp, epoch, kid)) + Sign(DS, keyx_msg).
bool makeKeyAnnouncement(const std::string& imei, const std::string& grp, uint64_t epoch,
                         const uint8_t gkePub[PUB_LEN], const uint8_t dek[32], const uint8_t kid[KID_LEN],
                         uint64_t ts, const KeyPair& ds, KeyAnnouncement& out, const KeyPair* eph = nullptr,
                         const uint8_t* nonce = nullptr);
std::string keyxJson(const std::string& imei, const KeyAnnouncement& k);

// ------------------------------------------------------------------ §7.2 data envelope
Bytes dataAad(const std::string& imei, const char* type, const uint8_t kid[KID_LEN], uint64_t seq);
// payload (UTF-8 JSON, any length) -> {"v":1,"kid","s","n","c"}. nonce == nullptr -> random.
bool sealEnvelope(const uint8_t dek[32], const std::string& imei, const char* type, const uint8_t kid[KID_LEN],
                  uint64_t seq, const char* payload, size_t len, std::string& json, const uint8_t* nonce = nullptr);
// Client-side open (the tracker never opens envelopes; used by the host test to
// prove the must_fail cases). Replay tracking is the caller's job.
bool openEnvelope(const uint8_t dek[32], const std::string& imei, const char* type, JsonVariantConst env,
                  Bytes& plaintext);

// ------------------------------------------------------------------ §8 commands
struct CmdEnvelope {
  std::string imei, id, signer;  // signer: "group" | "org"
  uint64_t epoch = 0;            // epoch_or_osv
  Wrapped w;
  uint8_t sig[SIG_LEN];
};
Err parseCmdEnvelope(JsonVariantConst v, CmdEnvelope& c);
Tlv cmdContext(const std::string& imei, const std::string& id);
Bytes cmdMsg(const std::string& imei, const std::string& id, const std::string& signer, uint64_t epochOrOsv,
             const Wrapped& w);
bool verifyCmdEnvelope(const CmdEnvelope& c, const uint8_t signerPub[PUB_LEN]);
bool unwrapCmd(const CmdEnvelope& c, const KeyPair& dk, Bytes& plaintext);

struct CmdPlain {
  std::string id, cmd, args;  // args = compact JSON of the "args" object ("" if absent)
  uint64_t ts = 0, exp = 0;
};
Err parseCmdPlain(const Bytes& plaintext, CmdPlain& p);
// ts <= now + 60 s, now <= exp, exp - ts <= 600 s. now == 0 (clock unknown) fails.
Err checkCmdWindow(const CmdPlain& p, uint64_t now);

// ------------------------------------------------------------------ helpers
// Wrapped blob {"e","n","c"} (c <= maxC bytes).
Err parseWrapped(JsonVariantConst v, Wrapped& w, size_t maxC = 4096);
// Identifier strings: 1..MAX_ID_LEN printable ASCII.
bool validId(const char* s);

}  // namespace proto
}  // namespace e2ee
