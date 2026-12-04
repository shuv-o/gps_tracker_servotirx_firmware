#pragma once
// Local link protocol core - app <-> tracker over BLE / Wi-Fi (web portal
// docs/E2EE_PROTOCOL.md §14). Tracker side only.
//
// Why: near the vehicle the mobile app talks to the tracker directly for live data with
// no cloud round trip. The link must keep the E2EE guarantees: only members of the
// tracker's key group may read or command, nothing a stranger nearby can use.
//
// What is here (pure C++ + mbedTLS + ArduinoJson; compiled into the firmware and into the
// host test test/local_host, which checks it against the shared vectors):
//
//   FrameReader   reassembles u16be(len) || body frames from a byte stream (BLE chunks or
//                 TCP reads), bounded by MAX_FRAME; any bad length marks the stream bad.
//   Session       the handshake state machine and the sealed frames of one connection:
//                   WaitHello -- H1 hello {ae, nc} --> sign H2 with DS, fresh DE + nd
//                   WaitAuth  -- H3 auth {signer, ep, sig} --> verify with the pinned
//                                GKs (current epoch only) or OS (pinned version)
//                                -> role member / admin, session keys from ECDH(DE, AE)
//                   Ready     -- sealed frames, per-direction key + implicit counter
//                 Every protocol error closes the session (no resync, the stream is
//                 reliable). The device glue (local_link.cpp) owns transports, timeouts,
//                 back-off and what the messages mean (commands, live stream, Wi-Fi).
//   advTag        the rotating BLE advertising tag (§14.4).
//
// Secrets: the ephemeral DE scalar lives only until the keys are derived; session keys
// are wiped when the Session is destroyed or closed.
#include <ArduinoJson.h>
#include <stddef.h>
#include <stdint.h>

#include <functional>
#include <string>

#include "services/e2ee/e2ee_crypto.h"

namespace local {

using e2ee::crypto::Bytes;

constexpr size_t MAX_FRAME = 8192;                         // body bytes
constexpr size_t MAX_SEALED_PLAINTEXT = MAX_FRAME - 1 - 16;  // kind byte + GCM tag
constexpr uint32_t ADV_SLOT_S = 900;

enum class Role : uint8_t { None, Member, Admin };
const char* roleName(Role r);

// What the tracker pinned at pairing (E2EE engine) - the trust anchors of the link.
struct Pins {
  bool paired = false;
  std::string imei, grp;
  uint64_t epoch = 0, osv = 0;
  uint8_t gks[65] = {0}, os[65] = {0};
};

// Supplied by the device (E2EE engine) or the host test.
class Identity {
 public:
  virtual ~Identity() {}
  virtual bool pins(Pins& out) = 0;
  // ECDSA P-256 with the device signing key DS (P1363 r||s).
  virtual bool signDs(const uint8_t* msg, size_t len, uint8_t sig[64]) = 0;
};

class FrameReader {
 public:
  // Appends bytes; false when the stream is broken (length 0 or > MAX_FRAME).
  bool push(const uint8_t* p, size_t n);
  // Next complete frame body, if any.
  bool next(Bytes& body);
  bool bad() const { return _bad; }
  void reset();

 private:
  Bytes _buf;
  bool _bad = false;
};

// u16be(len) || body
bool frame(const uint8_t* body, size_t len, Bytes& out);

class Session {
 public:
  enum class St : uint8_t { WaitHello, WaitAuth, Ready, Closed };
  // Writes one complete frame (u16be length included) to the transport.
  typedef std::function<bool(const uint8_t*, size_t)> Writer;
  // A decrypted message of an established session (UTF-8 JSON object).
  typedef std::function<void(const std::string&)> OnMessage;

  Session(Identity& id, Writer w) : _id(id), _write(std::move(w)) {}
  ~Session();
  Session(const Session&) = delete;
  Session& operator=(const Session&) = delete;

  // Feed received bytes. Returns false once the session is closed (closeReason()).
  bool feed(const uint8_t* p, size_t n, const OnMessage& onMsg);
  // Seal and send a JSON message (Ready only).
  bool send(const char* json, size_t len);
  bool send(const std::string& json) { return send(json.data(), json.size()); }
  void close(const char* reason);
  // Refuse before the handshake: plaintext {"t":"err","e":err}, then closed (reason = err).
  void refuse(const char* err) { fail(err, err); }

  St state() const { return _st; }
  Role role() const { return _role; }
  // "auth", "unpaired", "version", "proto", "frame", "aead", "io", "closed" ...
  const char* closeReason() const { return _reason; }
  // True once after the handshake completed (the glue then sends "ready" + snapshot).
  bool takeJustReady() {
    bool r = _justReady;
    _justReady = false;
    return r;
  }

  // Test hooks (shared vectors): fixed device ephemeral key and nonce.
  void testInject(const e2ee::crypto::KeyPair& de, const uint8_t nd[16]);
  void testKeys(uint8_t a2t[32], uint8_t t2a[32]) const;

 private:
  bool onBody(const Bytes& body, const OnMessage& onMsg);
  bool onHello(JsonObjectConst o);
  bool onAuth(JsonObjectConst o);
  bool sendPlain(const char* json);
  bool fail(const char* errForPeer, const char* reason);
  void wipeKeys();

  Identity& _id;
  Writer _write;
  FrameReader _rd;
  St _st = St::WaitHello;
  Role _role = Role::None;
  const char* _reason = "";
  bool _justReady = false;
  Pins _pins;
  uint8_t _ae[65] = {0}, _nc[16] = {0}, _nd[16] = {0};
  e2ee::crypto::KeyPair _de{};
  bool _haveDe = false, _injected = false;
  uint8_t _kSend[32] = {0}, _kRecv[32] = {0};
  uint64_t _ctrSend = 0, _ctrRecv = 0;
};

// §14.4: advKey = HKDF(gks_pub, imei, tlv("svx-local-adv-v1", grp, epoch)); tag = HMAC(advKey, u64be(slot))[0:8]
bool advKey(const Pins& p, uint8_t key[32]);
void advTag(const uint8_t key[32], uint64_t slot, uint8_t tag[8]);
inline uint64_t advSlot(uint64_t unixS) { return unixS ? unixS / ADV_SLOT_S : 0; }

}  // namespace local
