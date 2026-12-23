#pragma once
// Signed firmware images (web portal docs/E2EE_PROTOCOL.md §8.4, docs/MQTT_PROTOCOL.md "OTA").
//
// Pure C++ + mbedTLS (no Arduino), so the same code runs in the firmware and in the host
// test test/fwsig_host. The OTA service (ota.cpp) uses it like this:
//   1. before downloading: checkVersion() (strictly newer for remote installs) and
//      verifySignature() over tlv("svx-fw-v1", FW_NAME, HW_REVISION, version,
//      sha256, u64(size)) - the tracker fills fw/hw from its own build, so an image
//      signed for another product or board revision never verifies;
//   2. while downloading: Sha256Stream over every byte written to flash;
//   3. before Update.end(): size and digest must equal the signed values, otherwise the
//      new partition is never marked bootable.
#include <stddef.h>
#include <stdint.h>

namespace fwsig {

constexpr size_t PUB_LEN = 65;
constexpr size_t SIG_LEN = 64;
constexpr size_t HASH_LEN = 32;

struct Signed {
  char version[24];       // x.y.z
  uint32_t size;          // image bytes
  uint8_t sha256[HASH_LEN];
  uint8_t sig[SIG_LEN];   // P-256 ECDSA/SHA-256, P1363 r||s
};

// "x.y.z", each part 0..99999. Returns false for anything else.
bool parseVersion(const char* s, uint32_t out[3]);
// <0, 0, >0 like strcmp; *ok=false when either side is not x.y.z.
int compareVersion(const char* a, const char* b, bool* ok);
// 64 hex chars -> 32 bytes (either case). Anything else: false.
bool parseHex32(const char* s, uint8_t out[HASH_LEN]);

// Bytes the release manager signs (tools/fw_sign.py signed_bytes).
// Returns the length written to out (0 when it does not fit).
size_t signedBytes(const char* fw, const char* hw, const Signed& s, uint8_t* out, size_t cap);

// true when the signature verifies with any of the base64url keys (invalid keys skipped).
bool verifySignature(const char* fw, const char* hw, const Signed& s, const char* const* keysB64u, size_t nKeys);

// Car profile (web portal docs/CAR_PROFILES.md §2): same offline keys, own label, so neither
// signature is ever valid as the other.
bool verifyCarProfile(const uint8_t* text, size_t len, const uint8_t sig[SIG_LEN], const char* const* keysB64u,
                      size_t nKeys);

// Incremental SHA-256 (mbedtls_md: same API in mbedTLS 2.28 and 3.x).
class Sha256Stream {
 public:
  Sha256Stream();
  ~Sha256Stream();
  Sha256Stream(const Sha256Stream&) = delete;
  Sha256Stream& operator=(const Sha256Stream&) = delete;
  void reset();
  void update(const uint8_t* p, size_t n);
  void finish(uint8_t out[HASH_LEN]);
  bool ok() const { return _ok; }

 private:
  void* _ctx;  // mbedtls_md_context_t (kept opaque to keep mbedTLS out of the header)
  bool _ok;
};

}  // namespace fwsig
