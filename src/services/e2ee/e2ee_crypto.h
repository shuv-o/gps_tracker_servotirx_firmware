#pragma once
// E2EE crypto primitives on mbedTLS (docs/E2EE_PROTOCOL.md §2, §3).
//
// Pure C++ + mbedTLS: no Arduino, FreeRTOS or NVS here, so the very same file is
// compiled into the firmware (mbedTLS 2.28 from the Arduino-ESP32 core) and into the
// host test (test/e2ee_host, mbedTLS 3.6 from the local ESP-IDF package) that checks
// it against the shared vectors docs/e2ee-test-vectors.json of the web portal.
//
// What is here (and only what the *tracker* role needs):
//   tlv          domain-separated byte strings for everything signed / MAC'd / AAD
//   b64u         base64url without padding (all binary in JSON)
//   hkdf/hmac    HKDF-SHA256 (RFC 5869, over mbedtls_md_hmac: MBEDTLS_HKDF_C is not
//                enabled in the prebuilt Arduino core) and HMAC-SHA256
//   P-256        key generation, ECDH (shared x-coordinate), ECDSA/SHA-256 with
//                IEEE P1363 r||s signatures (mbedtls_ecdsa_sign/verify on r,s directly,
//                so no DER conversion is needed)
//   AES-256-GCM  96-bit nonce, 128-bit tag appended to the ciphertext
//   wrap/unwrap  "give secret X to the holder of public key Y" (§3)
//   rng          CTR_DRBG seeded from the hardware RNG (esp_fill_random) on the device,
//                from the OS on the host
//
// Secrets: callers wipe() buffers that held key material; every function here wipes
// its own temporaries (mbedtls_platform_zeroize). MAC comparison is constant time.
#include <stddef.h>
#include <stdint.h>
#include <string>
#include <vector>

namespace e2ee {
namespace crypto {

using Bytes = std::vector<uint8_t>;

constexpr size_t PUB_LEN = 65;     // SEC1 uncompressed 0x04||X||Y
constexpr size_t SCALAR_LEN = 32;  // private key d, big endian
constexpr size_t SIG_LEN = 64;     // P1363 r||s
constexpr size_t NONCE_LEN = 12;
constexpr size_t TAG_LEN = 16;
constexpr size_t KEY_LEN = 32;

void wipe(void* p, size_t n);
void wipe(Bytes& b);
void wipe(std::string& s);
bool ctEqual(const uint8_t* a, const uint8_t* b, size_t n);   // constant time

// ---------------------------------------------------------------- tlv (§2)
// tlv(label, f1, f2, ...) = u16be(len(label)) || label || sum(u16be(len(fi)) || fi)
// strings are UTF-8, integers u64be. A field longer than 65535 bytes marks it bad().
class Tlv {
 public:
  explicit Tlv(const char* label);
  Tlv& str(const char* s);
  Tlv& str(const std::string& s) { return bytes((const uint8_t*)s.data(), s.size()); }
  Tlv& bytes(const uint8_t* p, size_t n);
  Tlv& bytes(const Bytes& b) { return bytes(b.data(), b.size()); }
  Tlv& u64(uint64_t v);
  const uint8_t* data() const { return _b.data(); }
  size_t size() const { return _b.size(); }
  const Bytes& buf() const { return _b; }
  bool bad() const { return _bad; }

 private:
  Bytes _b;
  bool _bad = false;
};

// ---------------------------------------------------------------- base64url
std::string b64u(const uint8_t* p, size_t n);
inline std::string b64u(const Bytes& b) { return b64u(b.data(), b.size()); }
// Strict decoder: url-safe alphabet only, no padding, no whitespace, canonical
// trailing bits (a non-zero unused bit in the last character is rejected).
bool b64uDecode(const char* s, Bytes& out);
// Decodes and requires exactly n bytes.
bool b64uDecodeFixed(const char* s, uint8_t* out, size_t n);

// ---------------------------------------------------------------- hashes / KDF
void sha256(const uint8_t* p, size_t n, uint8_t out[32]);
void hmacSha256(const uint8_t* key, size_t keyLen, const uint8_t* msg, size_t msgLen, uint8_t out[32]);
// HKDF-SHA256. Empty salt = RFC 5869 default (HashLen zero bytes). L <= 255*32.
bool hkdf(const uint8_t* ikm, size_t ikmLen, const uint8_t* salt, size_t saltLen, const uint8_t* info,
          size_t infoLen, uint8_t* out, size_t L);

// ---------------------------------------------------------------- randomness
// Seeds the DRBG. Called once at start-up (the device enables the true RNG source
// around this call, see e2ee.cpp). Safe to call again (no-op).
bool rngInit();
void randomBytes(uint8_t* out, size_t n);
// mbedTLS f_rng signature (p_rng ignored)
int rngCallback(void* p_rng, unsigned char* out, size_t n);

// ---------------------------------------------------------------- P-256
struct KeyPair {
  uint8_t d[SCALAR_LEN];
  uint8_t pub[PUB_LEN];
  void wipe() { crypto::wipe(d, sizeof d); }
};

bool generateKeyPair(KeyPair& kp);
// Public key from the 32-byte scalar (rejects 0 and >= n).
bool keyPairFromScalar(const uint8_t d[SCALAR_LEN], KeyPair& kp);
// 65-byte uncompressed point that lies on the curve.
bool validPublic(const uint8_t* pub, size_t len);
// Z = x(d * peer), 32 bytes.
bool ecdh(const uint8_t d[SCALAR_LEN], const uint8_t peerPub[PUB_LEN], uint8_t z[32]);
// ECDSA P-256 / SHA-256 over msg, P1363 encoding.
bool sign(const uint8_t d[SCALAR_LEN], const uint8_t* msg, size_t len, uint8_t sig[SIG_LEN]);
bool verify(const uint8_t pub[PUB_LEN], const uint8_t* msg, size_t len, const uint8_t sig[SIG_LEN]);

// ---------------------------------------------------------------- AES-256-GCM
// out = ciphertext || tag (len + 16 bytes)
bool aeadEncrypt(const uint8_t key[KEY_LEN], const uint8_t nonce[NONCE_LEN], const uint8_t* pt, size_t len,
                 const uint8_t* aad, size_t aadLen, Bytes& out);
// in = ciphertext || tag. Fails (out cleared) on any authentication error.
bool aeadDecrypt(const uint8_t key[KEY_LEN], const uint8_t nonce[NONCE_LEN], const uint8_t* in, size_t len,
                 const uint8_t* aad, size_t aadLen, Bytes& out);

// ---------------------------------------------------------------- wrap (§3)
// ctx = tlv("svx-wrap-v1", context...) - used as HKDF info and as GCM AAD.
struct Wrapped {
  uint8_t e[PUB_LEN];
  uint8_t n[NONCE_LEN];
  Bytes c;
};
// ephemeral/nonce are only injected by tests (vectors); production passes nullptr.
bool wrap(const uint8_t recipientPub[PUB_LEN], const uint8_t* secret, size_t len, const Tlv& ctx, Wrapped& out,
          const KeyPair* ephemeral = nullptr, const uint8_t* nonce = nullptr);
bool unwrap(const KeyPair& recipient, const Wrapped& blob, const Tlv& ctx, Bytes& out);
// KEK derivation, exposed for the vector test (expect_kek_hex).
bool wrapKek(const uint8_t z[32], const uint8_t ePub[PUB_LEN], const uint8_t rPub[PUB_LEN], const Tlv& ctx,
             uint8_t kek[32]);

}  // namespace crypto
}  // namespace e2ee
