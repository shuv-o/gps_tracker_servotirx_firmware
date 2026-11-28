// E2EE crypto primitives - see e2ee_crypto.h. Builds against mbedTLS 2.28 (device)
// and 3.6 (host test); only APIs that exist unchanged in both are used.
#include "services/e2ee/e2ee_crypto.h"

#include <string.h>

#include "mbedtls/bignum.h"
#include "mbedtls/ctr_drbg.h"
#include "mbedtls/ecdsa.h"
#include "mbedtls/ecp.h"
#include "mbedtls/gcm.h"
#include "mbedtls/md.h"
#include "mbedtls/platform_util.h"

#if defined(ESP_PLATFORM) || defined(ARDUINO_ARCH_ESP32)
#define E2EE_ON_ESP 1
#include <esp_random.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#else
#include <stdlib.h>  // arc4random_buf (macOS / BSD / glibc >= 2.36)
#endif

namespace e2ee {
namespace crypto {

void wipe(void* p, size_t n) {
  if (p && n) mbedtls_platform_zeroize(p, n);
}
void wipe(Bytes& b) {
  wipe(b.data(), b.size());
  b.clear();
}
void wipe(std::string& s) {
  if (!s.empty()) wipe(&s[0], s.size());
  s.clear();
}

bool ctEqual(const uint8_t* a, const uint8_t* b, size_t n) {
  volatile uint8_t d = 0;
  for (size_t i = 0; i < n; i++) d |= a[i] ^ b[i];
  return d == 0;
}

// ---------------------------------------------------------------- tlv
static void putU16(Bytes& b, size_t v) {
  b.push_back((uint8_t)(v >> 8));
  b.push_back((uint8_t)v);
}

Tlv::Tlv(const char* label) { str(label); }

Tlv& Tlv::bytes(const uint8_t* p, size_t n) {
  if (n > 0xFFFF) { _bad = true; return *this; }
  putU16(_b, n);
  _b.insert(_b.end(), p, p + n);
  return *this;
}

Tlv& Tlv::str(const char* s) { return bytes((const uint8_t*)s, strlen(s)); }

Tlv& Tlv::u64(uint64_t v) {
  uint8_t be[8];
  for (int i = 7; i >= 0; i--) { be[i] = (uint8_t)v; v >>= 8; }
  return bytes(be, 8);
}

// ---------------------------------------------------------------- base64url
static const char B64U[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_";

std::string b64u(const uint8_t* p, size_t n) {
  std::string s;
  s.reserve((n * 4 + 2) / 3);
  size_t i = 0;
  for (; i + 2 < n; i += 3) {
    uint32_t v = (p[i] << 16) | (p[i + 1] << 8) | p[i + 2];
    s += B64U[v >> 18];
    s += B64U[(v >> 12) & 63];
    s += B64U[(v >> 6) & 63];
    s += B64U[v & 63];
  }
  if (n - i == 1) {
    uint32_t v = p[i] << 16;
    s += B64U[v >> 18];
    s += B64U[(v >> 12) & 63];
  } else if (n - i == 2) {
    uint32_t v = (p[i] << 16) | (p[i + 1] << 8);
    s += B64U[v >> 18];
    s += B64U[(v >> 12) & 63];
    s += B64U[(v >> 6) & 63];
  }
  return s;
}

static int b64val(char c) {
  if (c >= 'A' && c <= 'Z') return c - 'A';
  if (c >= 'a' && c <= 'z') return c - 'a' + 26;
  if (c >= '0' && c <= '9') return c - '0' + 52;
  if (c == '-') return 62;
  if (c == '_') return 63;
  return -1;
}

bool b64uDecode(const char* s, Bytes& out) {
  out.clear();
  if (!s) return false;
  size_t n = strlen(s);
  if (n % 4 == 1) return false;
  out.reserve(n * 3 / 4);
  uint32_t acc = 0;
  int bits = 0;
  for (size_t i = 0; i < n; i++) {
    int v = b64val(s[i]);
    if (v < 0) { out.clear(); return false; }
    acc = (acc << 6) | (uint32_t)v;
    bits += 6;
    if (bits >= 8) {
      bits -= 8;
      out.push_back((uint8_t)(acc >> bits));
    }
  }
  // canonical form only: the unused low bits of the last character must be zero
  if (bits && (acc & ((1u << bits) - 1))) { out.clear(); return false; }
  return true;
}

bool b64uDecodeFixed(const char* s, uint8_t* out, size_t n) {
  Bytes b;
  if (!b64uDecode(s, b) || b.size() != n) { wipe(b); return false; }
  memcpy(out, b.data(), n);
  wipe(b);
  return true;
}

// ---------------------------------------------------------------- hashes / KDF
static const mbedtls_md_info_t* sha256Info() { return mbedtls_md_info_from_type(MBEDTLS_MD_SHA256); }

void sha256(const uint8_t* p, size_t n, uint8_t out[32]) { mbedtls_md(sha256Info(), p, n, out); }

void hmacSha256(const uint8_t* key, size_t keyLen, const uint8_t* msg, size_t msgLen, uint8_t out[32]) {
  mbedtls_md_hmac(sha256Info(), key, keyLen, msg, msgLen, out);
}

bool hkdf(const uint8_t* ikm, size_t ikmLen, const uint8_t* salt, size_t saltLen, const uint8_t* info,
          size_t infoLen, uint8_t* out, size_t L) {
  if (L > 255 * 32) return false;
  static const uint8_t ZERO_SALT[32] = {0};
  if (!saltLen) { salt = ZERO_SALT; saltLen = sizeof ZERO_SALT; }
  uint8_t prk[32];
  hmacSha256(salt, saltLen, ikm, ikmLen, prk);  // extract
  // expand: T(i) = HMAC(PRK, T(i-1) || info || i)
  Bytes blk;
  blk.reserve(32 + infoLen + 1);
  uint8_t t[32];
  size_t done = 0;
  for (uint8_t i = 1; done < L; i++) {
    blk.clear();
    if (i > 1) blk.insert(blk.end(), t, t + 32);
    blk.insert(blk.end(), info, info + infoLen);
    blk.push_back(i);
    hmacSha256(prk, sizeof prk, blk.data(), blk.size(), t);
    size_t k = L - done < 32 ? L - done : 32;
    memcpy(out + done, t, k);
    done += k;
  }
  wipe(prk, sizeof prk);
  wipe(t, sizeof t);
  wipe(blk);
  return true;
}

// ---------------------------------------------------------------- randomness
static mbedtls_ctr_drbg_context s_drbg;
static bool s_rngReady = false;
#ifdef E2EE_ON_ESP
static SemaphoreHandle_t s_rngMtx = nullptr;
#endif

static int entropySource(void*, unsigned char* out, size_t n) {
#ifdef E2EE_ON_ESP
  esp_fill_random(out, n);  // hardware RNG (true random while RF or bootloader_random is on)
#else
  arc4random_buf(out, n);
#endif
  return 0;
}

bool rngInit() {
  if (s_rngReady) return true;
#ifdef E2EE_ON_ESP
  if (!s_rngMtx) s_rngMtx = xSemaphoreCreateMutex();
#endif
  mbedtls_ctr_drbg_init(&s_drbg);
  static const char PERS[] = "svx-e2ee-drbg";
  if (mbedtls_ctr_drbg_seed(&s_drbg, entropySource, nullptr, (const unsigned char*)PERS, sizeof PERS - 1)) return false;
  // reseeds from the hardware RNG automatically every MBEDTLS_CTR_DRBG_RESEED_INTERVAL calls
  s_rngReady = true;
  return true;
}

void randomBytes(uint8_t* out, size_t n) {
  if (!s_rngReady) rngInit();
#ifdef E2EE_ON_ESP
  xSemaphoreTake(s_rngMtx, portMAX_DELAY);
#endif
  // ctr_drbg returns at most MBEDTLS_CTR_DRBG_MAX_REQUEST (1024) bytes per call
  while (n) {
    size_t k = n > 256 ? 256 : n;
    if (mbedtls_ctr_drbg_random(&s_drbg, out, k)) entropySource(nullptr, out, k);  // never return zeros
    out += k;
    n -= k;
  }
#ifdef E2EE_ON_ESP
  xSemaphoreGive(s_rngMtx);
#endif
}

int rngCallback(void*, unsigned char* out, size_t n) {
  randomBytes(out, n);
  return 0;
}

// ---------------------------------------------------------------- P-256
namespace {
// RAII holder for the curve objects used by one operation.
struct Ec {
  mbedtls_ecp_group grp;
  mbedtls_ecp_point Q, R;
  mbedtls_mpi d, r, s;
  bool ok;
  Ec() {
    mbedtls_ecp_group_init(&grp);
    mbedtls_ecp_point_init(&Q);
    mbedtls_ecp_point_init(&R);
    mbedtls_mpi_init(&d);
    mbedtls_mpi_init(&r);
    mbedtls_mpi_init(&s);
    ok = mbedtls_ecp_group_load(&grp, MBEDTLS_ECP_DP_SECP256R1) == 0;
  }
  ~Ec() {
    mbedtls_mpi_free(&d);  // mbedtls_mpi_free zeroizes the limbs
    mbedtls_mpi_free(&r);
    mbedtls_mpi_free(&s);
    mbedtls_ecp_point_free(&Q);
    mbedtls_ecp_point_free(&R);
    mbedtls_ecp_group_free(&grp);
  }
  bool loadPub(const uint8_t* pub, size_t len) {
    if (len != PUB_LEN || pub[0] != 0x04) return false;
    return mbedtls_ecp_point_read_binary(&grp, &Q, pub, len) == 0 && mbedtls_ecp_check_pubkey(&grp, &Q) == 0;
  }
  bool loadScalar(const uint8_t* sc) {
    return mbedtls_mpi_read_binary(&d, sc, SCALAR_LEN) == 0 && mbedtls_ecp_check_privkey(&grp, &d) == 0;
  }
  bool writePoint(const mbedtls_ecp_point& P, uint8_t out[PUB_LEN]) {
    size_t olen = 0;
    return mbedtls_ecp_point_write_binary(&grp, &P, MBEDTLS_ECP_PF_UNCOMPRESSED, &olen, out, PUB_LEN) == 0 &&
           olen == PUB_LEN;
  }
};
}  // namespace

bool validPublic(const uint8_t* pub, size_t len) {
  Ec ec;
  return ec.ok && ec.loadPub(pub, len);
}

bool keyPairFromScalar(const uint8_t d[SCALAR_LEN], KeyPair& kp) {
  Ec ec;
  if (!ec.ok || !ec.loadScalar(d)) return false;
  if (mbedtls_ecp_mul(&ec.grp, &ec.R, &ec.d, &ec.grp.G, rngCallback, nullptr)) return false;
  if (!ec.writePoint(ec.R, kp.pub)) return false;
  if (kp.d != d) memcpy(kp.d, d, SCALAR_LEN);
  return true;
}

bool generateKeyPair(KeyPair& kp) {
  Ec ec;
  if (!ec.ok) return false;
  if (mbedtls_ecp_gen_keypair(&ec.grp, &ec.d, &ec.Q, rngCallback, nullptr)) return false;
  if (mbedtls_mpi_write_binary(&ec.d, kp.d, SCALAR_LEN) || !ec.writePoint(ec.Q, kp.pub)) {
    kp.wipe();
    return false;
  }
  return true;
}

bool ecdh(const uint8_t d[SCALAR_LEN], const uint8_t peerPub[PUB_LEN], uint8_t z[32]) {
  Ec ec;
  if (!ec.ok || !ec.loadScalar(d) || !ec.loadPub(peerPub, PUB_LEN)) return false;
  if (mbedtls_ecp_mul(&ec.grp, &ec.R, &ec.d, &ec.Q, rngCallback, nullptr)) return false;
  if (mbedtls_ecp_is_zero(&ec.R)) return false;
  uint8_t pt[PUB_LEN];
  bool ok = ec.writePoint(ec.R, pt);
  if (ok) memcpy(z, pt + 1, 32);  // x coordinate
  wipe(pt, sizeof pt);
  return ok;
}

bool sign(const uint8_t d[SCALAR_LEN], const uint8_t* msg, size_t len, uint8_t sig[SIG_LEN]) {
  Ec ec;
  if (!ec.ok || !ec.loadScalar(d)) return false;
  uint8_t h[32];
  sha256(msg, len, h);
  bool ok = mbedtls_ecdsa_sign(&ec.grp, &ec.r, &ec.s, &ec.d, h, sizeof h, rngCallback, nullptr) == 0 &&
            mbedtls_mpi_write_binary(&ec.r, sig, 32) == 0 && mbedtls_mpi_write_binary(&ec.s, sig + 32, 32) == 0;
  return ok;
}

bool verify(const uint8_t pub[PUB_LEN], const uint8_t* msg, size_t len, const uint8_t sig[SIG_LEN]) {
  Ec ec;
  if (!ec.ok || !ec.loadPub(pub, PUB_LEN)) return false;
  if (mbedtls_mpi_read_binary(&ec.r, sig, 32) || mbedtls_mpi_read_binary(&ec.s, sig + 32, 32)) return false;
  uint8_t h[32];
  sha256(msg, len, h);
  // mbedtls checks 0 < r,s < n
  return mbedtls_ecdsa_verify(&ec.grp, h, sizeof h, &ec.Q, &ec.r, &ec.s) == 0;
}

// ---------------------------------------------------------------- AES-256-GCM
bool aeadEncrypt(const uint8_t key[KEY_LEN], const uint8_t nonce[NONCE_LEN], const uint8_t* pt, size_t len,
                 const uint8_t* aad, size_t aadLen, Bytes& out) {
  out.assign(len + TAG_LEN, 0);
  mbedtls_gcm_context g;
  mbedtls_gcm_init(&g);
  bool ok = mbedtls_gcm_setkey(&g, MBEDTLS_CIPHER_ID_AES, key, 256) == 0 &&
            mbedtls_gcm_crypt_and_tag(&g, MBEDTLS_GCM_ENCRYPT, len, nonce, NONCE_LEN, aad, aadLen, pt, out.data(),
                                      TAG_LEN, out.data() + len) == 0;
  mbedtls_gcm_free(&g);
  if (!ok) out.clear();
  return ok;
}

bool aeadDecrypt(const uint8_t key[KEY_LEN], const uint8_t nonce[NONCE_LEN], const uint8_t* in, size_t len,
                 const uint8_t* aad, size_t aadLen, Bytes& out) {
  out.clear();
  if (len < TAG_LEN) return false;
  size_t n = len - TAG_LEN;
  out.assign(n ? n : 1, 0);
  mbedtls_gcm_context g;
  mbedtls_gcm_init(&g);
  bool ok = mbedtls_gcm_setkey(&g, MBEDTLS_CIPHER_ID_AES, key, 256) == 0 &&
            mbedtls_gcm_auth_decrypt(&g, n, nonce, NONCE_LEN, aad, aadLen, in + n, TAG_LEN, in, out.data()) == 0;
  mbedtls_gcm_free(&g);
  if (!ok) wipe(out);
  else out.resize(n);
  return ok;
}

// ---------------------------------------------------------------- wrap (§3)
bool wrapKek(const uint8_t z[32], const uint8_t ePub[PUB_LEN], const uint8_t rPub[PUB_LEN], const Tlv& ctx,
             uint8_t kek[32]) {
  uint8_t salt[2 * PUB_LEN];  // E.pub || recipientPub
  memcpy(salt, ePub, PUB_LEN);
  memcpy(salt + PUB_LEN, rPub, PUB_LEN);
  return hkdf(z, 32, salt, sizeof salt, ctx.data(), ctx.size(), kek, 32);
}

bool wrap(const uint8_t recipientPub[PUB_LEN], const uint8_t* secret, size_t len, const Tlv& ctx, Wrapped& out,
          const KeyPair* ephemeral, const uint8_t* nonce) {
  if (ctx.bad()) return false;
  KeyPair eph;
  if (ephemeral) eph = *ephemeral;
  else if (!generateKeyPair(eph)) return false;
  uint8_t z[32], kek[32];
  bool ok = ecdh(eph.d, recipientPub, z) && wrapKek(z, eph.pub, recipientPub, ctx, kek);
  if (ok) {
    memcpy(out.e, eph.pub, PUB_LEN);
    if (nonce) memcpy(out.n, nonce, NONCE_LEN);
    else randomBytes(out.n, NONCE_LEN);
    ok = aeadEncrypt(kek, out.n, secret, len, ctx.data(), ctx.size(), out.c);
  }
  eph.wipe();
  wipe(z, sizeof z);
  wipe(kek, sizeof kek);
  return ok;
}

bool unwrap(const KeyPair& recipient, const Wrapped& blob, const Tlv& ctx, Bytes& out) {
  out.clear();
  if (ctx.bad()) return false;
  uint8_t z[32], kek[32];
  bool ok = ecdh(recipient.d, blob.e, z) && wrapKek(z, blob.e, recipient.pub, ctx, kek) &&
            aeadDecrypt(kek, blob.n, blob.c.data(), blob.c.size(), ctx.data(), ctx.size(), out);
  wipe(z, sizeof z);
  wipe(kek, sizeof kek);
  return ok;
}

}  // namespace crypto
}  // namespace e2ee
