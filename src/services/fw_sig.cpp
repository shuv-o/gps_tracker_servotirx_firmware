#include "services/fw_sig.h"
#include <stdlib.h>
#include <string.h>
#include "mbedtls/md.h"
#include "services/e2ee/e2ee_crypto.h"

namespace fwsig {

namespace c = e2ee::crypto;
static const char* LABEL = "svx-fw-v1";

bool parseVersion(const char* s, uint32_t out[3]) {
  if (!s) return false;
  for (int i = 0; i < 3; i++) {
    if (*s < '0' || *s > '9') return false;
    uint32_t v = 0;
    int digits = 0;
    while (*s >= '0' && *s <= '9') {
      if (++digits > 5) return false;
      v = v * 10 + (uint32_t)(*s++ - '0');
    }
    out[i] = v;
    if (i < 2) {
      if (*s != '.') return false;
      s++;
    }
  }
  return *s == 0;
}

int compareVersion(const char* a, const char* b, bool* ok) {
  uint32_t x[3], y[3];
  bool good = parseVersion(a, x) && parseVersion(b, y);
  if (ok) *ok = good;
  if (!good) return 0;
  for (int i = 0; i < 3; i++)
    if (x[i] != y[i]) return x[i] < y[i] ? -1 : 1;
  return 0;
}

static int hexval(char ch) {
  if (ch >= '0' && ch <= '9') return ch - '0';
  if (ch >= 'a' && ch <= 'f') return ch - 'a' + 10;
  if (ch >= 'A' && ch <= 'F') return ch - 'A' + 10;
  return -1;
}

bool parseHex32(const char* s, uint8_t out[HASH_LEN]) {
  if (!s || strlen(s) != HASH_LEN * 2) return false;
  for (size_t i = 0; i < HASH_LEN; i++) {
    int h = hexval(s[2 * i]), l = hexval(s[2 * i + 1]);
    if (h < 0 || l < 0) return false;
    out[i] = (uint8_t)(h << 4 | l);
  }
  return true;
}

size_t signedBytes(const char* fw, const char* hw, const Signed& s, uint8_t* out, size_t cap) {
  c::Tlv t(LABEL);
  t.str(fw).str(hw).str(s.version).bytes(s.sha256, HASH_LEN).u64(s.size);
  if (t.bad() || t.size() > cap) return 0;
  memcpy(out, t.data(), t.size());
  return t.size();
}

bool verifySignature(const char* fw, const char* hw, const Signed& s, const char* const* keys, size_t nKeys) {
  uint8_t msg[256];
  size_t n = signedBytes(fw, hw, s, msg, sizeof msg);
  if (!n) return false;
  for (size_t i = 0; i < nKeys; i++) {
    uint8_t pub[PUB_LEN];
    if (!keys[i] || !c::b64uDecodeFixed(keys[i], pub, PUB_LEN)) continue;
    if (c::verify(pub, msg, n, s.sig)) return true;
  }
  return false;
}

bool verifyCarProfile(const uint8_t* text, size_t len, const uint8_t sig[SIG_LEN], const char* const* keys,
                      size_t nKeys) {
  c::Tlv t("svx-car-v1");
  t.bytes(text, len);
  if (t.bad()) return false;
  for (size_t i = 0; i < nKeys; i++) {
    uint8_t pub[PUB_LEN];
    if (!keys[i] || !c::b64uDecodeFixed(keys[i], pub, PUB_LEN)) continue;
    if (c::verify(pub, t.data(), t.size(), sig)) return true;
  }
  return false;
}

Sha256Stream::Sha256Stream() : _ctx(new mbedtls_md_context_t), _ok(false) {
  mbedtls_md_init((mbedtls_md_context_t*)_ctx);
  _ok = mbedtls_md_setup((mbedtls_md_context_t*)_ctx, mbedtls_md_info_from_type(MBEDTLS_MD_SHA256), 0) == 0;
  reset();
}

Sha256Stream::~Sha256Stream() {
  mbedtls_md_free((mbedtls_md_context_t*)_ctx);
  delete (mbedtls_md_context_t*)_ctx;
}

void Sha256Stream::reset() {
  if (_ok) _ok = mbedtls_md_starts((mbedtls_md_context_t*)_ctx) == 0;
}

void Sha256Stream::update(const uint8_t* p, size_t n) {
  if (_ok && n) _ok = mbedtls_md_update((mbedtls_md_context_t*)_ctx, p, n) == 0;
}

void Sha256Stream::finish(uint8_t out[HASH_LEN]) {
  if (_ok) _ok = mbedtls_md_finish((mbedtls_md_context_t*)_ctx, out) == 0;
  if (!_ok) memset(out, 0, HASH_LEN);
}

}  // namespace fwsig
