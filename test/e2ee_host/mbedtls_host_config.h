// Minimal mbedTLS configuration for the E2EE host test.
//
// Enables exactly the modules the firmware's e2ee_crypto.cpp uses, all of which are
// also enabled in the Arduino-ESP32 2.0.17 prebuilt mbedTLS 2.28 (sdkconfig:
// CONFIG_MBEDTLS_ECP_C, _ECDSA_C, _GCM_C, _ECP_DP_SECP256R1_ENABLED, CTR_DRBG, SHA256).
// HKDF is deliberately NOT enabled - the device core does not have MBEDTLS_HKDF_C,
// so the test proves our own HKDF over mbedtls_md_hmac.
#pragma once

#define MBEDTLS_AES_C
#define MBEDTLS_CIPHER_C
#define MBEDTLS_GCM_C
#define MBEDTLS_BIGNUM_C
#define MBEDTLS_ECP_C
#define MBEDTLS_ECP_DP_SECP256R1_ENABLED
#define MBEDTLS_ECP_NIST_OPTIM
#define MBEDTLS_ECDSA_C
#define MBEDTLS_ASN1_PARSE_C
#define MBEDTLS_ASN1_WRITE_C
#define MBEDTLS_MD_C
#define MBEDTLS_SHA256_C
#define MBEDTLS_CTR_DRBG_C
