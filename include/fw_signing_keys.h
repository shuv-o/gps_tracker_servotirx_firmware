#pragma once
// Firmware signing public keys FS.pub (web portal docs/E2EE_PROTOCOL.md §8.4).
//
// A remote OTA installs only images whose manifest signature verifies with one of these
// keys. The private key is kept offline by the release manager (tools/fw_sign.py keygen,
// default ~/.servotrix/fw-signing-key.pem) - never in git, the portal or the broker.
// The same keys go into the portal env FW_SIGNING_KEYS (comma separated).
//
// Key rotation: add the new key here, ship that firmware signed with the OLD key, then
// sign later releases with the new key and remove the old one in a following release.
// Base64url (no padding) of the 65-byte SEC1 uncompressed P-256 point. At most 4.
static const char* const FW_SIGNING_KEYS[] = {
    "BGPsfgIgLm-_9hZh-c0J9DrDHlBRpBWvIRBDf_ff09DHwnGbaXflipviyIX3lp1KKtS6E3LDizYzfbg5cOtyYBY",  // 2026-12-04
};
