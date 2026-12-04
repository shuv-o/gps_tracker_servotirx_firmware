// Host test of src/services/fw_sig.cpp (signed OTA, web portal docs/E2EE_PROTOCOL.md §8.4)
// against the shared vector "firmware" in docs/e2ee-test-vectors.json, plus the
// negative cases the OTA service relies on.
#include <ArduinoJson.h>
#include <stdio.h>
#include <string.h>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include "services/e2ee/e2ee_crypto.h"
#include "services/fw_sig.h"

static int fails = 0, checks = 0;
#define CHECK(c, what)                                   \
  do {                                                   \
    checks++;                                            \
    if (!(c)) { fails++; printf("FAIL: %s\n", what); }   \
  } while (0)

static std::vector<uint8_t> unhex(const std::string& h) {
  std::vector<uint8_t> o;
  for (size_t i = 0; i + 1 < h.size(); i += 2) o.push_back((uint8_t)strtoul(h.substr(i, 2).c_str(), nullptr, 16));
  return o;
}

int main(int argc, char** argv) {
  std::ifstream f(argv[1]);
  std::stringstream ss;
  ss << f.rdbuf();
  JsonDocument V;
  if (deserializeJson(V, ss.str())) { printf("cannot read vectors %s\n", argv[1]); return 2; }
  JsonVariantConst fw = V["firmware"];
  std::string fwName = fw["fw"].as<std::string>(), hw = fw["hw"].as<std::string>();
  std::string pubHex = V["keys"][fw["signer"].as<std::string>()]["public"].as<std::string>();
  auto pub = unhex(pubHex);
  std::string pubB64 = e2ee::crypto::b64u(pub.data(), pub.size());
  const char* keys[] = {"not-a-key", pubB64.c_str()};

  fwsig::Signed s{};
  strncpy(s.version, fw["version"] | "", sizeof s.version - 1);
  s.size = fw["size"].as<uint32_t>();
  CHECK(fwsig::parseHex32(fw["sha256"] | "", s.sha256), "parse sha256 hex");
  CHECK(e2ee::crypto::b64uDecodeFixed(fw["sig"] | "", s.sig, 64), "decode sig");

  uint8_t msg[256];
  size_t n = fwsig::signedBytes(fwName.c_str(), hw.c_str(), s, msg, sizeof msg);
  auto expect = unhex(fw["expect_msg_hex"].as<std::string>());
  CHECK(n == expect.size() && !memcmp(msg, expect.data(), n), "signed bytes match the vector");
  CHECK(fwsig::verifySignature(fwName.c_str(), hw.c_str(), s, keys, 2), "valid signature verifies (bad key skipped)");

  // streaming hash over the image in odd-sized pieces equals the signed digest
  auto image = unhex(fw["image_hex"].as<std::string>());
  fwsig::Sha256Stream h;
  for (size_t ofs = 0; ofs < image.size(); ofs += 77) h.update(image.data() + ofs, std::min<size_t>(77, image.size() - ofs));
  uint8_t d[32];
  h.finish(d);
  CHECK(h.ok() && !memcmp(d, s.sha256, 32) && image.size() == s.size, "streamed sha256 / size match");

  // must fail
  CHECK(!fwsig::verifySignature(fwName.c_str(), "Other-HW", s, keys, 2), "other hardware revision rejected");
  CHECK(!fwsig::verifySignature("other-fw", hw.c_str(), s, keys, 2), "other firmware name rejected");
  fwsig::Signed t = s;
  strcpy(t.version, "9.9.9");
  CHECK(!fwsig::verifySignature(fwName.c_str(), hw.c_str(), t, keys, 2), "changed version rejected");
  t = s; t.size++;
  CHECK(!fwsig::verifySignature(fwName.c_str(), hw.c_str(), t, keys, 2), "changed size rejected");
  t = s; t.sha256[5] ^= 1;
  CHECK(!fwsig::verifySignature(fwName.c_str(), hw.c_str(), t, keys, 2), "changed digest rejected");
  t = s; t.sig[63] ^= 1;
  CHECK(!fwsig::verifySignature(fwName.c_str(), hw.c_str(), t, keys, 2), "changed signature rejected");
  CHECK(!fwsig::verifySignature(fwName.c_str(), hw.c_str(), s, keys, 1), "no matching key rejected");
  CHECK(!fwsig::verifySignature(fwName.c_str(), hw.c_str(), s, keys, 0), "empty key list rejected");

  // versions / hex parsing
  bool ok;
  CHECK(fwsig::compareVersion("1.10.0", "1.9.9", &ok) > 0 && ok, "1.10.0 > 1.9.9");
  CHECK(fwsig::compareVersion("1.0.0", "1.0.0", &ok) == 0 && ok, "equal");
  CHECK(fwsig::compareVersion("0.9.12", "1.0.0", &ok) < 0 && ok, "older");
  const char* bad[] = {"", "1", "1.2", "1.2.3.4", "1.2.x", "v1.2.3", "1..3", "1.2.3 ", "123456.0.0", "-1.0.0"};
  for (const char* b : bad) {
    uint32_t p[3];
    CHECK(!fwsig::parseVersion(b, p), (std::string("bad version rejected: '") + b + "'").c_str());
  }
  uint8_t x[32];
  CHECK(!fwsig::parseHex32("abc", x), "short hex rejected");
  CHECK(!fwsig::parseHex32(std::string(64, 'g').c_str(), x), "non-hex rejected");
  CHECK(fwsig::parseHex32(std::string(64, 'A').c_str(), x) && x[0] == 0xAA, "upper-case hex accepted");

  printf("fwsig: %d checks, %d failed\n", checks, fails);
  return fails ? 1 : 0;
}
