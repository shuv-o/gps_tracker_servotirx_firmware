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
#include "services/ota_phone.h"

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

struct FakeFlash : ota::PhoneImage::Flash {
  std::vector<uint8_t> data;
  uint32_t size = 0;
  int begun = 0, aborted = 0;
  bool room = true, writes = true;
  bool begin(uint32_t n) override { size = n; data.clear(); begun++; return room; }
  bool write(const uint8_t* p, size_t n) override { if (writes) data.insert(data.end(), p, p + n); return writes; }
  void abort() override { aborted++; data.clear(); }
};

static fwsig::Signed signedFor(const std::vector<uint8_t>& img, const char* version) {
  fwsig::Signed s{};
  strncpy(s.version, version, sizeof s.version - 1);
  s.size = (uint32_t)img.size();
  fwsig::Sha256Stream h;
  h.update(img.data(), img.size());
  h.finish(s.sha256);
  return s;
}

static bool is(const char* got, const char* want) { return got && !strcmp(got, want); }

static void testPhoneImage() {
  std::vector<uint8_t> img(10000);
  for (size_t i = 0; i < img.size(); i++) img[i] = (uint8_t)(i * 7);
  const auto sig = signedFor(img, "1.8.2");
  FakeFlash fl;
  ota::PhoneImage p(fl);
  uint32_t at = 99;
  CHECK(is(p.piece(0, img.data(), 10, 0, at), "bad"), "piece before begin");
  CHECK(!p.begin(sig, 0, at) && at == 0 && fl.size == 10000, "begin");
  CHECK(p.receiving(1000) && !p.ready(), "receiving");
  CHECK(!p.piece(0, img.data(), 4096, 1000, at) && at == 4096, "first piece");
  CHECK(is(p.piece(0, img.data(), 4096, 1000, at), "bad"), "same piece twice");
  CHECK(is(p.piece(4096, img.data(), 0, 1000, at), "bad"), "empty piece");
  CHECK(is(p.piece(4096, img.data(), 4097, 1000, at), "bad"), "piece too long");
  CHECK(!p.receiving(1000 + ota::PhoneImage::STALE_MS), "nobody goes on: another way may take over");
  CHECK(!p.begin(sig, 200000, at) && at == 4096 && fl.begun == 1, "the same image goes on");
  CHECK(!p.piece(4096, img.data() + 4096, 4096, 200000, at), "second piece");
  CHECK(is(p.piece(8192, img.data() + 4096, 1809, 200000, at), "bad"), "beyond the signed size");
  CHECK(!p.piece(8192, img.data() + 8192, 1808, 200000, at) && at == 10000 && p.ready(), "complete and checked");
  CHECK(fl.data == img, "flash holds the image");
  CHECK(!p.begin(sig, 300000, at) && at == 10000 && p.ready(), "begin again: still there");
  CHECK(is(p.piece(10000, img.data(), 1, 300000, at), "bad"), "nothing more is taken");

  auto other = img;
  other[5] ^= 1;
  CHECK(!p.begin(signedFor(other, "1.8.3"), 300000, at) && at == 0 && fl.aborted == 1 && !p.ready(), "another image");
  for (uint32_t o = 0; o < 8192; o += 4096) p.piece(o, img.data() + o, 4096, 300000, at);
  CHECK(is(p.piece(8192, img.data() + 8192, 1808, 300000, at), "hash") && !p.ready() && fl.data.empty(), "wrong bytes");
  CHECK(is(p.piece(0, img.data(), 10, 300000, at), "bad"), "and it starts over");

  CHECK(!p.begin(sig, 0, at), "again");
  fl.writes = false;
  CHECK(is(p.piece(0, img.data(), 100, 0, at), "flash") && !p.receiving(0), "write error");
  fl.room = false;
  CHECK(is(p.begin(sig, 0, at), "flash") && !p.receiving(0), "no room");
}

static void testInstallRules() {
  using G = ota::InstallGate;
  G g;
  CHECK(!g.step(0, true, true, true), "driving");
  CHECK(!g.step(1000, false, true, true), "engine on at a red light");
  CHECK(!g.step(2000, false, true, false), "just parked");
  CHECK(!g.step(5000, true, true, false) && !g.step(6000, false, true, false), "being towed starts it again");
  CHECK(!g.step(15000, false, true, false) && g.step(16000, false, true, false), "parked for 10 s");
  G u;
  CHECK(!u.step(0, false, false, false) && !u.step(30000, false, false, false) && u.step(60000, false, false, false),
        "without vehicle data 60 s");
  ota::ServerContact c;
  c.step(1000, false);
  CHECK(!c.known(1000) && !c.gone(1000), "right after the start nobody knows");
  CHECK(c.known(600000) && c.gone(600000), "10 min without a server");
  c.step(700000, true);
  CHECK(c.known(700001) && !c.gone(700001), "connected");
  CHECK(!c.gone(1299999) && c.gone(1300000), "gone again after 10 min");
}

int main(int argc, char** argv) {
  testPhoneImage();
  testInstallRules();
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
