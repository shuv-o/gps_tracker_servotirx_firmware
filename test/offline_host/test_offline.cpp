// Host test: offline queue rules (src/services/offline_logic.h) - record epoch field,
// priority classes, delay computation and the "dly" marker injection.
#include <cstdio>
#include <cstring>
#include <string>
#include "services/offline_logic.h"

using namespace offline_logic;
static int fails = 0, checks = 0;
#define CHECK(c)                                                  \
  do {                                                            \
    checks++;                                                     \
    if (!(c)) { fails++; printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); } \
  } while (0)

static std::string inject(const char* p, uint32_t d, size_t cap = 256) {
  char out[512];
  size_t n = withDelay(p, strlen(p), d, out, cap);
  return n ? std::string(out, n) : std::string("<none>");
}

int main() {
  // priority classes: sealed alerts, driving events, DTCs - not positions, not ops events
  CHECK(isPriority("e2e/alert"));
  CHECK(isPriority("e2e/event"));
  CHECK(isPriority("e2e/dtc"));
  CHECK(!isPriority("e2e/loc"));
  CHECK(!isPriority("e2e/obd"));
  CHECK(!isPriority("event"));   // boot/watchdog floods must not push alerts out
  CHECK(!isPriority("health"));
  CHECK(!isPriority(nullptr));

  // epoch field round trip
  char f[16];
  size_t n = epochField(f, sizeof f, 1797250000);
  CHECK(n == strlen("e1797250000\t") && !strcmp(f, "e1797250000\t"));
  {
    char tiny[4];
    CHECK(epochField(tiny, sizeof tiny, 1797250000) == 0);  // overflow -> nothing written
  }
  std::string line = std::string(f) + "{\"v\":1}";
  uint32_t e = 1;
  const char* p = parseEpoch(line.c_str(), &e);
  CHECK(e == 1797250000 && !strcmp(p, "{\"v\":1}"));
  // old record without the field: payload unchanged, epoch 0
  p = parseEpoch("{\"v\":1}", &e);
  CHECK(e == 0 && !strcmp(p, "{\"v\":1}"));
  // malformed fields are payload, not an epoch
  p = parseEpoch("e12x\t{}", &e);
  CHECK(e == 0 && p[0] == 'e');
  p = parseEpoch("e\t{}", &e);
  CHECK(e == 0 && p[0] == 'e');
  p = parseEpoch("e99999999999\t{}", &e);  // > 32 bit
  CHECK(e == 0 && p[0] == 'e');
  p = parseEpoch(nullptr, &e);
  CHECK(p == nullptr && e == 0);

  // delay
  CHECK(delaySeconds(1797250000, 1797250300) == 300);
  CHECK(delaySeconds(0, 1797250300) == -1);           // clock was not set when queued
  CHECK(delaySeconds(1797250000, 0) == -1);           // clock not set now
  CHECK(delaySeconds(1797250300, 1797250000) == -1);  // clock went back
  CHECK(delaySeconds(1000, 1797250000) == -1);        // nonsense old epoch
  CHECK(delaySeconds(MIN_VALID_EPOCH, MIN_VALID_EPOCH + 500u * 86400u) == (int64_t)MAX_DELAY_S);  // capped

  // dly injection
  CHECK(inject("{\"v\":1,\"kid\":\"a\"}", 3600) == "{\"dly\":3600,\"v\":1,\"kid\":\"a\"}");
  CHECK(inject("{}", 5) == "{\"dly\":5}");
  CHECK(inject("{ }", 5) == "{\"dly\":5}");
  CHECK(inject("[1]", 5) == "<none>");     // not an object: send unchanged
  CHECK(inject("{", 5) == "<none>");       // too short
  CHECK(inject("{\"v\":1}", 5, 10) == "<none>");  // buffer too small
  {
    char out[32];
    const char* src = "{\"a\":1}";  // exactly fits: {"dly":7,"a":1} = 15 chars + NUL
    CHECK(withDelay(src, strlen(src), 7, out, 16) == 15 && !strcmp(out, "{\"dly\":7,\"a\":1}"));
    CHECK(withDelay(src, strlen(src), 7, out, 15) == 0);
  }

  printf("offline: %d checks, %d failed\n", checks, fails);
  return fails ? 1 : 0;
}
