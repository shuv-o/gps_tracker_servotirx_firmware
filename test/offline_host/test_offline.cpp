// Host test: offline queue rules (src/services/offline_logic.h) - record epoch field,
// priority classes, delay computation and the "dly" marker injection.
#include <algorithm>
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

  // ---- hand-over to a phone (§14.8)
  CHECK(relayable("keyx", 4) && relayable("e2e/loc", 7) && relayable("e2e/alert", 9));
  CHECK(!relayable("e2e/cmd", 7) && !relayable("health", 6) && !relayable("event", 5) && !relayable("e2e/", 4));
  {
    Cursor c;
    CHECK(parseCursor("7.m.12.3400", 7, c) && !c.prio && c.seg == 12 && c.ofs == 3400);
    char t[48];
    writeCursor(t, sizeof t, 7, c);
    CHECK(!strcmp(t, "7.m.12.3400"));
    for (const char* bad : {"", "8.m.12.3400", "7.x.1.2", "7.m.1", "7.m.1.2x", "7.m.1.2.3", "zzz"}) {
      CHECK(!parseCursor(bad, 7, c) && c.prio && c.seg == 0 && c.ofs == 0);  // from the beginning
    }
    CHECK(!parseCursor(nullptr, 7, c));
  }
  {
    const std::string seg =
        "e2e/loc\t0\t0\te1797250000\t{\"v\":1,\"s\":1}\n"
        "health\t0\t0\te1797250001\t{\"up\":5}\n"   // for the server only
        "broken line\n"
        "e2e/loc\t0\t0\t{\"v\":1,\"s\":2}\n"         // old format, clock unknown
        "keyx\t1\t1\te0\t{\"kid\":\"a\"}\n"
        "e2e/loc\t0\t0\te17972";                      // torn by a power cut
    const std::string want =
        "e2e/loc\t1797250000\t{\"v\":1,\"s\":1}\n"
        "e2e/loc\t0\t{\"v\":1,\"s\":2}\n"
        "keyx\t0\t{\"kid\":\"a\"}\n";
    char out[512];
    Batch b{out, sizeof out, 1000};
    CHECK(takeRecords(seg.data(), seg.size(), true, b) == seg.size());
    CHECK(b.records == 3 && !b.full && std::string(out, b.len) == want);
    CHECK(1000 - b.room == jsonCost(want.data(), want.size()));
    // not the end of the segment: the unfinished line waits for the next read
    Batch c{out, sizeof out, 1000};
    CHECK(takeRecords(seg.data(), seg.size(), false, c) == seg.rfind("e2e/loc"));
    // no room: stops before the record, which is first next time
    Batch d{out, sizeof out, 60};
    size_t used = takeRecords(seg.data(), seg.size(), true, d);
    CHECK(d.records == 1 && d.full && seg.compare(used, 9, "e2e/loc\t0") == 0);
    Batch e{out, sizeof out, 1000};
    CHECK(takeRecords(seg.data() + used, seg.size() - used, true, e) == seg.size() - used && e.records == 2);
    // every split of the text gives the same records
    for (size_t cap = 60; cap < seg.size(); cap++) {
      Batch f{out, sizeof out, 1000};
      size_t at = 0;
      while (at < seg.size()) {
        size_t n = std::min(cap, seg.size() - at);
        at += takeRecords(seg.data() + at, n, at + n >= seg.size(), f);
      }
      CHECK(std::string(out, f.len) == want);
    }
    // a record larger than any message is passed over, never a dead end
    std::string big = "e2e/diag\t1\t0\te1\t{\"c\":\"" + std::string(400, 'x') + "\"}\n" + seg;
    Batch g{out, sizeof out, 300};
    CHECK(takeRecords(big.data(), big.size(), true, g) == big.size() && g.records == 3);
    // longer than the read buffer: skipped, too
    Batch h{out, sizeof out, 1000};
    CHECK(takeRecords(big.data(), 100, false, h) == 100 && h.records == 0);
  }

  printf("offline: %d checks, %d failed\n", checks, fails);
  return fails ? 1 : 0;
}
