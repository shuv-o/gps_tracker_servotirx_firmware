// Host test for services/wifiloc_core (see run.sh).
#include <stdio.h>
#include <string.h>
#include "services/wifiloc_core.h"

using namespace wifiloc;
static int fails = 0;
#define CHECK(c)                                                  \
  do {                                                            \
    if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } \
  } while (0)

static Ap ap(uint8_t last, int8_t rssi) {
  Ap a{{0x50, 0xfa, 0x84, 0xaf, 0xc8, last}, rssi, 6};
  return a;
}

int main() {
  // ---- usable()
  const uint8_t good[6] = {0x50, 0xfa, 0x84, 0xaf, 0xc8, 0xb9};
  const uint8_t hotspot[6] = {0x86, 0x40, 0xbb, 0x00, 0x2e, 0xad};  // 0x86: locally administered
  const uint8_t mcast[6] = {0x01, 0x00, 0x5e, 0x00, 0x00, 0x01};
  const uint8_t zero[6] = {0};
  const uint8_t bcast[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
  CHECK(usable(good, "Home"));
  CHECK(usable(good, ""));
  CHECK(usable(good, nullptr));
  CHECK(!usable(hotspot, "Phone"));
  CHECK(!usable(mcast, "x"));
  CHECK(!usable(zero, "x"));
  CHECK(!usable(bcast, "x"));
  CHECK(!usable(good, "Office_nomap"));
  CHECK(usable(good, "_nomapx"));
  CHECK(usable(good, "nomap"));

  // ---- insertStrongest(): sorted, capped, duplicates
  Ap list[MAX_APS];
  uint8_t n = 0;
  n = insertStrongest(list, n, MAX_APS, ap(1, -80));
  n = insertStrongest(list, n, MAX_APS, ap(2, -60));
  n = insertStrongest(list, n, MAX_APS, ap(3, -70));
  CHECK(n == 3);
  CHECK(list[0].rssi == -60 && list[1].rssi == -70 && list[2].rssi == -80);
  n = insertStrongest(list, n, MAX_APS, ap(1, -90));  // duplicate, weaker: ignored
  CHECK(n == 3 && list[2].mac[5] == 1 && list[2].rssi == -80);
  n = insertStrongest(list, n, MAX_APS, ap(1, -50));  // duplicate, stronger: moves to the top
  CHECK(n == 3 && list[0].mac[5] == 1 && list[0].rssi == -50);
  CHECK(list[1].mac[5] == 2 && list[2].mac[5] == 3);
  for (uint8_t i = 10; i < 30; i++) n = insertStrongest(list, n, MAX_APS, ap(i, (int8_t)(-100 + i)));
  CHECK(n == MAX_APS);
  for (uint8_t i = 1; i < n; i++) CHECK(list[i - 1].rssi >= list[i].rssi);
  CHECK(list[0].rssi == -50);
  CHECK(list[MAX_APS - 1].rssi == -75);  // 8 strongest: -50 -60 -70 -71 -72 -73 -74 -75
  n = insertStrongest(list, n, MAX_APS, ap(99, -95));  // weaker than a full list: dropped
  CHECK(n == MAX_APS);
  for (uint8_t i = 0; i < n; i++) CHECK(list[i].mac[5] != 99);
  CHECK(insertStrongest(list, 0, 0, ap(1, -10)) == 0);  // zero capacity

  // ---- macStr()
  char s[18];
  macStr(good, s, sizeof s);
  CHECK(!strcmp(s, "50:fa:84:af:c8:b9"));

  // ---- includeInLoc(): basement hints vs learning samples
  const double LA = 23.8103, LO = 90.4125;
  ScanMeta basement{5, 30, false, 0, 0};
  CHECK(includeInLoc(basement, false, 0, 0));                    // no fix: fresh scan goes in
  CHECK(!includeInLoc(ScanMeta{5, 601, false, 0, 0}, false, 0, 0));  // too old
  CHECK(!includeInLoc(ScanMeta{1, 10, false, 0, 0}, false, 0, 0));   // < MIN_APS
  CHECK(!includeInLoc(basement, true, LA, LO));                  // fix now: no-fix scan is not a sample
  ScanMeta learn{6, 120, true, LA, LO};
  CHECK(includeInLoc(learn, true, LA, LO));                      // learning sample, same place
  CHECK(includeInLoc(learn, true, LA + 0.0003, LO));             // ~33 m away: still ok
  CHECK(!includeInLoc(learn, true, LA + 0.0006, LO));            // ~67 m: moved, drop
  CHECK(!includeInLoc(learn, false, 0, 0));                      // no fix, learning scan 120 s old
  CHECK(includeInLoc(ScanMeta{6, 40, true, LA, LO}, false, 0, 0));  // ... but fresh (just drove in)
  CHECK(distanceM(LA, LO, LA + 0.001, LO) > 110 && distanceM(LA, LO, LA + 0.001, LO) < 112);

  printf(fails ? "wifiloc host test: %d FAILED\n" : "wifiloc host test: all passed%.0d\n", fails);
  return fails ? 1 : 0;
}
