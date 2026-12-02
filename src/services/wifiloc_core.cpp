#include "services/wifiloc_core.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

namespace wifiloc {

bool usable(const uint8_t mac[6], const char* ssid) {
  static const uint8_t zero[6] = {0}, bcast[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
  if (!memcmp(mac, zero, 6) || !memcmp(mac, bcast, 6)) return false;
  if (mac[0] & 0x01) return false;  // multicast bit: not a station address
  if (mac[0] & 0x02) return false;  // locally administered: hotspot / virtual AP
  if (ssid) {
    size_t n = strlen(ssid);
    static const char NOMAP[] = "_nomap";
    const size_t k = sizeof NOMAP - 1;
    if (n >= k && !strcmp(ssid + n - k, NOMAP)) return false;
  }
  return true;
}

uint8_t insertStrongest(Ap* list, uint8_t count, uint8_t cap, const Ap& ap) {
  if (!cap) return 0;
  if (count > cap) count = cap;
  for (uint8_t i = 0; i < count; i++) {
    if (memcmp(list[i].mac, ap.mac, 6)) continue;
    if (ap.rssi <= list[i].rssi) return count;  // duplicate, weaker: keep the old one
    for (uint8_t j = i; j + 1 < count; j++) list[j] = list[j + 1];  // remove, re-insert below
    count--;
    break;
  }
  uint8_t pos = count;
  while (pos > 0 && list[pos - 1].rssi < ap.rssi) pos--;
  if (pos >= cap) return count;  // weaker than everything in a full list
  uint8_t last = count < cap ? count : cap - 1;
  for (uint8_t j = last; j > pos; j--) list[j] = list[j - 1];
  list[pos] = ap;
  return count < cap ? count + 1 : cap;
}

void macStr(const uint8_t m[6], char* out, size_t outLen) {
  snprintf(out, outLen, "%02x:%02x:%02x:%02x:%02x:%02x", m[0], m[1], m[2], m[3], m[4], m[5]);
}

double distanceM(double la1, double lo1, double la2, double lo2) {
  const double R = 6371008.8, d2r = M_PI / 180.0;
  double dla = (la2 - la1) * d2r, dlo = (lo2 - lo1) * d2r;
  double a = sin(dla / 2) * sin(dla / 2) + cos(la1 * d2r) * cos(la2 * d2r) * sin(dlo / 2) * sin(dlo / 2);
  return 2 * R * atan2(sqrt(a), sqrt(1 - a));
}

bool includeInLoc(const ScanMeta& s, bool gnssFixNow, double lat, double lon) {
  if (s.count < MIN_APS || s.ageS > MAX_AGE_S) return false;
  if (!gnssFixNow) return !s.withFix || s.ageS <= FRESH_S;
  return s.withFix && distanceM(s.lat, s.lon, lat, lon) <= LEARN_MAX_M;
}

}  // namespace wifiloc
