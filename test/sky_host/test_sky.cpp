// Host test of services/gnss_sky.h (NMEA GSV -> satellites in view and C/N0).
#include <cstdio>
#include <string>
#include "services/gnss_sky.h"
static int fails = 0, n = 0;
static void check(bool c, const char* what) { n++; if (!c) { fails++; std::printf("FAIL %s\n", what); } }
// build "$<body>*<cs>" with a correct checksum
static std::string nmea(const char* body) {
  unsigned cs = 0;
  for (const char* p = body; *p; p++) cs ^= (unsigned char)*p;
  char t[8];
  std::snprintf(t, sizeof t, "*%02X", cs);
  return std::string("$") + body + t;
}
int main() {
  sky::Collector c;
  check(!c.summary().valid, "nothing seen");
  check(c.add(nmea("GPGSV,2,1,07,02,45,120,38,05,30,200,31,12,10,040,,15,60,300,42").c_str()), "GPS msg 1");
  check(c.add(nmea("GPGSV,2,2,07,18,20,100,25,24,05,010,,29,70,250,40").c_str()), "GPS msg 2");
  check(c.add(nmea("GLGSV,1,1,03,65,40,090,33,66,20,180,,72,15,270,28").c_str()), "GLONASS");
  sky::Summary s = c.summary();
  check(s.valid, "valid");
  check(s.inView == 10 && s.gps == 7 && s.glonass == 3, "in view per constellation");
  check(s.withSignal == 7, "tracked: GPS 38 31 42 25 40 + GLONASS 33 28");
  check(s.cn0Max == 42, "max C/N0");
  check(s.cn0Top4 == (42 + 40 + 38 + 33) / 4, "top-4 average");
  // indoor: in view from the almanac, nothing tracked
  sky::Collector in;
  in.add(nmea("GPGSV,1,1,04,02,45,120,,05,30,200,,12,10,040,,15,60,300,").c_str());
  sky::Summary si = in.summary();
  check(si.inView == 4 && si.withSignal == 0 && si.cn0Max == 0 && si.cn0Top4 == 0, "no signal");
  // robustness
  sky::Collector r;
  check(!r.add("$GPGSV,1,1,01,02,45,120,38*00"), "bad checksum rejected");
  check(!r.add(nmea("GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,").c_str()), "GGA ignored");
  check(!r.add(nmea("GPGSV,1,1,99,02,45,120,38").c_str()), "absurd in-view rejected");
  check(!r.add("GPGSV"), "garbage");
  check(!r.add(nullptr), "null");
  check(r.add((nmea("GBGSV,1,1,01,30,45,120,99") + "\r\n").c_str()), "BeiDou with CRLF");
  check(r.summary().beidou == 1 && r.summary().cn0Max == 99, "BeiDou counted");
  // dual band: same satellite twice keeps the best, in-view is the max per constellation
  sky::Collector d;
  d.add(nmea("GPGSV,1,1,02,02,45,120,30,05,30,200,20,1").c_str());
  d.add(nmea("GPGSV,1,1,02,02,45,120,36,05,30,200,,8").c_str());
  check(d.summary().inView == 2 && d.summary().withSignal == 2 && d.summary().cn0Max == 36, "dual band merged");
  std::printf("%d passed, %d failed\n", n - fails, fails);
  return fails ? 1 : 0;
}
