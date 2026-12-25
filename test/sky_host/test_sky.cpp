// Host test of services/gnss_sky.h (NMEA GSV -> satellites in view and C/N0).
#include <cstdio>
#include <string>
#include "services/gnss_aid.h"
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
static void aid() {
  using gnss::Aid;
  sky::Summary good; good.valid = true; good.withSignal = 9; good.cn0Top4 = 38;
  sky::Summary none; none.valid = true; none.inView = 1;
  const uint32_t MIN = 60000;
  for (uint32_t t0 : {0u, 0xFFFFFFFFu - 5 * MIN}) {  // also over the millis() wrap
    // 2026-12-25: parked indoors for half an hour, then the car sets off
    Aid a;
    check(!a.wantAgps(t0, false, 10, 15, true, false), "not before agnss_after_s");
    check(!a.wantAgps(t0, false, 20, 15, false, false), "not offline");
    check(a.wantAgps(t0, false, 20, 15, true, false), "no fix: assistance");
    a.downloaded(t0, true);
    int asked = 0, colds = 0;
    for (uint32_t m = 1; m <= 100; m++) {
      a.sky(t0 + m * MIN, none);
      asked += a.wantAgps(t0 + m * MIN, false, m * 60, 15, true, false);
      colds += a.wantCold(t0 + m * MIN);
    }
    check(colds == 0 && asked == 0, "no sky: never a cold start, data kept");
    check(a.wantAgps(t0 + 101 * MIN, false, 6000, 15, true, true), "setting off without a fix: fresh data");
    a.downloaded(t0 + 101 * MIN, true);
    check(!a.wantAgps(t0 + 102 * MIN, false, 6000, 15, true, true), "once");
    check(!a.wantAgps(t0 + 133 * MIN, true, 0, 15, true, true), "with a fix nothing");
    check(!a.wantAgps(t0 + 140 * MIN, false, 20, 15, true, true), "tunnel in the same drive: data still good");
    check(a.wantAgps(t0 + 222 * MIN, false, 6000, 15, true, true), "after 2 h again");
    check(!a.wantAgps(t0 + 222 * MIN, false, 6000, 0, true, true), "switched off");
  }
  {  // set off within half an hour of the last download: that is still good
    Aid a; a.downloaded(0, true);
    check(!a.wantAgps(10 * MIN, false, 600, 15, true, true), "recent data is enough");
    // set off offline: as soon as there is a connection
    Aid b; b.downloaded(0, true);
    check(!b.wantAgps(40 * MIN, false, 600, 15, false, true) && b.wantAgps(41 * MIN, false, 600, 15, true, true), "later online");
  }
  {  // stuck engine: good signals, no fix
    Aid a; a.downloaded(0, true);
    uint32_t t = 0;
    for (; t < 10 * MIN; t += 30000) { a.sky(t, good); check(!a.wantCold(t), "not before 10 min"); }
    a.sky(t, good); check(a.wantCold(t), "good sky for 10 min without a fix: cold start");
    a.coldStarted(t);
    check(a.wantAgps(t + 1000, false, 700, 15, true, false), "then assistance at once");
    a.downloaded(t + 1000, true);
    for (uint32_t k = 0; k < 60 * MIN; k += 30000) { a.sky(t + k, good); check(!a.wantCold(t + k), "once in 6 h"); }
  }
  {  // left the garage a moment ago, or signals come and go: not stuck
    Aid a; a.sky(0, good); a.sky(9 * MIN, good); a.sky(11 * MIN, good);
    check(!a.wantCold(11 * MIN), "gap between samples");
    a.sky(12 * MIN, none); check(!a.wantCold(12 * MIN), "lost");
    for (uint32_t t = 13 * MIN; t <= 23 * MIN; t += MIN) a.sky(t, good);
    check(a.wantCold(23 * MIN) && !a.wantCold(26 * MIN), "old samples do not count");
    a.gotFix(); check(!a.wantCold(23 * MIN), "fix");
  }
  {  // tower estimate or the last satellite position?
    check(Aid::keepLast(300, false, 5000, 800), "standing: the exact point stays");
    check(!Aid::keepLast(300, true, 5000, 800), "drove out of the circle: the estimate");
    check(Aid::keepLast(300, true, 500, 800), "driving, still inside");
    check(!Aid::keepLast(700, false, 10, 800), "old");
    check(Aid::estimateEveryS(true) == 60 && Aid::estimateEveryS(false) == 300, "how often");
  }
  {  // failed downloads: 5, 10, 20 ... 120 min
    Aid a; int asked = 0;
    for (uint32_t t = 0; t < 24 * 60 * MIN; t += MIN)
      if (a.wantAgps(t, false, 60 + t / 1000, 15, true, false)) { asked++; a.downloaded(t, false); }
    check(asked >= 14 && asked <= 18, "failures back off");
  }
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
  aid();
  std::printf("%d passed, %d failed\n", n - fails, fails);
  return fails ? 1 : 0;
}
