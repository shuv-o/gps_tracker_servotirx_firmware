// Host test of services/gnss_sky.h (NMEA GSV -> satellites in view and C/N0).
#include <cstdio>
#include <string>
#include "services/gnss_aid.h"
#include "services/gnss_filter.h"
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
      colds += a.wantCold(t0 + m * MIN, true);
    }
    check(colds == 0 && asked == 41, "no sky: never a cold start; data renewed after an hour (wanted until downloaded)");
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
    check(!a.wantAgps(59 * MIN, false, 600, 15, true, true), "renewed while parked: no download at the start");
    Aid p; int got = 0;
    for (uint32_t t = 0; t < 24 * 60 * MIN; t += MIN)
      if (p.wantAgps(t, false, 60 + t / 1000, 15, true, false)) { got++; p.downloaded(t, true); }
    check(got == 24, "a day in a garage: once an hour");
    // set off offline: as soon as there is a connection
    Aid b; b.downloaded(0, true);
    check(!b.wantAgps(80 * MIN, false, 600, 15, false, true) && b.wantAgps(81 * MIN, false, 600, 15, true, true), "later online");
  }
  {  // stuck engine: good signals, no fix
    Aid a; a.downloaded(0, true);
    uint32_t t = 0;
    for (; t < 5 * MIN; t += 30000) { a.sky(t, good); check(!a.wantCold(t, true), "not before 5 min"); }
    a.sky(t, good); check(a.wantCold(t, true), "good sky for 5 min without a fix: cold start");
    a.coldStarted(t);
    check(a.wantAgps(t + 1000, false, 700, 15, true, false), "then assistance at once");
    a.downloaded(t + 1000, true);
    for (uint32_t k = 0; k < 60 * MIN; k += 30000) { a.sky(t + k, good); check(!a.wantCold(t + k, true), "once in 6 h"); }
  }
  {  // left the garage a moment ago, or signals come and go: not stuck
    Aid a; a.sky(0, good); a.sky(4 * MIN, good); a.sky(7 * MIN, good); a.sky(9 * MIN, good); a.sky(11 * MIN, good);
    check(!a.wantCold(11 * MIN, true), "gap between samples");
    a.sky(12 * MIN, none); check(!a.wantCold(12 * MIN, true), "lost");
    for (uint32_t t = 13 * MIN; t <= 23 * MIN; t += MIN) a.sky(t, good);
    check(a.wantCold(23 * MIN, true) && !a.wantCold(26 * MIN, true), "old samples do not count");
    a.gotFix(); check(!a.wantCold(23 * MIN, true), "fix");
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

// 1 deg of latitude = 111195 m
static double north(double m) { return 23.8 + m / 111195.0; }

static void testFilter() {
  using F = gnss::FixFilter;
  {
    F f;
    check(f.feed(1000, north(0), 90.4, 60, false), "first fix");
    for (int i = 1; i <= 20; i++) check(f.feed(1000 + i * 1000, north(i * 16.7), 90.4, 60, false), "steady drive");
    check(!f.feed(22000, north(334 + 900), 90.4, 60, false) && f.jumping(), "900 m in 1 s waits");
    check(f.feed(23000, north(334 + 50), 90.4, 60, false) && !f.jumping(), "back on the road at once");
  }
  {
    F f;
    f.feed(1000, north(0), 90.4, 0, false);
    check(!f.feed(3000, north(5000), 90.4, 40, false), "a real move waits");
    check(!f.feed(5000, north(5022), 90.4, 40, false), "second");
    check(!f.feed(7000, north(5044), 90.4, 40, false), "third, but only 4 s");
    check(f.feed(9000, north(5066), 90.4, 40, false), "confirmed over 6 s");
    check(f.feed(10000, north(5077), 90.4, 40, false), "goes on from there");
  }
  {
    F f;  // every record somewhere else: never held for more than MAX_HOLD_MS
    f.feed(1000, north(0), 90.4, 0, false);
    uint32_t t = 2000;
    int i = 1;
    while (!f.feed(t, north((i & 1 ? 3000 : -3000) * i), 90.4, 0, false) && t < 90000) t += 2000, i++;
    check(t - 2000 >= F::MAX_HOLD_MS && t - 2000 <= F::MAX_HOLD_MS + 2000, "hold is bounded");
  }
  {
    F f;
    f.feed(1000, north(0), 90.4, 0, false);
    check(f.feed(1000 + F::GAP_MS + 1, north(40000), 90.4, 0, false), "after a gap nothing is compared");
  }
  {
    F f;
    f.feed(1000, north(0), 90.4, 30, false);
    check(!f.feed(2000, north(8), 90.4, 30, true), "weak right after a good one waits");
    check(!f.jumping(), "that is no jump");
    check(f.feed(1000 + F::WEAK_WAIT_MS, north(60), 90.4, 30, true), "but not for long");
    check(f.feed(10000, north(68), 90.4, 30, true), "weak after weak is all there is");
  }
  {
    F f;  // millis() wraps after 49 days
    f.feed(0xFFFFFF00u, north(0), 90.4, 60, false);
    check(f.feed(0x00000100u, north(9), 90.4, 60, false), "clock wrap");
    f.feed(0x00000200u, 23.8, 179.9999, 60, false);
  }
  {
    F f;
    f.feed(1000, 0, 179.99999, 60, false);
    check(f.feed(2000, 0, -179.99999, 60, false), "date line");
  }
  check(F::weak(2, 1.0f) && F::weak(3, 4.5f) && !F::weak(3, 2.0f), "what is weak");
}

static void testKeepPlace() {
  using K = gnss::KeepPlace;
  const auto Way = K::Knows::Way, Stood = K::Knows::Stood, No = K::Knows::No;
  const auto LBS = K::Tower, NET = K::Net;
  // minutes of driving, one look every 2 s
  auto drive = [](K& k, uint32_t& t, uint32_t s, bool ok, float kmh, bool ign) {
    for (uint32_t i = 0; i < s; i += 2) k.drive(t += 2000, ok, kmh, ign);
  };
  {  // three days in a garage, a tower estimate every 5 min, up to 2 km off
    K k;
    uint32_t t = 1000;
    k.fix(5, Way);
    bool ok = true;
    for (int i = 0; i < 3 * 288; i++) {
      for (int j = 0; j < 10; j++) k.drive(t += 30000, false, 0, false);
      ok &= k.keep(t, LBS, 400 + i % 9 * 200, 550, i * 300);
    }
    check(ok && k.stands(), "parked: the last satellite position stays");
    ok = true;
    for (int i = 0; i < 200; i++) ok &= k.keep(t += 60000, LBS, i % 3 ? 9000 + i * 40 : 300, 550, 90000);
    check(ok, "far towers now and then do not end it");
    const K::Kept saved = k.kept();
    K r;
    r.restore(saved);
    check(r.stands() && r.keep(1000, LBS, 1500, 550, 90000), "over a restart");
  }
  {  // towed away while nothing is received
    K k;
    uint32_t t = 1000;
    k.fix(5, Way);
    check(k.keep(t, LBS, 6000, 800, 900) && k.doubt(t), "one estimate is not believed");
    check(k.keep(t += 60000, LBS, 7500, 800, 960), "two");
    check(!k.keep(t += 60000, LBS, 9000, 800, 1020) && !k.stands(), "three over 2 min are");
  }
  {  // a service that gives one wrong answer again and again
    K k;
    uint32_t t = 1000;
    k.fix(5, Way);
    bool ok = true;
    for (int i = 0; i < 250; i++) ok &= k.keep(t += 2000, LBS, 50000, 100, 900);
    check(ok, "the same answer counts once in 5 min");
  }
  {  // drives into a garage: 200 m after the last position
    K k;
    uint32_t t = 1000;
    k.fix(5, Way);
    k.drive(t, true, 12, true);
    drive(k, t, 60, true, 12, true);
    check(!k.stands(), "it drove");
    check(k.keep(t, LBS, 900, 550, 4000), "better than a tower for hours");
    check(!k.keep(t, LBS, 150, 40, 4000), "but not than Wi-Fi");
  }
  {  // drives on without satellites
    K k;
    uint32_t t = 1000;
    k.fix(5, Way);
    k.drive(t, true, 50, true);
    drive(k, t, 120, true, 50, true);
    check(!k.keep(t, LBS, 1600, 550, 120), "1.7 km later the tower knows better");
    K s;
    s.fix(5, Way);
    s.drive(t, true, 50, true);
    drive(s, t, 120, true, 50, true);
    check(s.keep(t, LBS, 400, 550, 120), "unless it contains the place");
  }
  {  // a car that does not tell its speed
    K k;
    k.fix(5, No);
    check(k.keep(1000, LBS, 900, 550, 300) && !k.stands(), "10 min as before");
    check(!k.keep(1000, LBS, 900, 550, 700), "then the estimate");
    K m;
    uint32_t t = 1000;
    m.fix(5, Way);
    drive(m, t, 100, false, 0, true);
    check(m.stands(), "a short gap in its answers");
    drive(m, t, 60, false, 0, true);
    check(!m.stands() && !m.keep(t, LBS, 900, 550, 700), "engine on without a speed: not sure");
  }
  {
    K k;
    check(!k.keep(1000, LBS, 1, 1, 0) && !k.stands(), "nothing known yet");
    k.fix(5, Way);
    check(k.keep(1000, LBS, 2900, 0, 700), "estimate without an accuracy");
    k.drive(0xFFFFFF00u, true, 100, true);
    k.drive(0x00000100u, true, 100, true);
    check(k.stands(), "clock wrap");
  }
  {  // towed 6 km; the second service knows the area only roughly and repeats its answer
    K k;
    uint32_t t = 1000;
    k.fix(5, Way);
    bool ok = true;
    for (int i = 0; i < 200 && ok; i++) {
      ok = k.keep(t += 2000, NET, 6000, 2000, 900);
      if (ok && i % 30 == 0) ok = k.keep(t, LBS, 6000 + i, 500, 900);
    }
    check(!ok && t < 200000, "a rough answer does not hide the move");
  }
  {  // Wi-Fi knows the garage, a tower is wrong again and again
    K k;
    uint32_t t = 1000;
    k.fix(5, Way);
    bool ok = true;
    for (int i = 0; i < 500; i++) {
      ok &= k.keep(t += 30000, NET, 40, 60, 900);
      if (i % 4 == 0) ok &= k.keep(t, LBS, 3000 + i % 8 * 50, 500, 900);
    }
    check(ok && k.stands(), "an exact answer that fits clears the doubt");
    check(!k.doubt(t + 700000), "doubt ends by itself");
  }
  {  // a car that never answers: parked, then driven off without satellites
    K k;
    uint32_t t = 1000;
    k.fix(5, Stood);
    check(!k.stands(), "never says that it has not moved");
    check(k.keep(t, LBS, 900, 550, 90000), "parked: an estimate nearby changes nothing");
    check(k.keep(t += 60000, LBS, 1500, 550, 90000) && k.keep(t += 60000, LBS, 1600, 550, 90000), "not at once");
    check(!k.keep(t += 60000, LBS, 1700, 550, 90000), "1.5 km away for 2 min is believed");
    const K::Kept saved = k.kept();
    K r;
    r.restore(saved);
    check(!r.stands(), "nor after a restart");
  }
  {  // the modem keeps the task busy for more than a minute at a time
    K k;
    uint32_t t = 1000;
    k.fix(5, Way);
    k.drive(t, true, 60, true);
    for (int i = 0; i < 4; i++) k.drive(t += 65000, true, 60, true);
    check(!k.stands() && !k.keep(t, LBS, 4300, 1500, 300), "that way counts");
  }
}

static void testPlaceHold() {
  using P = gnss::PlaceHold;
  using W = P::Wheels;
  const double home = north(0);
  auto off = [&](double la, double metres) { return gnss::metresBetween(la, 90.4, north(metres), 90.4); };
  // gives the reported latitude; held tells whether it stands
  bool held = false;
  auto feed = [&](P& p, uint32_t s, double metres, float kmh, W w, bool engineOff, float hdop = 1.0f) {
    double la = north(metres), lo = 90.4;
    held = p.feed(s * 1000, la, lo, hdop, kmh, 5, w, engineOff);
    return la;
  };
  auto settle = [&](P& p, W w, bool off_) {
    for (uint32_t s = 100; s < 160; s += 2) feed(p, s, int(s / 2 * 7 % 11) - 5, 0, w, off_);
  };
  {  // red light: wanders by 30 m for 5 min, jumps of 60-100 m lasting up to 40 s
    P p;
    settle(p, W::Still, false);
    double most = 0;
    for (uint32_t s = 160; s < 460; s++) {
      const bool jump = (s >= 200 && s < 240) || s % 50 == 0;
      const double la = feed(p, s, jump ? 60 + int(s % 40) : int(s * 7 % 41) - 20, jump ? 12 : 0, W::Still, false);
      if (!held) most = 1e9;
      if (off(la, 0) > most) most = off(la, 0);
    }
    check(most < 8, "a standing car stays within 8 m");
    const double la = feed(p, 461, 3, 4, W::Turning, false);
    check(!held && off(la, 3) < 0.1, "turning wheels: the live position at once");
  }
  {  // parked, looked at every 30 s: each single jump passed FixFilter before
    P p;
    settle(p, W::Unknown, true);
    check(held, "engine off holds at once");
    double most = 0;
    for (uint32_t s = 160; s < 160 + 8 * 3600; s += 30) {
      const double la = feed(p, s, s / 30 % 9 == 0 ? 100 : int(s / 30 * 7 % 31) - 15, s / 30 % 4 ? 0 : 9, W::Unknown, true);
      if (!held) most = 1e9;
      if (off(la, 0) > most) most = off(la, 0);
    }
    check(most < 8, "parked for 8 hours within 8 m");
  }
  for (const bool engineOff : {true, false}) {  // towed, or a car that says nothing sets off
    P p;
    settle(p, W::Unknown, engineOff);
    uint32_t s = 160;
    double x = 0;
    for (held = true; held && s < 300; s++) feed(p, s, x += 5.5, 20, W::Unknown, engineOff);
    check(s - 160 <= 9, "a real start is noticed within 9 s at 20 km/h");
  }
  {  // pushed away at walking speed, the receiver shows no speed
    P p;
    settle(p, W::Unknown, true);
    uint32_t s = 160;
    double x = 0, la = home;
    for (; s < 160 + 300; s += 2) la = feed(p, s, x += 1.6, 3, W::Unknown, true);
    check(off(la, x) < 130, "slow movement is followed");
    for (; s < 160 + 420; s += 2) la = feed(p, s, x, 0, W::Unknown, true);
    check(held && off(la, x) < 15, "and the new place is held");
  }
  {  // on a truck with the ignition on: the wheels stand, GPS does not
    P p;
    settle(p, W::Still, false);
    uint32_t s = 160;
    double x = 0;
    for (held = true; held && s < 300; s++) feed(p, s, x += 11, 40, W::Still, false);
    check(s - 160 <= 12, "carried away");
  }
  {  // the same, for minutes, with a sensor that always says 0
    P p;
    settle(p, W::Still, false);
    int heldN = 0;
    double x = 0;
    for (uint32_t s = 160; s < 460; s++) {
      feed(p, s, x += 22, 80, W::Still, false);
      heldN += held;
    }
    check(heldN < 15 && p.wheelsLie(), "not held again and again");
    feed(p, 461, x, 30, W::Turning, false);
    check(!p.wheelsLie(), "believed again once it says something else");
  }
  {  // stopped during a reflection of 10 s
    P p;
    double la = 0;
    for (uint32_t s = 100; s < 130; s++) la = feed(p, s, s < 110 ? 90 : 0, 0, W::Still, false);
    check(held && off(la, 0) < 1, "the wrong place is corrected within 20 s");
  }
  {  // carried 800 m while nothing was received
    P p;
    settle(p, W::Unknown, true);
    double la = 0;
    for (uint32_t s = 700; s <= 715; s += 3) la = feed(p, s, 800, 0, W::Unknown, true);
    check(off(la, 800) < 1, "far away is believed within 15 s");
    la = feed(p, 715 + P::GAP_MS / 1000 + 1, 200, 0, W::Unknown, true);
    check(off(la, 200) < 1, "after a long silence nothing is held");
    p.release();  // drove out of the garage without satellites
    la = feed(p, 2000, 5000, 0, W::Still, false);
    check(off(la, 5000) < 1, "wheels turned meanwhile: the new place at once");
  }
  {  // the first fix was wrong
    P p;
    double la = feed(p, 100, 90, 0, W::Still, false);
    for (uint32_t s = 101; s <= 108; s++) la = feed(p, s, 0, 0, W::Still, false);
    check(held && off(la, 0) < 1, "a wrong first fix is corrected in seconds");
  }
  {  // no OBD-II: a red light counts after 15 s, traffic does not
    P p;
    feed(p, 100, 0, 30, W::Unknown, false);
    feed(p, 110, 50, 2, W::Unknown, false);
    feed(p, 120, 52, 2, W::Unknown, false);
    check(!held, "not at once");
    feed(p, 125, 52, 1, W::Unknown, false);
    check(held, "after 15 s");
  }
  {  // looking again is bounded, and the clock wraps
    P p;
    int looks = 0;
    for (uint32_t i = 0; i < 300; i++) {
      double la = north(i < 10 || i % 3 == 0 ? 0 : 60), lo = 90.4;
      const uint32_t now = 0xFFFF0000u + i * 5000;
      p.feed(now, la, lo, 1, 0, 5, W::Unknown, true);
      check(off(la, 0) < 1, "wrap");
      looks += p.lookAgainMs(now) > 0;
    }
    check(looks > 5 && looks <= 80, "bounded");
    P q;
    double la = 0, lo = 179.99999;
    q.feed(1000, la, lo, 1, 0, 5, W::Still, false);
    lo = -179.99999;
    check(q.feed(2000, la, lo, 1, 0, 5, W::Still, false) && (lo > 179.9 || lo < -179.9), "date line");
  }
  {  // tighter jump check of a slow vehicle
    gnss::FixFilter f;
    const float j = gnss::FixFilter::jitterFor(1);
    f.feed(1000, north(0), 90.4, 0, false, j);
    check(!f.feed(3000, north(60), 90.4, 0, false, j), "60 m in 2 s waits");
    check(f.feed(5000, north(20), 90.4, 0, false, j), "20 m is jitter");
    check(gnss::FixFilter::jitterFor(4) == 50.0f, "poor sky: as before");
  }
}

static void testAntenna() {
  using A = gnss::AntennaWatch;
  A a;
  uint32_t t = 0;
  for (; t < A::FAULT_MS; t += 30000) a.sample(t, true, 0, true);
  check(!a.fault(), "not before 8 min");
  a.sample(t, true, 0, true);
  check(a.fault(), "8 min of driving, nothing received");
  a.sample(t + 60000, true, 0, false);
  check(a.fault(), "stays while parked");
  a.sample(t + 90000, true, 3, false);
  check(!a.fault(), "one satellite clears it");
  A g;
  for (t = 0; t < 3600000; t += 30000) g.sample(t, true, 0, false);
  check(!g.fault(), "an hour in a garage is no fault");
  A n;
  for (t = 0; t < 3600000; t += 30000) n.sample(t, false, 0, true);
  check(!n.fault(), "no answer from the modem is no fault");
  A s;
  for (t = 0; t < 3600000; t += 200000) s.sample(t, true, 0, true);
  check(!s.fault(), "samples far apart");
}

static void testMove() {
  using M = gnss::MoveCheck;
  {  // parked four hours, speeds of 5-15 km/h now and then, place wanders by 25 m
    M m;
    bool any = false;
    int quick = 0;
    m.feed(0, north(0), 90.4, 30, 1.2f, 5, true);
    for (uint32_t t = 1; t < 4 * 3600; t += 10) {
      const int k = t / 10;
      any |= m.feed(t * 1000, north((k * 7 % 51) - 25), 90.4, k % 40 < 30 ? 5 + k % 11 : 0, 1.2f, 5, false);
      quick += m.hurry();
    }
    check(!any, "jitter of a parked car is no movement");
    check(quick < 4 * 360 / 3, "and does not keep the receiver busy");
  }
  for (uint32_t t0 : {1000u, 0xFFFFFFFFu - 60000u}) {  // also over the millis() wrap
    M m;
    for (int i = 0; i < 20; i++) m.feed(t0 + i * 2000, north(i % 3), 90.4, 0, 1.2f, 5, false);
    uint32_t t = t0 + 40000, started = t;
    double d = 0;
    while (!m.feed(t, north(d), 90.4, 15, 1.2f, 5, false) && d < 1000) { check(m.hurry(), "looks again soon"); t += 2000; d += 8.3; }
    check(t - started >= 8000 && t - started <= 20000, "towed at 15 km/h: noticed within 20 s");
    for (int i = 0; i < 45; i++) { t += 2000; m.feed(t, north(d), 90.4, 0, 1.2f, 5, false); }
    t += 2000; d += 8;
    check(m.feed(t, north(d), 90.4, 14, 1.2f, 5, false), "90 s red light without OBD: goes on at once");
    bool late = false;
    for (int i = 0; i < 300; i++) { t += 2000; late = m.feed(t, north(d + i % 20), 90.4, 8, 1.2f, 5, false); if (i < 80) late = false; }
    check(!late, "stands again after 3 min without way, whatever the speed says");
  }
  {
    M m;
    check(m.feed(0, north(0), 90.4, 6, 1, 5, true), "engine on: every speed counts");
    check(!m.feed(2000, north(3), 90.4, 6, 1, 5, false), "switched off: stands at once");
    check(!m.feed(4000, north(95), 90.4, 30, 1, 5, false), "one far fix is not enough");
    check(!m.feed(6000, north(2), 90.4, 30, 1, 5, false), "it was wrong");
    check(!m.feed(8000, north(70), 90.4, 30, 4, 5, false) && !m.feed(9000, north(80), 90.4, 30, 4, 5, false), "poor accuracy: farther");
  }
}

static void testStuck() {
  using gnss::Aid;
  const uint32_t MIN = 60000;
  sky::Summary good; good.valid = true; good.withSignal = 9; good.cn0Top4 = 31;
  sky::Summary less = good; less.cn0Top4 = 26; less.withSignal = 4;
  sky::Summary bad = good; bad.cn0Top4 = 20;
  {
    Aid a;
    for (uint32_t i = 0; i <= 20; i++) a.sky(i * 30000, i % 5 == 4 ? bad : i % 3 ? less : good);
    check(a.wantCold(10 * MIN, true), "a weaker or one bad sample does not start the time again");
    Aid b;
    for (uint32_t i = 0; i <= 20; i++) b.sky(i * 30000, i == 9 || i == 10 || i == 15 || i == 16 ? bad : good);
    check(!b.wantCold(10 * MIN, true), "two bad ones do");
    Aid c;
    for (uint32_t i = 0; i <= 40; i++) c.sky(i * 30000, less);
    check(!c.wantCold(20 * MIN, true), "never good: not stuck");
  }
  {  // 2027-01-01: days in a garage, then a drive with weak signals and no position
    Aid a;
    uint32_t t = 0;
    for (; t < 20 * MIN; t += 30000) { a.drive(t, false, 5000, false); check(!a.wantCold(t, true), "parked: no"); }
    const uint32_t t0 = t;
    while (!a.wantCold(t, true) && t < t0 + 60 * MIN) { t += 10000; a.drive(t, (t / 10000) % 4 != 0, 5000, true); }
    check(t - t0 >= 5 * MIN && t - t0 <= 11 * MIN, "moving for 5 min without a fix: cold start");
    a.coldStarted(t);
    const uint32_t t1 = t;
    while (!a.wantCold(t, true) && t < t1 + 200 * MIN) { t += 10000; a.drive(t, true, 5000, true); }
    check(t - t1 >= 60 * MIN && t - t1 < 61 * MIN, "again after 1 h at the earliest");
    a.gotFix();
    for (uint32_t k = 0; k < 10 * MIN; k += 10000) a.drive(t + k, true, k / 1000, true);
    check(!a.wantCold(t + 10 * MIN, true), "a long tunnel is no reason");
  }
  sky::Summary road = good; road.withSignal = 7; road.cn0Top4 = 24;  // as heard on that evening
  {  // 2027-01-01 17:47: engine on, 7 satellites, 31 min without a fix, standing in traffic
    Aid a;
    uint32_t t = 0;
    for (; t < 30 * MIN; t += 30000) { a.sky(t, bad); a.drive(t, false, t / 1000, false); }
    const uint32_t on = t;
    for (; !a.wantCold(t, true) && t < on + 30 * MIN; t += 5000) {
      if ((t - on) % 60000 == 0) a.sky(t, road);
      a.drive(t, false, t / 1000, true);
    }
    check(t - on >= 2 * MIN && t - on <= 3 * MIN + 10000, "engine on and satellites heard: cold start within 3 min");
    a.coldStarted(t);
    check(!a.wantCold(t + 1000, true), "once");
  }
  {  // heard for hours while parked: the engine gets its two minutes first; a new wait too
    Aid a;
    for (uint32_t t = 0; t <= 20 * MIN; t += 30000) { a.sky(t, road); a.drive(t, false, t / 1000, t == 20 * MIN); }
    check(!a.wantCold(20 * MIN, true), "engine just started");
    Aid b;
    for (uint32_t t = 0; t <= 8 * MIN; t += 30000) { b.sky(t, road); b.drive(t, true, t / 1000, true); }
    check(!b.wantCold(4 * MIN, true) && !b.wantCold(8 * MIN, true), "8 min without a fix: still searching");
  }
  for (uint32_t t0 : {0u, 0xFFFFFFFFu - 11 * MIN}) {  // 2027-01-02 9:42: a night in a garage, then 12 min of traffic with 3-4 weak satellites
    sky::Summary weak = good; weak.withSignal = 4; weak.cn0Top4 = 19;
    Aid a;
    uint32_t t = t0;
    for (; t - t0 < 10 * MIN; t += 30000) { a.drive(t, false, 30000, false); check(!a.wantCold(t, true), "parked in the garage: no"); }
    a.drive(t, false, 30000, true);
    check(!a.wantCold(t, false), "not online: no fresh data, so no cold start yet");
    check(a.wantCold(t, true), "engine on after a night without a fix: at once");
    a.coldStarted(t);
    check(!a.wantCold(t, true) && a.wantAgps(t, false, 30000, 20, true, true), "once, and fresh data is asked for");
    const uint32_t on = t;
    for (; !a.wantCold(t, true) && t - on < 60 * MIN; t += 10000) {
      if ((t - on) % 30000 == 0) a.sky(t, weak);
      a.drive(t, false, 30000, true);
    }
    check(t - on >= 15 * MIN && t - on <= 16 * MIN, "still none (long way out of the garage): once more after 15 min");
    a.coldStarted(t);
    const uint32_t second = t;
    for (; !a.wantCold(t, true) && t - second < 90 * MIN; t += 10000) {
      if ((t - second) % 30000 == 0) a.sky(t, weak);
      a.drive(t, false, 30000, true);
    }
    check(t - second >= 60 * MIN && t - second <= 61 * MIN, "then once an hour");
    Aid b;
    b.drive(t0, false, 1800, true);
    check(!b.wantCold(t0, true), "half an hour in a garage: the receiver still knows enough");
    b.drive(t0 + 1000, false, 30000, false);
    check(!b.wantCold(t0 + 1000, true), "engine off again");
    Aid c;
    c.coldStarted(t0);
    c.drive(t0 + 5 * MIN, false, 30000, true);
    check(!c.wantCold(t0 + 5 * MIN, true), "a cold start minutes ago (or before a restart) is enough");
  }
  {  // estimates in stop-and-go traffic
    gnss::UnderWay w;
    const uint32_t t0 = 0xFFFFFFFFu - 60000;
    check(!w.feed(t0 - 1000, false), "has not moved");
    check(w.feed(t0, true) && w.feed(t0 + 170000, false), "a red light does not end it");
    check(!w.feed(t0 + 181000, false) && !w.feed(t0 + 182000, false), "standing for 3 min does");
  }
  for (uint32_t t0 : {1000u, 0xFFFFFFFFu - 30000u}) {  // the tracker restarts twice on the way
    Aid a;
    a.drive(5000, false, 1856, true);
    const Aid::Kept k = a.kept(5000, 1856);
    check(k.noFixS == 1856 && k.coldAgoS == 0, "kept");
    Aid b;
    b.restore(t0, k);
    for (uint32_t t = 0; t <= 3 * MIN; t += 30000) { b.sky(t0 + t, road); b.drive(t0 + t, false, k.noFixS + t / 1000, true); }
    check(b.wantCold(t0 + 3 * MIN, true), "the wait goes on after a restart");
    b.coldStarted(t0 + 3 * MIN);
    Aid c;
    c.restore(t0, b.kept(t0 + 13 * MIN, 600));
    for (uint32_t t = 0; t <= 10 * MIN; t += 30000) { c.sky(t0 + t, good); c.drive(t0 + t, true, 2000, true); }
    check(!c.wantCold(t0 + 10 * MIN, true), "and so does the pause after a cold start");
  }
}

int main() {
  testMove();
  testStuck();
  testFilter();
  testKeepPlace();
  testPlaceHold();
  testAntenna();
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
