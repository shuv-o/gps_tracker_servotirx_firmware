// Host test of services/net_logic.h (4G/2G choice, reconnect timing).
#include <cstdio>
#include <cstring>
#include "services/net_logic.h"
using namespace netlogic;
static int fails = 0, n = 0;
static void check(bool c, const char* what) { n++; if (!c) { fails++; std::printf("FAIL %s\n", what); } }
constexpr uint32_t MIN = 60000, MAXS = 900;

static void testServerCheck() {
  netlogic::ServerCheck c;
  check(c.want(0), "first connect checks the server");
  check(!c.result(true, false, 1000) && !c.want(2000), "never worked: next one without the check");
  check(!c.result(false, true, 3000) && !c.proven(), "an unchecked login proves nothing");
  check(!c.want(1000 + 86399999u) && c.want(1000 + 86400000u), "tried again after a day");
  check(c.result(true, true, 5) && c.proven(), "worked once: store it");
  check(!c.result(true, false, 10) && c.want(11), "from then on a failure never leads to the unchecked way");
  netlogic::ServerCheck d;
  d.load(true);
  d.result(true, false, 1);
  check(d.want(2), "also after a restart");
  d.forget();
  check(!d.proven() && d.want(3), "another server starts anew");
  netlogic::ServerCheck w;
  w.result(true, false, 0xFFFFFF00u);
  check(!w.want(0x100u), "millis() wrap");
}

static void testServerAway() {
  RatPolicy p;
  p.fallback(0, 900, true);
  check(p.serverTrial(), "2G only to try the server another way");
  p.startProbe(1);
  p.probeFailed(2, 900);
  check(p.serverTrial(), "a failed probe keeps the reason");
  p.giveUp2G();
  check(!p.serverTrial() && p.want(0) == Mode::Auto, "ended");
  p.fallback(0, 900, true);
  p.probeWon();
  check(!p.serverTrial(), "4G connected: ended");
  p.fallback(0, 900, true);
  p.fallback(5, 900);
  check(p.forced2G() && !p.serverTrial(), "a real data problem is not a server trial");

  FailLog f;
  const uint32_t a = failKey("err 32", "ok", "LTE"), b = failKey("err 32", "ok", "GSM");
  check(a != b && failKey("a", "b", "") != failKey("ab", "", ""), "keys differ");
  check(f.due(a, 0) && !f.due(a, 61000) && f.due(b, 61000), "each reason once");
  check(!f.due(failKey("x", "", ""), 90000), "one a minute");
  check(!f.due(a, 1799999) && f.due(a, 1800000), "again after half an hour");
  FailLog g;
  int told = 0;
  for (uint32_t t = 0; t < 7200000; t += 60000)
    for (uint32_t k = 1; k <= 3; k++) told += g.due(k, t);
  check(told == 12, "three reasons in 2 h: 12 reports");
  FailLog h;
  for (uint32_t k = 1; k <= 50; k++) h.due(k, k * 60000);
  check(!h.due(50, 51 * 60000) && !h.due(47, 51 * 60000) && h.due(46, 51 * 60000), "the last four are remembered");
  FailLog w;
  check(w.due(1, 0xFFFFFF00u) && !w.due(1, 0x100u) && w.due(1, 1800000u), "millis() wrap");

  char t[] = "a\"b\\c\nd\x80" "e";
  plainText(t);
  check(!std::strcmp(t, "a'b'c'd'e"), "modem text cannot break the JSON");
}

int main() {
  testServerAway();
  testServerCheck();
  {  // forced 2G, 4G comes back
    RatPolicy p;
    check(p.want(0) == Mode::Auto, "start: automatic");
    p.fallback(0, MAXS);
    check(p.want(0) == Mode::Gsm && p.forced2G(), "fallback = 2G");
    check(!p.probeDue(3 * MIN - 1, true, MAXS), "not before 3 min");
    check(p.probeDue(3 * MIN, true, MAXS), "4G looked for after 3 min");
    p.startProbe(3 * MIN);
    check(p.want(0) == Mode::Lte && p.probing(), "probe searches 4G only");
    check(!p.probeDue(9 * MIN, true, MAXS), "no probe inside a probe");
    p.probeWon();
    check(p.want(0) == Mode::Auto && !p.forced2G() && !p.probing(), "4G connected: 2G dropped");
  }
  {  // 4G stays away: 3, 6, 12, 15, 15 min
    RatPolicy p;
    uint32_t t = 0xFFFF0000u;  // across the millis() wrap
    p.fallback(t, MAXS);
    const uint32_t want[] = {180, 360, 720, 900, 900, 900, 900, 900, 900, 900, 900};
    for (uint32_t s : want) {
      check(!p.probeDue(t + s * 1000 - 1, true, MAXS), "wait kept");
      t += s * 1000;
      check(p.probeDue(t, true, MAXS), "keeps looking for 4G");
      p.startProbe(t);
      check(!p.probeExpired(t + PROBE_MS - 1), "probe runs");
      t += PROBE_MS;
      check(p.probeExpired(t), "probe has an end");
      p.probeFailed(t, MAXS);
      check(p.want(0) == Mode::Gsm, "back to 2G");
    }
    p.startProbe(t); p.probeWon(); p.lteStable();
    p.fallback(t, MAXS);
    check(p.probeDue(t + 180000, true, MAXS), "after stable 4G: short waits again");
  }
  {  // 2026-12-24 outage: 2G dies as well. Old firmware: 2G only until the reboot.
    RatPolicy p;
    p.fallback(0, MAXS);
    p.giveUp2G();
    check(p.want(0) == Mode::Auto, "2G dead: all networks again, no waiting for 2G to be online");
    p.fallback(0, MAXS); p.startProbe(3 * MIN); p.giveUp2G();
    check(p.want(0) == Mode::Auto && !p.probing(), "also during a probe");
  }
  {  // the modem picked 2G by itself
    RatPolicy p;
    check(!p.probeDue(MIN, false, MAXS), "on 4G: no probe");
    check(!p.probeDue(2 * MIN, true, MAXS), "2G seen: timer starts");
    check(p.probeDue(5 * MIN, true, MAXS), "4G looked for");
    p.startProbe(5 * MIN); p.probeFailed(6 * MIN, MAXS);
    check(p.want(0) == Mode::Auto, "not forced before: automatic again");
    p.probeDue(7 * MIN, false, MAXS);
    check(!p.probeDue(60 * MIN, true, MAXS), "4G in between restarts the timer");
  }
  {  // fixed modes win
    RatPolicy p;
    p.fallback(0, MAXS);
    check(p.want(1) == Mode::Lte && p.want(2) == Mode::Gsm, "rat lte / rat gsm");
  }
  check(!ratFits(Mode::Gsm, true, true, "LTE"), "old 4G registration is not 2G");
  check(!ratFits(Mode::Gsm, true, false, "GSM"), "2G needs CREG/CGREG");
  check(ratFits(Mode::Gsm, false, true, "GSM"), "2G");
  check(!ratFits(Mode::Lte, false, true, "GSM"), "2G is not 4G");
  check(ratFits(Mode::Lte, true, true, "LTE"), "4G");
  check(ratFits(Mode::Auto, false, true, "GSM") && ratFits(Mode::Auto, true, false, "LTE"), "auto takes both");
  check(!ratFits(Mode::Auto, false, true, "NO SERVICE") && !ratFits(Mode::Auto, false, false, "LTE"), "no network");

  uint32_t sum = 0;
  for (uint32_t f = 1; f <= 6; f++) sum += retryS(f);
  check(retryS(0) == 3 && retryS(1) == 3 && sum == 153, "six tries: 153 s of pauses together");
  for (uint32_t f = 1; f <= 10; f++) check(retryS(f) <= 60, "at most a minute");
  check(retryS(11) == 180 && retryS(4000000000u) == 180, "server away for long: 3 min");
  check(tlsS(false, 0) == 45 && tlsS(false, 9) == 75 && tlsS(true, 0) == 150 && tlsS(true, 1) == 300, "TLS time");

  check(!checkNet(1, false) && checkNet(2, false) && checkNet(3, false) && !checkNet(4, false) && checkNet(6, false),
        "network looked at from the 2nd failure");
  check(checkNet(1, true) && !checkNet(5, true), "during recovery at once");

  check(decide({false, -1, true, false, 2, true}) == Act::Recover, "no DNS");
  check(decide({true, -1, true, false, 2, true}) == Act::Recover, "DNS but no HTTP answer: link is dead");
  check(decide({true, 302, true, true, 9, true}) == Act::Blocked, "captive portal wins over 2G");
  check(decide({true, 204, true, true, 2, true}) == Act::BrokerSide, "weak: not yet");
  check(decide({true, 204, true, true, 3, true}) == Act::Try2G, "weak 4G: 2G after 3");
  check(decide({true, 204, true, false, 5, true}) == Act::BrokerSide, "good 4G: broker");
  check(decide({true, 0, true, false, 6, true}) == Act::Try2G, "good 4G: 2G after 6");
  check(decide({true, 204, true, true, 9, false}) == Act::BrokerSide, "once an hour only");
  check(decide({true, 204, false, true, 9, true}) == Act::BrokerSide, "on 2G or fixed mode: never");
  check(weakLte(20, -115) && weakLte(5, 0) && !weakLte(16, 0) && !weakLte(16, -100), "weak signal");
  check(powerPauseMin(0) == 2 && powerPauseMin(1) == 4 && powerPauseMin(2) == 8 && powerPauseMin(255) == 8, "pauses");

  std::printf("net: %d checks, %d failed\n", n, fails);
  return fails != 0;
}
