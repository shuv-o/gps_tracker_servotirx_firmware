// Known Wi-Fi: settings and the rules when to use it. A small world runs the policy second by
// second: which networks are in the air, which have the right password, whether mobile works.
#include <stdio.h>
#include <string.h>

#include "services/uplink/uplink_logic.h"

using namespace uplink;
static int fails = 0, checks = 0;
#define CHECK(x) do { checks++; if (!(x)) { fails++; printf("FAIL %d: %s\n", __LINE__, #x); } } while (0)

static bool parse(const char* j, Config& out, std::string& err, const Config& old = Config()) {
  return parseConfig(j, strlen(j), old, "org-1", out, err);
}

static void settings() {
  Config c; std::string e;
  CHECK(parse(R"({"v":1,"on":true,"nets":[{"ssid":"Home","psk":"secret-12"},{"ssid":"বাড়ি \"5\"","psk":"abcdefgh"}]})", c, e));
  CHECK(c.set && c.on && c.n == 2 && !strcmp(c.org, "org-1") && !strcmp(c.nets[0].psk, "secret-12"));
  std::string j;
  NetState st[MAX_NETS] = {NetState::Ok, NetState::Password};
  configJson(c, false, st, j);
  CHECK(j.find("secret") == std::string::npos && j.find("psk") == std::string::npos);
  CHECK(j.find("\"st\":\"password\"") != std::string::npos);
  configJson(c, true, nullptr, j);  // stored form reads back
  Config back;
  CHECK(parse(j.c_str(), back, e) && back.n == 2 && back.nets[0] == c.nets[0] && back.nets[1] == c.nets[1]);
  // password kept for a known name, needed for a new one
  Config k;
  CHECK(parse(R"({"on":true,"nets":[{"ssid":"Home"}]})", k, e, c) && !strcmp(k.nets[0].psk, "secret-12"));
  CHECK(!parse(R"({"on":true,"nets":[{"ssid":"Other"}]})", k, e, c) && !k.set && e == "a new network needs its password");
  CHECK(parse(R"({"on":false,"nets":[]})", k, e) && !k.on);
  const char* bad[] = {
      "", "[]", "{", R"({"on":1,"nets":[]})", R"({"on":true})", R"({"on":true,"nets":[]})", R"({"v":2,"on":false,"nets":[]})",
      R"({"on":true,"nets":[1]})", R"({"on":true,"nets":[{"psk":"abcdefgh"}]})", R"({"on":true,"nets":[{"ssid":"","psk":"abcdefgh"}]})",
      R"({"on":true,"nets":[{"ssid":"A","psk":"short"}]})", R"({"on":true,"nets":[{"ssid":"A","psk":""}]})",
      R"({"on":true,"nets":[{"ssid":"A","psk":12345678}]})", R"({"on":true,"nets":[{"ssid":"A\nB","psk":"abcdefgh"}]})",
      R"({"on":true,"nets":[{"ssid":"A\u0000B","psk":"abcdefgh"}]})", R"({"on":true,"nets":[{"ssid":"A","psk":"abcdefg\u00e9"}]})",
      R"({"on":true,"nets":[{"ssid":"123456789012345678901234567890123","psk":"abcdefgh"}]})",
      R"({"on":true,"nets":[{"ssid":"A","psk":"1234567890123456789012345678901234567890123456789012345678901234"}]})",
      R"({"on":true,"nets":[{"ssid":"A","psk":"abcdefgh"},{"ssid":"A","psk":"abcdefgi"}]})",
      R"({"on":true,"nets":[{"ssid":"A","psk":"abcdefgh","x":1}]})", R"({"on":true,"nets":[],"x":1})",
      R"({"on":true,"nets":[{"ssid":"1","psk":"abcdefgh"},{"ssid":"2","psk":"abcdefgh"},{"ssid":"3","psk":"abcdefgh"},{"ssid":"4","psk":"abcdefgh"},{"ssid":"5","psk":"abcdefgh"},{"ssid":"6","psk":"abcdefgh"}]})"};
  for (const char* b : bad) {
    e.clear();
    const bool ok = parse(b, k, e);
    if (ok || e.empty() || k.set) printf("accepted: %s\n", b);
    CHECK(!ok && !e.empty() && !k.set);
    CHECK(e.find("abcdefg") == std::string::npos);  // a reason never repeats a password
  }
  c.wipe();
  CHECK(!c.set && !c.n && !c.nets[0].psk[0] && !c.nets[1].ssid[0]);
}

struct World {
  Policy p;
  uint32_t now;
  int rssi[MAX_NETS] = {};
  bool rightPsk[MAX_NETS] = {true, true, true, true, true};
  bool internet[MAX_NETS] = {true, true, true, true, true};
  bool mobileWorks = false, mobile = false, lte = true, driving = false, battery = false, allowed = true, busy = false;
  int scans = 0, joins = 0, trials = 0;
  bool server = false;  // over the Wi-Fi
  uint32_t scanDone = 0, joinDone = 0;

  World(size_t n, uint32_t t0) : now(t0) { p.begin(now); p.networks(n, now); }

  void second() {
    now += 1000;
    // the modem connects only when it may (cellular.cpp)
    if (mobile && !mobileWorks) mobile = false;
    if (!mobile && mobileWorks && !p.useWifi()) mobile = true;
    if (!mobile && p.trial() && (!mobileWorks || p.trialExpired(now))) p.trialFailed(now);
    const Policy::St before = p.state();
    if (p.step({now, allowed, mobile, busy, driving, battery})) { scans++; scanDone = now + 3000; }
    if (p.state() == Policy::St::Scanning && passed(now, scanDone)) {
      p.scanned(now, rssi);
      if (p.state() == Policy::St::Joining) { joins++; joinDone = now + 4000; }
    }
    if (p.state() == Policy::St::Joining && passed(now, joinDone)) {
      if (rightPsk[p.pick()]) p.joined(now); else p.joinFailed(now, true);
    }
    if (p.state() != Policy::St::Joined) { server = false; return; }
    if (before == Policy::St::Joined && !rssi[p.pick()]) { p.lost(now); server = false; return; }
    if (p.checkOnly()) { internet[p.pick()] ? p.serverUp(now) : p.serverFailed(now); return; }
    if (p.useWifi() && !server) {
      if (internet[p.pick()]) { server = true; p.serverUp(now); } else p.serverFailed(now);
    }
    if (server && p.trialDue(now, lte)) {
      trials++;
      if (mobileWorks) { p.trialStart(now); server = false; } else p.trialFailed(now);
    }
  }
  void run(uint32_t s) { while (s--) second(); }
};

static void rules(uint32_t t0) {
  {  // mobile data works: the Wi-Fi radio is never touched
    World w(2, t0); w.rssi[0] = -50; w.mobileWorks = true;
    w.run(86400); CHECK(w.scans == 0 && w.joins == 0 && !w.p.useWifi());
  }
  {  // mobile lost at home: over the Wi-Fi within 90 s, still there an hour later
    World w(2, t0); w.rssi[0] = -70; w.rssi[1] = -50; w.mobileWorks = true;
    w.run(600); w.mobileWorks = false;
    w.run(50); CHECK(!w.server && w.scans == 0);
    w.run(40); CHECK(w.server && w.p.pick() == 1 && w.p.result(1) == NetState::Ok);
    w.run(3600); CHECK(w.server && w.joins == 1 && w.trials == 2);
    // it comes back: tried within the hour, Wi-Fi left after it held for a minute
    w.mobileWorks = true;
    w.run(3700); CHECK(w.mobile && w.p.state() == Policy::St::Idle && !w.p.useWifi());
    const int s = w.scans; w.run(3600); CHECK(w.scans == s);
  }
  {  // on 2G a working Wi-Fi is not given up
    World w(1, t0); w.rssi[0] = -60; w.lte = false; w.run(120); CHECK(w.server);
    w.mobileWorks = true; w.run(7200); CHECK(w.server && w.trials == 0);
    w.rssi[0] = 0; w.run(5); CHECK(w.mobile);  // drives away: mobile data at once
  }
  {  // mobile data works for half a minute only: back on the Wi-Fi at once, no new scan
    World w(1, t0); w.rssi[0] = -60; w.run(200); CHECK(w.server);
    w.mobileWorks = true; while (!w.mobile) w.second();
    w.run(30); CHECK(w.p.state() == Policy::St::Joined && !w.p.useWifi());
    const int s = w.scans; w.mobileWorks = false; w.run(3); CHECK(w.server && w.scans == s);
  }
  {  // wrong password: known as such, tried ever more rarely, the other network is used
    World w(2, t0); w.rssi[0] = -40; w.rssi[1] = -70; w.rightPsk[0] = false;
    w.run(180); CHECK(w.p.result(0) == NetState::Password && w.server && w.p.pick() == 1);
    World x(1, t0); x.rssi[0] = -40; x.rightPsk[0] = false;
    x.run(86400); CHECK(x.joins >= 40 && x.joins <= 60);
  }
  {  // Wi-Fi without internet: left alone after three tries, so mobile data gets its chance
    World w(1, t0); w.rssi[0] = -40; w.internet[0] = false;
    w.run(100); CHECK(w.p.result(0) == NetState::NoInternet && !w.p.useWifi());
    w.internet[0] = true; w.run(200); CHECK(w.server && w.p.result(0) == NetState::Ok);
  }
  {  // too weak or not there: only scans, with growing pauses; battery much rarer
    World w(1, t0); w.rssi[0] = -90; w.run(86400); CHECK(w.joins == 0 && w.scans > 250 && w.scans < 320);
    World d(1, t0); d.driving = true; d.run(3600); CHECK(d.scans > 50 && d.scans < 70);
    d.rssi[0] = -50; d.run(70); CHECK(d.server);  // hotspot switched on in the car
    World b(1, t0); b.battery = true; b.run(86400); CHECK(b.scans > 80 && b.scans < 100);
  }
  {  // not allowed (off, other owner, update running): radio off at once, back when allowed
    World w(1, t0); w.rssi[0] = -50; w.run(120); CHECK(w.server);
    w.allowed = false; w.run(1); CHECK(w.p.state() == Policy::St::Idle && !w.p.useWifi());
    w.run(600); const int s = w.scans; w.allowed = true; w.run(20); CHECK(w.scans == s + 1 && w.server);
    World b(1, t0); b.rssi[0] = -50; b.busy = true; b.run(900); CHECK(b.scans == 0);
  }
  {  // settings saved while mobile data works: every network is checked, then radio off
    World w(4, t0); w.mobileWorks = true; w.run(30);
    w.rssi[0] = -50; w.rssi[1] = -60; w.rightPsk[1] = false; w.rssi[2] = -70; w.internet[2] = false;
    w.p.networks(4, w.now); w.p.test(w.now); CHECK(w.p.testing());
    w.run(75);
    CHECK(w.p.result(0) == NetState::Ok && w.p.result(1) == NetState::Password);
    CHECK(w.p.result(2) == NetState::NoInternet && w.p.result(3) == NetState::Unseen);
    CHECK(!w.p.testing() && w.p.state() == Policy::St::Idle && w.mobile);
    const int s = w.scans; w.run(3600); CHECK(w.scans == s);
  }
  {  // checked while the Wi-Fi is the way to the server: it stays connected
    World w(1, t0); w.rssi[0] = -50; w.run(120); CHECK(w.server);
    const int j = w.joins; w.p.test(w.now); w.run(120); CHECK(w.server && w.joins == j && !w.p.testing());
    // the network in use is removed
    w.p.networks(0, w.now); w.run(1); CHECK(w.p.state() == Policy::St::Idle && !w.p.useWifi());
  }
  {  // driver never answers: scan and join time out by themselves
    Policy p; p.begin(t0); p.networks(1, t0); uint32_t n = t0 + AFTER_MS + 1000;
    CHECK(p.step({n, true, false, false, false, false}) && p.state() == Policy::St::Scanning);
    CHECK(!p.step({n + SCAN_MS + 1, true, false, false, false, false}) && p.state() == Policy::St::Idle);
    n += 60000; CHECK(p.step({n, true, false, false, false, false}));
    int r[MAX_NETS] = {-50}; p.scanned(n, r); CHECK(p.state() == Policy::St::Joining);
    p.step({n + JOIN_MS + 1, true, false, false, false, false});
    CHECK(p.state() == Policy::St::Idle && p.result(0) == NetState::Failed);
    p.joined(n); p.serverUp(n); p.serverFailed(n); p.lost(n); p.scanned(n, r);  // late events change nothing
    CHECK(p.state() == Policy::St::Idle && p.result(0) == NetState::Failed);
  }
}

int main() {
  settings();
  rules(1000);
  rules(0xFFFFFFFFu - 300000u);  // millis() wraps during the test
  printf("uplink: %d checks, %d failed\n", checks, fails);
  return fails ? 1 : 0;
}
