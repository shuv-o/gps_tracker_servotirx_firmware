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

static void tryAndSeen() {
  Config c; std::string e; Net n = {};
  auto t = [&](const char* j) { e.clear(); return parseTry(j, strlen(j), c, n, e); };
  CHECK(t(R"({"v":1,"ssid":"Home","psk":"secret-12"})") && !strcmp(n.ssid, "Home") && !strcmp(n.psk, "secret-12"));
  CHECK(addNet(c, n, "org-1") == 0 && c.set && c.on && c.n == 1 && !strcmp(c.org, "org-1"));
  for (const char* bad : {"", "[]", R"({"ssid":"Home"})", R"({"ssid":"","psk":"secret-12"})", R"({"ssid":"A","psk":"short"})",
                          R"({"v":2,"ssid":"A","psk":"secret-12"})", R"({"ssid":"A","psk":"secret-12","on":true})",
                          R"({"ssid":"A\u0000B","psk":"secret-12"})"})
    CHECK(!t(bad) && !e.empty() && e.find("secret") == std::string::npos);
  for (const char* s : {"2", "3", "4", "5"}) { snprintf(n.ssid, sizeof n.ssid, "%s", s); addNet(c, n, "org-1"); }
  CHECK(c.n == 5 && !t(R"({"ssid":"6","psk":"secret-12"})") && e == "at most 5 networks");
  CHECK(t(R"({"ssid":"3","psk":"new-secret"})") && addNet(c, n, "org-1") == 2 && c.n == 5 && !strcmp(c.nets[2].psk, "new-secret"));
  CHECK(addNet(c, n, "org-2") == 0 && c.n == 1 && !strcmp(c.org, "org-2"));  // nothing of the last owner

  Seen l[MAX_SEEN]; size_t k = 0;
  addSeen(l, k, "far", -80, Kind::Psk); addSeen(l, k, "cafe", -30, Kind::Open); addSeen(l, k, "near", -40, Kind::Psk);
  addSeen(l, k, "far", -50, Kind::Psk); addSeen(l, k, "near", -20, Kind::Open); addSeen(l, k, "near", -70, Kind::Psk);
  for (const char* bad : {"", "\xff\xfe", "a\x01", "\xe0\xa6", "\xed\xa0\x80"}) addSeen(l, k, bad, -10, Kind::Psk);
  CHECK(k == 3 && !strcmp(l[0].ssid, "near") && l[0].rssi == -40 && !strcmp(l[1].ssid, "far") && l[1].rssi == -50);
  std::string j; seenJson(l, k, j);
  CHECK(j == R"([{"ssid":"near","rssi":-40},{"ssid":"far","rssi":-50},{"ssid":"cafe","rssi":-30,"no":"open"}])");
  char name[SSID_CAP]; memset(name, '"', 32); name[32] = 0;
  for (int i = 0; i < 60; i++) { name[0] = (char)('A' + i % 26); name[1] = (char)('A' + i / 26); addSeen(l, k, name, -90 + i, Kind::Psk); }
  j.clear(); seenJson(l, k, j); CHECK(k == MAX_SEEN && l[0].rssi == -31 && j.size() < 4000);  // fits a command answer
}

struct World {
  Policy p;
  uint32_t now;
  int rssi[SLOTS] = {};
  bool rightPsk[SLOTS] = {true, true, true, true, true, true};
  bool internet[SLOTS] = {true, true, true, true, true, true};
  bool mobileWorks = false, mobile = false, lte = true, driving = false, battery = false, allowed = true, busy = false;
  int scans = 0, joins = 0, trials = 0;
  size_t slot = 0, slotN = 1;  // where uplink.cpp saves a network that works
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
    if (p.step({now, allowed, mobile, busy, driving, battery, true})) { scans++; scanDone = now + 3000; }
    if (p.state() == Policy::St::Scanning && passed(now, scanDone)) {
      p.scanned(now, rssi);
      if (p.state() == Policy::St::Joining) { joins++; joinDone = now + 4000; }
    }
    if (p.state() == Policy::St::Joining && passed(now, joinDone)) {
      if (rightPsk[p.pick()]) p.joined(now); else p.joinFailed(now, true);
    }
    if (p.state() != Policy::St::Joined) { server = false; return; }
    if (before == Policy::St::Joined && !rssi[p.pick()]) { p.lost(now); server = false; return; }
    if (p.tryJoined() && internet[CAND]) { p.tryOk(now, slot, slotN); std::swap(rssi[slot], rssi[CAND]); return; }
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
  {  // tried while mobile data works: it reaches the server, then the radio goes off again
    World w(1, t0); w.mobileWorks = true; w.run(30); w.slot = 1; w.slotN = 2;
    w.rssi[CAND] = -60; w.p.tryNew(w.now); CHECK(w.p.trying());
    w.run(60); CHECK(!w.p.trying() && w.p.result(CAND) == NetState::Ok && w.p.result(1) == NetState::Ok);
    CHECK(w.mobile && w.p.state() == Policy::St::Idle && w.p.result(0) == NetState::New);
  }
  {  // each way to fail is told apart, nothing is left behind, no endless tries
    const struct { int rssi; bool psk, net; NetState st; } C[] = {
        {0, true, true, NetState::Unseen}, {-90, true, true, NetState::Unseen},
        {-50, false, true, NetState::Password}, {-50, true, false, NetState::NoInternet}};
    for (const auto& c : C) {
      World w(0, t0); w.mobileWorks = true; w.run(5);
      w.rssi[CAND] = c.rssi; w.rightPsk[CAND] = c.psk; w.internet[CAND] = c.net;
      w.p.tryNew(w.now); w.run(60);
      CHECK(!w.p.trying() && w.p.result(CAND) == c.st && w.p.state() == Policy::St::Idle);
      const int s = w.scans; w.run(3600); CHECK(w.scans == s);
    }
  }
  {  // tried while a saved Wi-Fi is the way to the server: never the way itself before it is
     // saved; a wrong password brings the tracker back over the saved one
    World w(1, t0); w.rssi[0] = -60; w.run(120); CHECK(w.server);
    w.rssi[CAND] = -50; w.rightPsk[CAND] = false; w.p.tryNew(w.now);
    w.run(2); CHECK(w.server);  // the answer still goes out
    w.run(60); CHECK(w.p.result(CAND) == NetState::Password && w.server && w.p.pick() == 0);
    w.rightPsk[CAND] = true; w.slot = 1; w.slotN = 2; w.p.tryNew(w.now);
    for (int i = 0; i < 60; i++) { w.second(); CHECK(!(w.p.useWifi() && w.p.pick() == CAND)); }
    CHECK(w.server && w.p.pick() == 1);  // works: stays on it
  }
  {  // no mobile data, nothing saved yet (new owner at home): becomes the way at once
    World w(0, t0); w.allowed = false; w.run(300); w.rssi[CAND] = -50; w.p.tryNew(w.now);
    for (int i = 0; i < 60 && w.p.trying(); i++) w.second();
    w.allowed = true; w.run(3); CHECK(w.server && w.p.pick() == 0);
  }
  {  // released, replaced or cancelled in between
    Policy p; p.begin(t0); p.tryNew(t0); uint32_t n = t0 + TRY_DELAY_MS;
    p.step({n, false, true, false, false, false, true}); n += 1000;
    CHECK(p.step({n, false, true, false, false, false, true}));
    int r[SLOTS] = {}; r[CAND] = -50; p.scanned(n, r); p.joined(n); CHECK(p.tryJoined() && p.checkOnly());
    p.tryNew(n); CHECK(p.trying() && !p.tryJoined() && p.state() == Policy::St::Idle);
    p.tryOk(n, 0, 1); CHECK(p.trying());  // a late result of the one before
    CHECK(!p.step({n, false, true, false, false, false, false}) && !p.trying() && p.result(CAND) == NetState::Failed);
    p.tryNew(n); p.networks(0, n); CHECK(!p.trying());
    p.tryNew(n); p.step({n + TRY_DELAY_MS, false, true, true, false, false, true});  // radio never free
    p.step({n + TRY_MS, false, true, true, false, false, true}); CHECK(!p.trying() && p.result(CAND) == NetState::Failed);
  }
  {  // driver never answers: scan and join time out by themselves
    Policy p; p.begin(t0); p.networks(1, t0); uint32_t n = t0 + AFTER_MS + 1000;
    CHECK(p.step({n, true, false, false, false, false, false}) && p.state() == Policy::St::Scanning);
    CHECK(!p.step({n + SCAN_MS + 1, true, false, false, false, false, false}) && p.state() == Policy::St::Idle);
    n += 60000; CHECK(p.step({n, true, false, false, false, false, false}));
    int r[SLOTS] = {-50}; p.scanned(n, r); CHECK(p.state() == Policy::St::Joining);
    p.step({n + JOIN_MS + 1, true, false, false, false, false, false});
    CHECK(p.state() == Policy::St::Idle && p.result(0) == NetState::Failed);
    p.joined(n); p.serverUp(n); p.serverFailed(n); p.lost(n); p.scanned(n, r);  // late events change nothing
    CHECK(p.state() == Policy::St::Idle && p.result(0) == NetState::Failed);
  }
}

int main() {
  settings();
  tryAndSeen();
  rules(1000);
  rules(0xFFFFFFFFu - 300000u);  // millis() wraps during the test
  printf("uplink: %d checks, %d failed\n", checks, fails);
  return fails ? 1 : 0;
}
