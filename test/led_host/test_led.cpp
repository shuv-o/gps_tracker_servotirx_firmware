// Host test: status LED language (src/drivers/led_logic.h).
#include <cstdio>
#include <cstring>
#include <set>
#include <string>
#include "drivers/led_logic.h"

using namespace ledlogic;
static int g_fail = 0, g_pass = 0;
#define CHECK(c, msg)                                   \
  do {                                                  \
    if (c) g_pass++;                                    \
    else { g_fail++; std::printf("FAIL %s (line %d)\n", msg, __LINE__); } \
  } while (0)

static Inputs online() {
  Inputs in;
  in.net = Net::Online;
  in.mqttConnected = true;
  in.paired = true;
  in.pos = Pos::Gnss;
  return in;
}

static int flashes(Code c, uint32_t from, uint32_t ticks) {
  Look l = look(c);
  int n = 0;
  bool prev = false;
  for (uint32_t t = from; t < from + ticks; t++) {
    bool on = lit(l, t);
    if (on && !prev) n++;
    prev = on;
  }
  return n;
}

int main() {
  // ---- priorities
  Inputs in = online();
  CHECK(choose(in) == Code::OnlineFix, "all good = green solid");
  in.pos = Pos::Network;
  CHECK(choose(in) == Code::OnlineNetPos, "network position");
  in.pos = Pos::None;
  CHECK(choose(in) == Code::OnlineNoFix, "no position");
  in.parked = true;
  CHECK(choose(in) == Code::Parked, "parked beacon wins over fix state");
  in.paired = false;
  CHECK(choose(in) == Code::Unpaired, "unpaired wins over parked (installer must see it)");
  in.mqttConnected = false;
  CHECK(choose(in) == Code::ServerConnecting, "connecting");
  in.mqttFailStreak = SERVER_REFUSED_STREAK - 1;
  CHECK(choose(in) == Code::ServerConnecting, "a few failures are still 'connecting'");
  in.mqttFailStreak = SERVER_REFUSED_STREAK;
  CHECK(choose(in) == Code::ServerRefused, "refused after the streak");

  in = Inputs{};
  in.net = Net::Sim;
  in.netPhaseMs = SIM_PROBLEM_MS - 1;
  CHECK(choose(in) == Code::NetSearch, "SIM phase briefly = starting");
  in.netPhaseMs = SIM_PROBLEM_MS;
  CHECK(choose(in) == Code::SimProblem, "stuck in SIM phase = SIM problem");
  in.net = Net::Searching;
  CHECK(choose(in) == Code::NetSearch, "searching");
  in.net = Net::Attach;
  CHECK(choose(in) == Code::NetAttach, "attach");
  in.recoveryLevel = 2;
  CHECK(choose(in) == Code::NetRecover, "recovery ladder = yellow solid");
  in.recoveryLevel = 0;
  in.net = Net::Recover;
  CHECK(choose(in) == Code::NetRecover, "recover phase");
  in.net = Net::Off;
  CHECK(choose(in) == Code::NetRecover, "modem off");

  in = online();
  in.blockedHttp = 302;
  CHECK(choose(in) == Code::DataBlocked, "operator captive portal while 'online'");
  in.immob = 1;
  CHECK(choose(in) == Code::ImmobPending, "immobilizer pending wins over network");
  in.immob = 2;
  CHECK(choose(in) == Code::ImmobOn, "immobilizer engaged");
  in.safeMode = true;
  CHECK(choose(in) == Code::SafeMode, "safe mode wins over immobilizer");
  in.ota = true;
  CHECK(choose(in) == Code::Ota, "OTA wins over everything");
  in = Inputs{};
  in.booting = true;
  CHECK(choose(in) == Code::Boot, "boot");

  // ---- every code: distinct look, texts present, stable unique names
  std::set<std::string> looks, names;
  for (int i = 0; i < (int)Code::Count; i++) {
    Code c = (Code)i;
    Look l = look(c);
    char k[48];
    std::snprintf(k, sizeof k, "%d,%d,%d/%d/%d", l.r, l.g, l.b, (int)l.shape, l.count);
    looks.insert(k);
    names.insert(name(c));
    CHECK(std::strlen(meaning(c)) > 5 && std::strlen(pattern(c)) > 3 && name(c)[0] != '?', "texts");
  }
  CHECK(looks.size() == (size_t)Code::Count, "every code looks different");
  CHECK(names.size() == (size_t)Code::Count, "names unique");
  CHECK(!std::strcmp(name(Code::OnlineFix), "online_fix") && !std::strcmp(name(Code::DataBlocked), "data_blocked"),
        "stable names (portal maps them)");

  // ---- rhythms (100 ms ticks)
  CHECK(flashes(Code::SimProblem, 0, BLINK_FRAME) == 1, "1 blink per frame");
  CHECK(flashes(Code::ServerRefused, 0, BLINK_FRAME) == 2, "2 blinks");
  CHECK(flashes(Code::SafeMode, 0, BLINK_FRAME) == 3, "3 blinks");
  CHECK(flashes(Code::SafeMode, 0, BLINK_FRAME * 3) == 9, "repeats every frame");
  CHECK(lit(look(Code::SafeMode), 0) && !lit(look(Code::SafeMode), 2) && !lit(look(Code::SafeMode), BLINK_FRAME - 1),
        "first flash at once, dark pause at the end of the frame");
  CHECK(flashes(Code::Parked, 0, BEACON_FRAME * 2) == 2, "beacon once per 5 s");
  int onTicks = 0;
  for (uint32_t t = 0; t < BEACON_FRAME; t++) onTicks += lit(look(Code::Parked), t);
  CHECK(onTicks == 2, "beacon is short (power saving)");
  CHECK(flashes(Code::Ota, 0, 10) == 5, "fast = 5 Hz");
  CHECK(flashes(Code::ImmobPending, 0, 40) == 2, "slow = 1 s on/off");
  for (uint32_t t = 0; t < 100; t++) CHECK(lit(look(Code::OnlineFix), t), "solid");

  // ---- rendering / brightness
  uint8_t r, g, b;
  render(Code::OnlineFix, 0, 255, r, g, b);
  CHECK(r == 0 && g == 255 && b == 0, "full green");
  render(Code::OnlineFix, 0, 40, r, g, b);
  CHECK(g == 40 && r == 0, "scaled");
  render(Code::DataBlocked, 0, 2, r, g, b);
  CHECK(r >= 1 && g >= 1, "dim colours keep their hue (no channel rounds to 0)");
  render(Code::OnlineFix, 0, 0, r, g, b);
  CHECK(r == 0 && g == 0 && b == 0, "led_bright 0 = dark");
  render(Code::SimProblem, 3, 255, r, g, b);
  CHECK(r == 0 && g == 0 && b == 0, "off phase of a blink is dark");
  render(Code::Boot, 0, 40, r, g, b);
  CHECK(r == 10 && g == 10 && b == 10, "boot is dim white");
  lampTest(0, 255, r, g, b);
  CHECK(r == 255 && !g && !b, "lamp test red");
  lampTest(3, 255, r, g, b);
  CHECK(!r && g == 255 && !b, "lamp test green");
  lampTest(6, 255, r, g, b);
  CHECK(!r && !g && b == 255, "lamp test blue");
  lampTest(9, 255, r, g, b);
  CHECK(r == 255 && g == 255 && b == 255, "lamp test white");
  lampTest(0, 0, r, g, b);
  CHECK(!r && !g && !b, "hidden install: lamp test dark");

  // ---- modem NET LED (SIMCom NETLIGHT rules)
  CHECK(netLed(false, false, Net::Online, false, true) == NetLed::Off, "modem off: NET dark");
  CHECK(netLed(true, true, Net::Online, false, true) == NetLed::Off, "modem asleep: NET dark");
  CHECK(netLed(true, false, Net::Off, false, false) == NetLed::Off, "phase off: NET dark");
  CHECK(netLed(true, false, Net::Searching, false, false) == NetLed::Search, "searching: always on");
  CHECK(netLed(true, false, Net::Sim, false, false) == NetLed::Search, "SIM phase: always on");
  CHECK(netLed(true, false, Net::Recover, false, false) == NetLed::Search, "recovering: always on");
  CHECK(netLed(true, false, Net::Starting, false, false) == NetLed::Search, "starting: always on");
  CHECK(netLed(true, false, Net::Online, false, false) == NetLed::Data, "LTE registered: 200/200");
  CHECK(netLed(true, false, Net::Attach, false, false) == NetLed::Data, "LTE attach: 200/200");
  CHECK(netLed(true, false, Net::Attach, true, false) == NetLed::Reg, "2G registered: 800/800");
  CHECK(netLed(true, false, Net::Online, true, true) == NetLed::Data, "2G data: 200/200");
  CHECK(!strcmp(netLedName(NetLed::Off), "off") && !strcmp(netLedName(NetLed::Search), "search") &&
            !strcmp(netLedName(NetLed::Reg), "reg") && !strcmp(netLedName(NetLed::Data), "data"),
        "net LED ids");

  // ---- live report gate
  {
    auto st = [](Code c, bool modem = true, NetLed n = NetLed::Data, uint8_t br = 40) {
      LedState s;
      s.st = c;
      s.modem = modem;
      s.net = n;
      s.bright = br;
      return s;
    };
    ReportGate g;
    // first state after connect: reported once it held 1 s
    CHECK(!g.due(st(Code::ServerConnecting), 0), "first state: not before it held");
    CHECK(!g.due(st(Code::ServerConnecting), 500), "first state: 0.5 s is not enough");
    CHECK(g.due(st(Code::ServerConnecting), 1000), "first state: after 1 s");
    g.sent(st(Code::ServerConnecting), 1000);
    CHECK(!g.due(st(Code::ServerConnecting), 5000), "unchanged: nothing to send");
    // a flicker shorter than the hold time is never reported
    CHECK(!g.due(st(Code::NetSearch), 6000), "flicker start");
    CHECK(!g.due(st(Code::ServerConnecting), 6500), "flicker back: pending cleared");
    CHECK(!g.due(st(Code::ServerConnecting), 9000), "flicker never sent");
    // a real change: held 1 s, then sent
    CHECK(!g.due(st(Code::Unpaired), 10000), "change seen");
    CHECK(g.due(st(Code::Unpaired), 11000), "change held 1 s: send");
    g.sent(st(Code::Unpaired), 11000);
    // rate limit: next change held 1 s but within 3 s of the last send waits
    CHECK(!g.due(st(Code::OnlineFix), 11500), "next change seen");
    CHECK(!g.due(st(Code::OnlineFix), 12600), "held, but < 3 s since last send");
    CHECK(g.due(st(Code::OnlineFix), 14000), "3 s gap reached: send");
    g.sent(st(Code::OnlineFix), 14000);
    // privacy: parking / driving / GPS variants never trigger
    CHECK(!g.due(st(Code::Parked), 20000) && !g.due(st(Code::Parked), 30000), "parked does not trigger");
    CHECK(!g.due(st(Code::OnlineNoFix), 40000) && !g.due(st(Code::OnlineNoFix), 50000), "no-fix does not trigger");
    CHECK(!g.due(st(Code::OnlineNetPos), 60000) && !g.due(st(Code::OnlineNetPos), 70000), "net-pos does not trigger");
    CHECK(!g.due(st(Code::Parked, true, NetLed::Off), 80000) && !g.due(st(Code::Parked, true, NetLed::Off), 90000),
          "modem asleep (NET dark) does not trigger");
    // but the modem losing power does, and so do brightness and network changes
    CHECK(!g.due(st(Code::NetRecover, false, NetLed::Off), 100000), "modem off seen");
    CHECK(g.due(st(Code::NetRecover, false, NetLed::Off), 101000), "modem off: send");
    g.sent(st(Code::NetRecover, false, NetLed::Off), 101000);
    CHECK(!g.due(st(Code::NetRecover, false, NetLed::Off, 0), 110000), "brightness change seen");
    CHECK(g.due(st(Code::NetRecover, false, NetLed::Off, 0), 111000), "LED switched off: send");
    g.sent(st(Code::NetRecover, false, NetLed::Off, 0), 111000);
    // new MQTT session: the current state is reported again
    g.reset();
    CHECK(!g.due(st(Code::NetRecover, false, NetLed::Off, 0), 120000), "after reset: hold again");
    CHECK(g.due(st(Code::NetRecover, false, NetLed::Off, 0), 121000), "after reset: resend");
    // millis() wrap
    ReportGate w;
    CHECK(!w.due(st(Code::Unpaired), 0xFFFFFE00u), "wrap: seen");
    CHECK(w.due(st(Code::Unpaired), 0x00000300u), "wrap: held across the wrap");
  }

  std::printf("led: %d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
