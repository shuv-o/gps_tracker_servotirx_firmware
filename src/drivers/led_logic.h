#pragma once
// Status LED language - pure logic, no Arduino (host test: test/led_host).
//
// One RGB LED (GPIO21, drivers/status_led) tells the installer / driver what the tracker is
// doing without a laptop. Colour = category, rhythm = detail:
//   red    = needs attention (device, SIM, server login, immobilizer)
//   yellow = mobile network / operator (temporary - data is kept and sent later)
//   cyan   = connecting to the Servotrix server
//   blue   = online, not added to an account yet (scan the QR code)
//   green  = working
//   purple = firmware update
//   white  = starting (power-on lamp test R-G-B-W, then dim white)
// Rhythms: solid | blink N (N short flashes, then a pause; 4 s frame) | slow (1 s on/off)
// | fast (5 Hz) | beacon (one short flash every 5 s - parked, saves the car battery).
// The highest-priority condition wins (order of choose()). User manual: docs/STATUS_LED.md.
#include <stdint.h>

namespace ledlogic {

enum class Code : uint8_t {
  Boot,
  Ota,
  SafeMode,
  ImmobOn,
  ImmobPending,
  SimProblem,
  DataBlocked,
  NetRecover,
  NetSearch,
  NetAttach,
  ServerRefused,
  ServerConnecting,
  Unpaired,
  Parked,
  OnlineFix,
  OnlineNetPos,
  OnlineNoFix,
  Count
};

enum class Net : uint8_t { Starting, Sim, Searching, Attach, Online, Recover, Off };
enum class Pos : uint8_t { None, Gnss, Network };  // Network = cell / Wi-Fi / LBS estimate

struct Inputs {
  bool booting = false;          // until the first state update after power-on
  bool ota = false;
  bool safeMode = false;
  uint8_t immob = 0;             // 0 off / not fitted, 1 pending, 2 engaged
  Net net = Net::Starting;
  uint32_t netPhaseMs = 0;       // time in the current network phase
  uint8_t recoveryLevel = 0;     // cellular recovery ladder 0..5
  uint16_t blockedHttp = 0;      // operator captive portal (no data package)
  bool mqttConnected = false;
  uint32_t mqttFailStreak = 0;   // failed CONNECTs in a row
  bool paired = false;           // E2EE: added to an account
  bool parked = false;
  Pos pos = Pos::None;
};

enum class Shape : uint8_t { Solid, Blink, Slow, Fast, Beacon };

struct Look {
  uint8_t r, g, b;  // full-scale colour (scaled by brightness)
  Shape shape;
  uint8_t count;    // Blink: number of flashes per frame
};

// SIM missing / locked if the modem stays in the SIM phase this long.
constexpr uint32_t SIM_PROBLEM_MS = 20000;
// Failed server logins in a row before "server refused" (wrong password, device disabled).
constexpr uint32_t SERVER_REFUSED_STREAK = 3;
constexpr uint8_t TICK_MS = 100;       // led::tick() period
constexpr uint8_t BLINK_FRAME = 40;    // 4 s
constexpr uint8_t BEACON_FRAME = 50;   // 5 s
constexpr uint8_t LAMP_TEST_TICKS = 12;

Code choose(const Inputs& in);
Look look(Code c);
// LED on at tick `t` (100 ms ticks since the pattern started)?
bool lit(const Look& l, uint32_t t);
// Colour actually written at tick `t` with brightness 0..255 (0 = LED off, stealth).
void render(Code c, uint32_t t, uint8_t bright, uint8_t& r, uint8_t& g, uint8_t& b);
// Power-on lamp test frame (t < LAMP_TEST_TICKS): red, green, blue, white.
void lampTest(uint32_t t, uint8_t bright, uint8_t& r, uint8_t& g, uint8_t& b);
const char* name(Code c);     // stable id, e.g. "online_fix" (health "led", portal)

// ---- the two modem LEDs + live reporting (MQTT `led`, docs/MQTT_PROTOCOL.md, since 1.1.17)
// The board has three LEDs (Nabil-V0.3, stack 4): this RGB status LED, the modem's red
// STATUS LED (on = modem powered, same signal as GPIO8) and its green NET LED (NETLIGHT,
// not wired to the ESP32). The NET LED is reproduced with SIMCom's NETLIGHT rules (A7672X
// hardware design): off = modem off / asleep, always on = searching, 800/800 ms = 2G
// registered, 200/200 ms = LTE registered or 2G data.
enum class NetLed : uint8_t { Off, Search, Reg, Data };
NetLed netLed(bool modemOn, bool asleep, Net net, bool gsm, bool dataUp);
const char* netLedName(NetLed n);  // "off" "search" "reg" "data"

struct LedState {
  Code st = Code::Boot;  // status LED pattern WITHOUT the immobilizer (led::opsCode)
  uint8_t bright = 0;    // led_bright, 0 = status LED switched off
  bool modem = false;    // red STATUS LED
  NetLed net = NetLed::Off;
  bool operator==(const LedState& o) const {
    return st == o.st && bright == o.bright && modem == o.modem && net == o.net;
  }
};

// The part of a state that may trigger a live report. Parking / driving must not be
// timed by the server (E2EE-class): `parked` and the online_* GPS variants are one key, and the NET LED going
// dark while the modem is powered (it sleeps only when parked) counts as registered.
LedState triggerKey(const LedState& s);

// Decides when the live `led` message goes out: on a change of triggerKey() that has held
// for HOLD_MS, at most every MIN_GAP_MS. due() is polled ~1 Hz; after sending, sent().
struct ReportGate {
  static constexpr uint32_t HOLD_MS = 1000, MIN_GAP_MS = 3000;
  bool haveSent = false, havePending = false;
  LedState lastKey, pendingKey;
  uint32_t pendingSince = 0, lastSentMs = 0;
  bool due(const LedState& cur, uint32_t now);
  void sent(const LedState& cur, uint32_t now);
  void reset() { haveSent = havePending = false; }  // new MQTT session: report once again
};
const char* pattern(Code c);  // "green solid"
const char* meaning(Code c);  // plain-language meaning (console `led`)

}  // namespace ledlogic
