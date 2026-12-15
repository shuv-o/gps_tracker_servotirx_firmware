#include "drivers/led_logic.h"

namespace ledlogic {

Code choose(const Inputs& in) {
  // device-level conditions first: they matter more than connectivity
  if (in.ota) return Code::Ota;
  if (in.safeMode) return Code::SafeMode;
  if (in.immob == 2) return Code::ImmobOn;
  if (in.immob == 1) return Code::ImmobPending;
  if (in.booting) return Code::Boot;
  // operator intercepts data (captive portal): reported by the connectivity probe in any phase
  if (in.blockedHttp) return Code::DataBlocked;
  if (in.net != Net::Online) {
    if (in.net == Net::Sim && in.netPhaseMs >= SIM_PROBLEM_MS) return Code::SimProblem;
    if (in.net == Net::Recover || in.net == Net::Off || in.recoveryLevel >= 2) return Code::NetRecover;
    if (in.net == Net::Attach) return Code::NetAttach;
    return Code::NetSearch;
  }
  if (!in.mqttConnected)
    return in.mqttFailStreak >= SERVER_REFUSED_STREAK ? Code::ServerRefused : Code::ServerConnecting;
  if (!in.paired) return Code::Unpaired;
  if (in.parked) return Code::Parked;
  if (in.pos == Pos::Gnss) return Code::OnlineFix;
  if (in.pos == Pos::Network) return Code::OnlineNetPos;
  return Code::OnlineNoFix;
}

static constexpr uint8_t RED[3] = {255, 0, 0}, YEL[3] = {255, 110, 0}, GRN[3] = {0, 255, 0},
                         CYA[3] = {0, 190, 255}, BLU[3] = {0, 0, 255}, PUR[3] = {170, 0, 255},
                         WHT[3] = {255, 255, 255};

static Look mk(const uint8_t* c, Shape s, uint8_t n = 0) { return Look{c[0], c[1], c[2], s, n}; }

Look look(Code c) {
  switch (c) {
    case Code::Boot:             return mk(WHT, Shape::Solid);
    case Code::Ota:              return mk(PUR, Shape::Fast);
    case Code::SafeMode:         return mk(RED, Shape::Blink, 3);
    case Code::ImmobOn:          return mk(RED, Shape::Solid);
    case Code::ImmobPending:     return mk(RED, Shape::Slow);
    case Code::SimProblem:       return mk(RED, Shape::Blink, 1);
    case Code::ServerRefused:    return mk(RED, Shape::Blink, 2);
    case Code::NetSearch:        return mk(YEL, Shape::Blink, 1);
    case Code::NetAttach:        return mk(YEL, Shape::Blink, 2);
    case Code::DataBlocked:      return mk(YEL, Shape::Blink, 3);
    case Code::NetRecover:       return mk(YEL, Shape::Solid);
    case Code::ServerConnecting: return mk(CYA, Shape::Blink, 1);
    case Code::Unpaired:         return mk(BLU, Shape::Slow);
    case Code::Parked:           return mk(GRN, Shape::Beacon);
    case Code::OnlineFix:        return mk(GRN, Shape::Solid);
    case Code::OnlineNetPos:     return mk(GRN, Shape::Blink, 2);
    case Code::OnlineNoFix:      return mk(GRN, Shape::Blink, 1);
    default:                     return mk(WHT, Shape::Solid);
  }
}

bool lit(const Look& l, uint32_t t) {
  switch (l.shape) {
    case Shape::Solid:  return true;
    case Shape::Slow:   return t % 20 < 10;  // 1 s on, 1 s off
    case Shape::Fast:   return t % 2 == 0;   // 5 Hz
    case Shape::Beacon: return t % BEACON_FRAME < 2;  // 200 ms every 5 s
    case Shape::Blink: {
      // N flashes of 200 ms with 300 ms gaps, then dark for the rest of the 4 s frame
      const uint32_t f = t % BLINK_FRAME;
      return f / 5 < l.count && f % 5 < 2;
    }
  }
  return false;
}

static uint8_t scale(uint8_t v, uint8_t bright) {
  if (!v || !bright) return 0;
  const uint32_t s = (uint32_t)v * bright / 255;
  return s ? (uint8_t)s : 1;
}

void render(Code c, uint32_t t, uint8_t bright, uint8_t& r, uint8_t& g, uint8_t& b) {
  const Look l = look(c);
  const bool on = lit(l, t);
  // boot: dim white so it does not look like "online"
  const uint8_t br = c == Code::Boot ? (uint8_t)(bright / 4 ? bright / 4 : (bright ? 1 : 0)) : bright;
  r = on ? scale(l.r, br) : 0;
  g = on ? scale(l.g, br) : 0;
  b = on ? scale(l.b, br) : 0;
}

void lampTest(uint32_t t, uint8_t bright, uint8_t& r, uint8_t& g, uint8_t& b) {
  const uint8_t* seq[4] = {RED, GRN, BLU, WHT};
  const uint8_t* c = seq[(t / 3) % 4];
  r = scale(c[0], bright);
  g = scale(c[1], bright);
  b = scale(c[2], bright);
}

struct Text {
  const char* name;
  const char* pattern;
  const char* meaning;
};

static const Text TEXT[(int)Code::Count] = {
    {"boot", "white dim", "starting up"},
    {"ota", "purple fast flashing", "installing a firmware update - keep the power connected"},
    {"safe_mode", "red 3 blinks", "safe mode after repeated crashes - contact service"},
    {"immob_on", "red solid", "immobilizer engaged - the engine cannot start"},
    {"immob_pending", "red slow blink", "immobilizer requested - engages when the vehicle stands still"},
    {"sim_problem", "red 1 blink", "SIM card missing, locked or not accepted"},
    {"data_blocked", "yellow 3 blinks", "operator blocks mobile data - recharge / activate the SIM data package"},
    {"net_recover", "yellow solid", "no mobile network, recovering - data is stored and sent later"},
    {"net_search", "yellow 1 blink", "searching for the mobile network"},
    {"net_attach", "yellow 2 blinks", "network found, opening the data connection"},
    {"server_refused", "red 2 blinks", "server keeps refusing the login - check device password / account status"},
    {"server_connecting", "cyan 1 blink", "mobile data up, connecting to the server"},
    {"unpaired", "blue slow blink", "online - not added to an account yet (scan the QR code)"},
    {"parked", "green flash every 5 s", "online, vehicle parked (power saving)"},
    {"online_fix", "green solid", "online with a GPS fix - all good"},
    {"online_net_pos", "green 2 blinks", "online, no GPS - position from mobile / Wi-Fi network"},
    {"online_no_fix", "green 1 blink", "online, searching for GPS satellites"},
};

NetLed netLed(bool modemOn, bool asleep, Net net, bool gsm, bool dataUp) {
  if (!modemOn || asleep || net == Net::Off) return NetLed::Off;
  if (net != Net::Attach && net != Net::Online) return NetLed::Search;  // incl. SIM, recovery
  if (!gsm) return NetLed::Data;                                        // LTE: 200/200 ms
  return dataUp ? NetLed::Data : NetLed::Reg;
}

const char* netLedName(NetLed n) {
  switch (n) {
    case NetLed::Off:    return "off";
    case NetLed::Search: return "search";
    case NetLed::Reg:    return "reg";
    case NetLed::Data:   return "data";
  }
  return "off";
}

LedState triggerKey(const LedState& s) {
  LedState k = s;
  if (k.st == Code::Parked || k.st == Code::OnlineNetPos || k.st == Code::OnlineNoFix ||
      k.st == Code::OnlineFix) {
    // all "online, in an account" patterns are one key: parked <-> any online_* would time
    // the ignition, and online_fix <-> online_no_fix right after parking would do the
    // same. They travel with the next other change or the next health report.
    k.st = Code::OnlineFix;
  }
  if (k.modem && k.net == NetLed::Off) k.net = NetLed::Data;  // asleep while parked
  return k;
}

bool ReportGate::due(const LedState& cur, uint32_t now) {
  const LedState k = triggerKey(cur);
  if (haveSent && k == lastKey) { havePending = false; return false; }
  if (!havePending || !(k == pendingKey)) {
    havePending = true;
    pendingKey = k;
    pendingSince = now;
    return false;
  }
  if (now - pendingSince < HOLD_MS) return false;
  return !haveSent || now - lastSentMs >= MIN_GAP_MS;
}

void ReportGate::sent(const LedState& cur, uint32_t now) {
  haveSent = true;
  havePending = false;
  lastKey = triggerKey(cur);
  lastSentMs = now;
}

const char* name(Code c) { return c < Code::Count ? TEXT[(int)c].name : "?"; }
const char* pattern(Code c) { return c < Code::Count ? TEXT[(int)c].pattern : "?"; }
const char* meaning(Code c) { return c < Code::Count ? TEXT[(int)c].meaning : "?"; }

}  // namespace ledlogic
