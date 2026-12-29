#pragma once
// Network decisions - pure logic, no Arduino (host test: test/net_host).
//
// The modem has one radio: it is on 4G or on 2G, never on both. On 2G the tracker keeps
// looking for 4G by a short "probe" (4G only, PROBE_MS): connected there = it stays on 4G,
// otherwise back to 2G. Before 1.5.4 4G was only tried again while 2G was ONLINE: a tracker
// whose 2G died too searched 2G alone until it rebooted (6 h outages on 2026-12-24).
#include <stdint.h>
#include <initializer_list>

namespace netlogic {

// AT+CNMP values
enum class Mode : int { Auto = 2, Gsm = 13, Lte = 38 };

inline bool passed(uint32_t now, uint32_t t) { return (int32_t)(now - t) >= 0; }

constexpr uint32_t PROBE_MS = 150000;           // whole probe: search, attach, MQTT connected
constexpr uint32_t PROBE_REGISTER_MS = 45000;   // of that: finding a 4G cell
constexpr uint32_t FIRST_PROBE_S = 180;         // then 6, 12 min ... up to lte_retry_s
constexpr uint32_t BROKER_TRY_MS = 3600000;     // 2G although the internet check passed: 1/h

class RatPolicy {
 public:
  bool forced2G() const { return _forced; }
  bool probing() const { return _probing; }

  // What the modem should be set to. ratMode = config rat_mode (0 auto, 1 LTE, 2 GSM).
  Mode want(int ratMode) const {
    if (ratMode == 1) return Mode::Lte;
    if (ratMode == 2) return Mode::Gsm;
    return _probing ? Mode::Lte : _forced ? Mode::Gsm : Mode::Auto;
  }

  // 4G registers but data does not flow: use 2G.
  // `serverTrial`: 4G carries data and only our server does not answer - 2G is a mere attempt.
  void fallback(uint32_t now, uint32_t maxS, bool serverTrial = false) {
    _forced = true;
    _serverTrial = serverTrial;
    _probing = false;
    arm(now, maxS);
  }

  // On 2G only to try our server another way. When that fails too, the modem is not to blame:
  // back to all networks without a recovery step (before 1.8.7: L1, L2 on a working modem).
  bool serverTrial() const { return _forced && _serverTrial; }

  // 2G does not work either: never stay on it, let the modem search everything again.
  void giveUp2G() {
    _forced = false;
    _serverTrial = false;
    _probing = false;
    _armed = false;
  }

  // Online: is a 4G probe due? Also when the modem chose 2G by itself (no 4G there earlier).
  bool probeDue(uint32_t now, bool onGsm, uint32_t maxS) {
    if (!onGsm) { _armed = false; return false; }
    if (_probing) return false;
    if (!_armed) arm(now, maxS);
    return passed(now, _next);
  }

  void startProbe(uint32_t now) {
    _probing = true;
    _end = now + PROBE_MS;
    if (_tries < 8) _tries++;
  }
  bool probeExpired(uint32_t now) const { return _probing && passed(now, _end); }
  void probeFailed(uint32_t now, uint32_t maxS) {  // back to what it was before
    _probing = false;
    arm(now, maxS);
  }
  void probeWon() {
    _probing = _forced = _armed = _serverTrial = false;
  }
  // 4G held for minutes: the next fallback starts with short waits again.
  void lteStable() { _tries = 0; }

  static uint32_t waitS(uint8_t tries, uint32_t maxS) {
    uint32_t s = FIRST_PROBE_S << (tries < 8 ? tries : 8);
    return s < maxS ? s : maxS;
  }

 private:
  void arm(uint32_t now, uint32_t maxS) {
    _armed = true;
    _next = now + waitS(_tries, maxS) * 1000u;
  }
  bool _forced = false, _probing = false, _armed = false, _serverTrial = false;
  uint8_t _tries = 0;
  uint32_t _next = 0, _end = 0;
};

// Is the modem registered on the network it was told to use? Right after AT+CNMP the old
// registration is still reported for some seconds; going on with it loses minutes in attach.
inline bool ratFits(Mode want, bool lteReg, bool gsmReg, const char* rat) {
  const bool lte = rat[0] == 'L', gsm = rat[0] == 'G';  // AT+CPSI? "LTE" / "GSM" / "NO SERVICE"
  if (want == Mode::Lte) return lteReg && lte;
  if (want == Mode::Gsm) return gsmReg && gsm;
  return (lteReg || gsmReg) && rat[0] != 'N';
}

// Pause before the next MQTT connect after `fails` failures on this network (s, without
// jitter): quick at first, at most a minute; 3 min when the server is away for long.
inline uint32_t retryS(uint32_t fails) {
  if (fails <= 1) return 3;
  if (fails > 10) return 180;
  uint32_t s = 3u << (fails - 1 < 5 ? fails - 1 : 5);
  return s < 60 ? s : 60;
}

// TLS handshake time (s). A dead link must not cost minutes, a slow one must get its chance:
// short first, long from the second attempt. 300 = maximum of the modem.
inline uint32_t tlsS(bool gsm, uint32_t fails) { return gsm ? (fails ? 300 : 150) : (fails ? 75 : 45); }

// Checking the server's certificate over mobile data (since 1.8.6). Whether this modem can do it
// is only known once it has worked, and a tracker must not lock itself out: it is tried first,
// and while it has never worked a failure leads back to the old, unchecked way. From the first
// success on (kept in NVS) nothing else is accepted any more, so nobody can talk it down later.
class ServerCheck {
 public:
  static constexpr uint32_t RETRY_MS = 24u * 3600u * 1000u;
  void load(bool proven) { _proven = proven; }
  bool proven() const { return _proven; }
  // Check the certificate at this connect?
  bool want(uint32_t now) const { return _proven || !_failed || (uint32_t)(now - _failedAt) >= RETRY_MS; }
  // Result of a connect; true = proven just now, store it. `online` = the login worked.
  bool result(bool checked, bool online, uint32_t now) {
    if (!checked || _proven) return false;
    if (online) return _proven = true;
    _failed = true;
    _failedAt = now;
    return false;
  }
  void forget() { *this = ServerCheck(); }  // another server was set

 private:
  bool _proven = false, _failed = false;
  uint32_t _failedAt = 0;
};

// Look at the network after this connect failure? At once when recovery has already begun.
inline bool checkNet(uint32_t fails, bool recovering) {
  if (recovering) return fails <= 3 || fails % 3 == 0;
  return fails == 2 || fails == 3 || (fails > 3 && fails % 3 == 0);
}

struct Check {
  bool dns;        // a public name resolves
  int http;        // plain-HTTP connectivity check: 204 fine, other status = intercepted,
                   // -1 = no answer, 0 = could not be asked
  bool lteAuto;    // on 4G and free to use 2G
  bool weak;       // weak 4G signal
  uint32_t fails;  // MQTT connects failed on this network
  bool brokerTry;  // no 2G attempt of the kind below within BROKER_TRY_MS
};
enum class Act { Recover, Blocked, BrokerSide, Try2G };

// Small packets (DNS) pass on a link that cannot carry a TLS handshake, so "DNS works" alone
// does not mean that the server is to blame.
inline Act decide(const Check& c) {
  if (!c.dns || c.http < 0) return Act::Recover;
  if (c.http != 0 && c.http != 204) return Act::Blocked;
  if (c.lteAuto && c.brokerTry && c.fails >= (c.weak ? 3u : 6u)) return Act::Try2G;
  return Act::BrokerSide;
}

// Why the server cannot be reached, for staff (event `mqtt_fail`, since 1.8.7). An outage repeats
// the same few failures for hours: each different one is told once per half hour, and never more
// than one a minute.
class FailLog {
 public:
  static constexpr uint32_t REPEAT_MS = 30u * 60000u, GAP_MS = 60000u;
  bool due(uint32_t key, uint32_t now) {
    if (_n && (uint32_t)(now - _last) < GAP_MS) return false;
    const uint8_t have = _n < SLOTS ? _n : SLOTS;
    uint8_t at = _n % SLOTS;
    for (uint8_t i = 0; i < have; i++) {
      if (_key[i] != key) continue;
      if ((uint32_t)(now - _ts[i]) < REPEAT_MS) return false;
      at = i;
    }
    _key[at] = key;
    _ts[at] = _last = now;
    if (at == _n % SLOTS) _n = _n == 2 * SLOTS - 1 ? SLOTS : _n + 1;
    return true;
  }

 private:
  static constexpr uint8_t SLOTS = 4;
  uint32_t _key[SLOTS] = {}, _ts[SLOTS] = {}, _last = 0;
  uint8_t _n = 0;  // entries ever used, kept in SLOTS .. 2*SLOTS-1 once full
};

inline uint32_t failKey(const char* a, const char* b, const char* c) {
  uint32_t h = 2166136261u;
  for (const char* s : {a, b, c}) {
    for (; *s; s++) h = (h ^ (uint8_t)*s) * 16777619u;
    h = (h ^ 0xFF) * 16777619u;
  }
  return h;
}

// Modem text inside a JSON string: quotes, backslashes and control characters become '.
inline void plainText(char* s) {
  for (; *s; s++)
    if (*s == '"' || *s == '\\' || (uint8_t)*s < 0x20 || (uint8_t)*s >= 0x7F) *s = '\'';
}

inline bool weakLte(int csq, int rsrp) { return (rsrp != 0 && rsrp < -112) || csq < 8; }

// Pause after the n-th modem power cycle (min).
inline uint32_t powerPauseMin(uint8_t cycles) { return cycles >= 2 ? 8 : 2u << cycles; }

}  // namespace netlogic
