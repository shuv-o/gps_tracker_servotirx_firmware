#pragma once
// Known Wi-Fi as a second way to the server - pure rules, no Arduino (host test:
// test/uplink_host). Spec: docs/MQTT_PROTOCOL.md "Known Wi-Fi".
//
// Mobile data stays the normal way. Only when the server has not been reached over it for
// AFTER_MS the tracker looks for a Wi-Fi network its owner saved (home, garage, phone
// hotspot) and connects through that. Meanwhile mobile data is tried again now and then;
// once it has carried the server connection for HOLD_MS the Wi-Fi is left.
//
//   Idle --wanted--> Scanning --known network seen--> Joining --address--> Joined
//    ^------- mobile data back / nothing to do ---------------------------------|
//
// A network that refuses us or has no internet is left alone for a growing time, so a
// wrong password never keeps the tracker from trying mobile data or another network.
#include <stddef.h>
#include <stdint.h>

#include <string>

namespace uplink {

constexpr size_t MAX_NETS = 5;
constexpr size_t SSID_CAP = 33, PSK_CAP = 64;

constexpr uint32_t AFTER_MS = 60000;         // mobile data without server for this long
constexpr uint32_t HOLD_MS = 60000;          // mobile data carried the server: leave the Wi-Fi
constexpr uint32_t JOIN_MS = 20000;          // association + DHCP
constexpr uint32_t SCAN_MS = 15000;          // a scan takes ~2-4 s; later = lost
constexpr uint32_t TEST_MS = 90000;          // check of the saved networks
constexpr uint32_t TRIAL_MS = 200000;        // one try to go back to mobile data
constexpr int MIN_RSSI = -85;                // weaker: joining fails or drops at once
constexpr uint8_t SERVER_TRIES = 3;          // connects failed on this Wi-Fi: no internet there

inline bool passed(uint32_t now, uint32_t t) { return (int32_t)(now - t) >= 0; }

// What the last attempt with a network gave. Names go into `wifi get` ("st").
enum class NetState : uint8_t { New, Ok, Unseen, Password, Failed, NoInternet };
const char* stateName(NetState s);

struct Net {
  char ssid[SSID_CAP];
  char psk[PSK_CAP];
  bool operator==(const Net& o) const;
};

struct Config {
  bool set = false;
  bool on = false;
  uint8_t n = 0;
  Net nets[MAX_NETS] = {};
  char org[40] = "";  // organization that saved it (in force only while paired with it)
  void wipe();
};

// `wifi set` settings -> cfg. A network without "psk" keeps the stored password of the same
// name in `old`. false + reason (without any name or password) when something is not right.
bool parseConfig(const char* json, size_t len, const Config& old, const char* org, Config& out, std::string& err);
// Stored form (secrets = true: with passwords) or the answer to `wifi get`, open-ended so
// the caller can add to it ("...}" is complete JSON either way).
void configJson(const Config& c, bool secrets, const NetState* st, std::string& out);
void jsonStr(std::string& out, const char* s);

struct In {
  uint32_t now;
  bool allowed;     // switched on, paired, not in safe mode, no update running
  bool mobile;      // the server connection runs over mobile data now
  bool radioBusy;   // another user of the radio is scanning, or the app's access point is up
  bool driving;     // ignition on: look often, a hotspot may be switched on any time
  bool battery;     // on the tracker's own battery: look seldom
};

class Policy {
 public:
  enum class St : uint8_t { Idle, Scanning, Joining, Joined };

  void begin(uint32_t now);                 // boot
  void networks(size_t n, uint32_t now);    // settings changed: everything about them is new
  void test(uint32_t now);                  // check the saved networks now

  // The radio follows state(): Idle = off, Joining / Joined = on network pick().
  bool step(const In& in);                  // true: start a scan now
  // What came of it
  void scanned(uint32_t now, const int* rssi);  // per saved network, 0 = not seen
  void scanFailed(uint32_t now);
  void joined(uint32_t now);
  void joinFailed(uint32_t now, bool password);
  void lost(uint32_t now);                  // the Wi-Fi went away
  void serverUp(uint32_t now);              // this Wi-Fi reaches the server
  void serverFailed(uint32_t now);

  St state() const { return _st; }
  size_t pick() const { return _pick; }
  bool testing() const { return _testing; }
  NetState result(size_t i) const { return i < MAX_NETS ? _net[i].st : NetState::New; }
  const NetState* results(NetState (&out)[MAX_NETS]) const;

  // The server connection belongs to the Wi-Fi now (mobile data is not tried).
  bool useWifi() const { return _st == St::Joined && _wanted && !_trial && !_mobile; }
  // Joined only to check the network while mobile data works.
  bool checkOnly() const { return _st == St::Joined && _testing && !_wanted; }
  // Time to try mobile data again. lte: only 4G is worth giving up a working Wi-Fi for.
  bool trialDue(uint32_t now, bool lte) const;
  void trialStart(uint32_t now);
  void trialFailed(uint32_t now);
  bool trial() const { return _trial; }
  bool trialExpired(uint32_t now) const { return _trial && !_mobile && passed(now, _trialEnd); }

  static uint32_t scanPauseS(uint8_t tries, bool driving, bool battery);
  static uint32_t netPauseS(uint8_t fails);
  static uint32_t trialPauseS(uint8_t tries);

 private:
  struct PerNet {
    NetState st = NetState::New;
    uint8_t fails = 0;
    uint32_t until = 0;   // left alone until (only with fails > 0)
    bool tested = false;
  };
  void idle(uint32_t now, bool soon);
  void netFailed(uint32_t now, NetState st);
  bool usable(size_t i, uint32_t now) const;

  St _st = St::Idle;
  size_t _n = 0, _pick = 0;
  PerNet _net[MAX_NETS];
  bool _mobile = false, _wanted = false, _testing = false, _trial = false;
  uint32_t _since = 0;        // state entered
  uint32_t _downAt = 0;       // mobile data lost the server
  uint32_t _upAt = 0;         // mobile data got it back
  uint32_t _nextScan = 0, _nextTrial = 0, _trialEnd = 0, _testEnd = 0;
  uint8_t _scans = 0, _trials = 0, _serverFails = 0;
};

}  // namespace uplink
