#pragma once
// SMS control and USSD - the pure part (no Arduino, no modem): host-tested in test/sms_host.
//
// Normative: docs/MQTT_PROTOCOL.md "SMS control, SMS alerts and USSD" and web portal
// docs/ALERTS.md §7. services/phone.cpp does the modem work; this file decides:
//
//   Settings     `phone set` (E2EE, signer org = owner / admin) stores one Config: who may
//                text commands (authorized numbers + PIN), who gets SMS alerts and for
//                which alert kinds, the vehicle name and time zone used in the texts, and
//                a daily SMS budget. Bound to the organization that set it: after a
//                transfer to another organization it is inert until the new owner sets
//                their own (and it is erased by the E2EE factory reset).
//   SMS commands "LOC <PIN>", "STATUS <PIN>", "HELP <PIN>" from an authorized number get a
//                reply by SMS - works with no internet at all. Caller ids can be spoofed,
//                so the PIN is required as well; wrong PINs lock the number (PinGuard).
//   SMS alerts   on-device alerts (services/alerts) of the chosen kinds are also sent by
//                SMS, always or only while the tracker has no internet connection.
//   Budget       every SMS the tracker sends counts: at most MAX_HOUR per hour and the
//                configured max_day per 24 h (it costs the owner money; a stuck loop or a
//                flood of commands cannot run up a bill).
//   USSD         "+CUSD:" answers parsed here; the session itself runs in phone.cpp.
//
// Privacy: an SMS travels through the mobile operator in plain text - unlike everything
// the tracker sends to the portal it is NOT end-to-end encrypted. That is why all of it is
// off until the owner switches it on, and location is only included when they ask for it
// (Config::loc for alerts; LOC is an explicit request by an authorized number + PIN).
// Immobilizer and guard arming state are never put in an SMS.
#include <stddef.h>
#include <stdint.h>

#include <string>

namespace phonectl {

constexpr size_t MAX_AUTH = 5;   // numbers allowed to text commands
constexpr size_t MAX_TO = 3;     // numbers that get SMS alerts
constexpr size_t NUM_CAP = 17;   // "+" + 15 digits (E.164) + NUL
constexpr unsigned MAX_HOUR = 10;
constexpr unsigned MAX_DAY_LIMIT = 100;
constexpr size_t MAX_PARTS = 3;  // longest SMS the tracker sends

// Alert kinds that can be sent by SMS - the same names as the alert engine
// (alert_engine.cpp KIND_NAMES; the host test checks they match).
extern const char* const ALERT_KINDS[];
constexpr size_t N_ALERT_KINDS = 15;

struct Config {
  bool set = false;  // a config is stored
  char org[65] = "";  // organization that set it (pinned org at `phone set`)
  char name[49] = "";  // vehicle name in the texts (UTF-8, may be empty)
  int16_t tzMin = 0;   // local time offset for the texts
  // commands
  bool cmd = false;
  char pin[9] = "";
  char auth[MAX_AUTH][NUM_CAP] = {};
  uint8_t nAuth = 0;
  // alerts
  bool notify = false;
  char to[MAX_TO][NUM_CAP] = {};
  uint8_t nTo = 0;
  uint32_t kinds = 0;  // bit i = ALERT_KINDS[i]
  bool offlineOnly = false;
  bool loc = false;  // include a map link in SMS alerts
  uint8_t maxDay = 20;
};

// Parse `phone set` args. `prev` supplies the PIN when the JSON omits "pin" (the portal
// never reads the PIN back). Unknown keys, bad numbers, weak PINs etc. are refused: false
// + err. org is copied into out.org.
bool parseConfig(const char* json, size_t len, const Config& prev, const char* org, Config& out, std::string& err);
// Stored form (NVS) and the `phone get` answer (withPin false: "pin_set" instead of "pin").
void configJson(const Config& c, bool withPin, std::string& out);
// Weak PINs: all one digit, or a straight run (1234, 9876...).
bool weakPin(const char* pin);

// Two numbers name the same phone: digits compared, national and international forms
// match ("01712345678" = "+8801712345678": last 10 digits). Short codes match exactly.
bool sameNumber(const char* a, const char* b);
bool isAuthorized(const Config& c, const char* from);

enum class Cmd : uint8_t { None, Loc, Status, Help };
// "LOC 4821" / "status 4821" / "Where 4821" (WHERE = LOC). Exactly two words; anything else
// is an ordinary SMS. pin receives the second word (may be wrong - check it).
Cmd parseCommand(const char* text, char* pin, size_t cap);
const char* cmdName(Cmd c);
// Constant-time PIN comparison.
bool pinMatches(const Config& c, const char* pin);

// Wrong-PIN lockout: PER_NUMBER failures from one number within WINDOW lock that number,
// GLOBAL failures from any numbers lock all commands, for LOCK_MS.
class PinGuard {
 public:
  static constexpr uint8_t PER_NUMBER = 5;
  static constexpr uint8_t GLOBAL = 15;
  static constexpr uint32_t WINDOW_MS = 3600000, LOCK_MS = 3600000;
  bool locked(const char* from, uint32_t now) const;
  void fail(const char* from, uint32_t now);
  void ok(const char* from);
  void reset();

 private:
  struct Slot {
    char num[NUM_CAP];
    uint8_t fails;
    uint32_t first, lockUntil;
    bool used, lockedNow;
  };
  Slot _s[8] = {};
  uint8_t _global = 0;
  uint32_t _gFirst = 0, _gLockUntil = 0;
  bool _gLocked = false;
};

// Outgoing SMS budget (rolling hour / 24 h). take() records one SMS if allowed.
class Budget {
 public:
  bool take(uint32_t now, unsigned maxDay);
  unsigned lastDay(uint32_t now) const;
  void reset() { _n = 0; }

 private:
  unsigned count(uint32_t now, uint32_t window) const;
  uint32_t _t[MAX_DAY_LIMIT] = {};
  size_t _n = 0, _head = 0;
};

// What the replies report, gathered by phone.cpp from the services.
struct Snapshot {
  uint32_t utc = 0;       // now (0 = unknown)
  bool locValid = false;
  char src = 'g';         // g GPS, n network, c cell tower, k last known
  double lat = 0, lon = 0;
  float accM = 0;         // network positions: accuracy
  uint8_t sats = 0;
  uint32_t fixUtc = 0;    // time of the position (0 = unknown)
  uint32_t ageS = 0;      // age of the position
  float kmh = 0;
  bool kmhValid = false;
  int8_t ign = -1;        // -1 unknown, 0 off, 1 on
  int8_t engine = -1;     // -1 unknown, 0 off, 1 running
  int8_t vpow = -1;       // vehicle supply: -1 unknown, 0 unplugged, 1 present
  bool onBattery = false; // running from the tracker's own battery
  float volt = 0;         // vehicle voltage (OBD), if voltValid
  bool voltValid = false;
  char op[24] = "";
  char rat[12] = "";
  int csq = 99;
  bool online = false;    // internet / portal connection up
  uint32_t noFixS = 0;
};

// Reply / alert texts (UTF-8; GSM 7-bit unless the vehicle name needs UCS-2).
void formatLoc(const Config& c, const Snapshot& s, std::string& out);
void formatStatus(const Config& c, const Snapshot& s, std::string& out);
void formatHelp(const Config& c, std::string& out);
// SMS alert for the alert record JSON {"ts","kind",...,"d":{}} - false if the kind is not
// selected / notify off / the record is malformed. online: internet up (offline-only mode).
bool formatAlert(const Config& c, const char* alertJson, bool online, std::string& out);

// Masked copy of a command SMS for the inbox: "LOC ****" (the PIN never leaves the tracker).
void maskCommand(const char* text, std::string& out);

// "+CUSD: <m>[,"<str>",<dcs>]" -> m (0..5), str (raw, quotes removed) and dcs (-1 absent).
bool parseCusd(const char* line, int& m, std::string& str, int& dcs);
// Text of an answer as UTF-8. hexMode: the modem runs in the UCS2 character set and prints
// hex. Otherwise (IRA) it is plain text, except when dcs names a UCS2 message, which modems
// print as hex too. Bytes that are not ASCII cannot be valid UTF-8 here and become '?'.
void cusdText(const std::string& raw, int dcs, bool hexMode, std::string& out);
// USSD codes the tracker dials: 1..32 of 0-9 * # +, must end with '#'.
bool validUssdCode(const char* s);
// Menu replies: 1..64 printable ASCII without quotes.
bool validUssdReply(const char* s);
// Why a code cannot be dialled now, null = it can. USSD needs the network but no internet, so
// a registered SIM without data (`registered`) is fine. `lastFailure` = NetInfo::lastFailure.
const char* ussdRefusal(bool registered, const char* lastFailure);

}  // namespace phonectl
