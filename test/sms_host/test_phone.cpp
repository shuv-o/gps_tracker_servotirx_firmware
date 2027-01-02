// Host test: SMS control, SMS alerts and USSD helpers (src/services/phone_ctl.cpp) and the
// SMS-SUBMIT encoder (src/services/sms_pdu.cpp). Run by test/sms_host/run.sh (ASan/UBSan).
//
// Encoder vectors come from an independent implementation (gen_submit.py,
// python-gsmmodem-new). Rules under test: docs/MQTT_PROTOCOL.md "SMS control, SMS alerts
// and USSD", web portal docs/ALERTS.md §7.
#include <stdio.h>
#include <string.h>

#include <string>

#include "drivers/at_lines.h"
#include "services/alerts/alert_engine.h"
#include "services/phone_ctl.h"
#include "services/sms_pdu.h"
#include "submit_vectors.h"

static int s_fail = 0, s_pass = 0;
#define CHECK(c)                                                    \
  do {                                                              \
    if (c) s_pass++;                                                \
    else { s_fail++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } \
  } while (0)

using namespace phonectl;

static bool has(const std::string& s, const char* part) { return s.find(part) != std::string::npos; }

static void testSubmitVectors() {
  for (const SubmitVec& v : SUBMIT_VECTORS) {
    sms::Submit out[4];
    const char* err = "";
    size_t n = sms::encodeSubmit(v.number, v.text, (uint8_t)v.ref, out, 4, &err);
    CHECK(n == (size_t)v.parts);
    for (size_t i = 0; i < n && i < 4; i++) {
      bool same = out[i].hex == v.pdu[i];
      if (!same) printf("  vector \"%.20s\" part %zu\n  got  %s\n  want %s\n", v.text, i, out[i].hex.c_str(), v.pdu[i]);
      CHECK(same);
      CHECK(out[i].tpduLen == v.len[i]);
    }
  }
}

static void testSubmitEdges() {
  sms::Submit out[4];
  const char* err = "";
  // emoji: UCS-2 surrogate pair D83D DE00
  CHECK(sms::encodeSubmit("+8801712345678", "\xF0\x9F\x98\x80", 0, out, 4, &err) == 1);
  CHECK(has(out[0].hex, "0804D83DDE00"));
  // errors
  CHECK(sms::encodeSubmit("+88017abc", "x", 0, out, 4, &err) == 0 && !strcmp(err, "bad number"));
  CHECK(sms::encodeSubmit("12", "x", 0, out, 4, &err) == 0);
  CHECK(sms::encodeSubmit("+8801712345678", "", 0, out, 4, &err) == 0 && !strcmp(err, "empty text"));
  CHECK(sms::encodeSubmit(nullptr, "x", 0, out, 4, &err) == 0);
  std::string big(153 * 3 + 1, 'a');
  CHECK(sms::encodeSubmit("+8801712345678", big.c_str(), 0, out, 3, &err) == 0 && !strcmp(err, "text too long"));
  CHECK(sms::encodeSubmit("+8801712345678", big.c_str(), 0, out, 4, &err) == 4);
  // exactly 160 GSM characters = one SMS, 161 = two
  std::string s160(160, 'b');
  CHECK(sms::encodeSubmit("+8801712345678", s160.c_str(), 0, out, 4) == 1);
  CHECK(sms::encodeSubmit("+8801712345678", (s160 + "b").c_str(), 0, out, 4) == 2);
  // an escape pair (€ = 1B 65) at the part boundary is not split: 152 'a' + '€' -> part 1
  // holds 152 septets, the euro moves to part 2
  std::string edge(152, 'a');
  edge += "\xE2\x82\xAC";
  edge += std::string(20, 'c');
  CHECK(sms::encodeSubmit("+8801712345678", edge.c_str(), 1, out, 4) == 2);
  // UDL of part 1 = 7 (header) + 152 = 159 = 0x9F
  CHECK(out[0].hex.substr(28, 2) == "9F");  // SMSC 1 + header 4 + 7 digit octets + PID/DCS 2 octets
  // UCS-2 at 70 / 71 characters
  std::string b70, b71;
  for (int i = 0; i < 70; i++) b70 += "\xE0\xA6\x95";  // ক
  b71 = b70 + "\xE0\xA6\x95";
  CHECK(sms::encodeSubmit("+8801712345678", b70.c_str(), 0, out, 4) == 1);
  CHECK(sms::encodeSubmit("+8801712345678", b71.c_str(), 0, out, 4) == 2);
  // invalid UTF-8 does not crash: replaced by U+FFFD (UCS-2)
  CHECK(sms::encodeSubmit("+8801712345678", "a\xFF\xFE" "b", 0, out, 4) == 1);
  CHECK(has(out[0].hex, "FFFD"));
}

static void testUcs2() {
  char out[64];
  std::string hex;
  CHECK(sms::utf8ToUcs2Hex("*123#", hex) && hex == "002A0031003200330023");
  CHECK(sms::ucs2HexToUtf8("0042000D000A0031", out, sizeof out) && !strcmp(out, "B\n1"));  // CR dropped
  CHECK(sms::ucs2HexToUtf8("09AC09BE", out, sizeof out) && !strcmp(out, "\xE0\xA6\xAC\xE0\xA6\xBE"));
  CHECK(sms::ucs2HexToUtf8("D83DDE00", out, sizeof out) && !strcmp(out, "\xF0\x9F\x98\x80"));
  CHECK(!sms::ucs2HexToUtf8("004", out, sizeof out));   // not a multiple of 4
  CHECK(!sms::ucs2HexToUtf8("00ZZ", out, sizeof out));  // not hex
  char tiny[3];
  CHECK(!sms::ucs2HexToUtf8("004100420043", tiny, sizeof tiny));  // too long: reported, still terminated
  CHECK(strlen(tiny) < sizeof tiny);
  // caller id while the character set is UCS2 (USSD session)
  char num[40];
  CHECK(sms::parseClip("+CLIP: \"002B0038003800300031\",145,,,,0", num, sizeof num) && !strcmp(num, "+8801"));
  CHECK(sms::parseClip("+CLIP: \"+8801712345678\",145", num, sizeof num) && !strcmp(num, "+8801712345678"));
}

static void testKinds() {
  for (size_t i = 0; i < N_ALERT_KINDS; i++) CHECK(!strcmp(ALERT_KINDS[i], alerts::kindName((alerts::Kind)i)));
  CHECK((size_t)alerts::Kind::Count == N_ALERT_KINDS);
}

static const char* FULL =
    "{\"v\":1,\"name\":\"DHA-METRO-1004\",\"tz\":360,\"pin\":\"4821\",\"cmd\":true,"
    "\"auth\":[\"+8801712345678\",\"01898765432\"],\"notify\":true,\"to\":[\"+8801712345678\"],"
    "\"kinds\":[\"power_cut\",\"guard_move\",\"tow\"],\"when\":\"offline\",\"loc\":true,\"max_day\":15}";

static bool parse(const char* j, Config& c, std::string& err, const Config& prev = Config()) {
  return parseConfig(j, strlen(j), prev, "org-1", c, err);
}

static void testConfig() {
  Config c;
  std::string err, j;
  CHECK(parse(FULL, c, err));
  CHECK(c.set && c.cmd && c.notify && c.loc && c.offlineOnly);
  CHECK(!strcmp(c.org, "org-1") && !strcmp(c.pin, "4821") && c.nAuth == 2 && c.nTo == 1 && c.maxDay == 15);
  CHECK(c.tzMin == 360 && !strcmp(c.name, "DHA-METRO-1004"));
  CHECK(c.kinds == ((1u << 13) | (1u << 12) | (1u << 10)));
  // get: no PIN, pin_set instead
  configJson(c, false, j);
  CHECK(!has(j, "4821") && has(j, "\"pin_set\":true") && has(j, "\"when\":\"offline\""));
  // stored form round-trips
  configJson(c, true, j);
  Config c2;
  CHECK(parse(j.c_str(), c2, err));
  CHECK(!strcmp(c2.pin, "4821") && c2.kinds == c.kinds && c2.nAuth == 2 && c2.maxDay == 15 && c2.loc);
  // PIN carried over when omitted
  Config c3;
  CHECK(parse("{\"cmd\":true,\"auth\":[\"+8801712345678\"]}", c3, err, c));
  CHECK(!strcmp(c3.pin, "4821"));
  // refusals
  Config bad;
  CHECK(!parse("{\"cmd\":true,\"auth\":[\"+8801712345678\"]}", bad, err) && has(err, "PIN"));
  CHECK(!parse("{\"pin\":\"1234\"}", bad, err) && has(err, "easy"));
  CHECK(!parse("{\"pin\":\"7777\"}", bad, err));
  CHECK(!parse("{\"pin\":\"9876\"}", bad, err));
  CHECK(!parse("{\"pin\":\"12a4\"}", bad, err));
  CHECK(!parse("{\"pin\":\"482\"}", bad, err));
  CHECK(!parse("{\"pin\":\"482193751\"}", bad, err));
  CHECK(!parse("{\"auth\":[\"+88017-123\"]}", bad, err));
  CHECK(!parse("{\"auth\":[\"12345\"]}", bad, err));
  CHECK(!parse("{\"auth\":[\"+8801712345678\",\"01712345678\"]}", bad, err) && has(err, "duplicate"));
  CHECK(!parse("{\"auth\":[\"0171111111\",\"0171111112\",\"0171111113\",\"0171111114\",\"0171111115\",\"0171111116\"]}",
               bad, err));
  CHECK(!parse("{\"to\":[\"0171111111\",\"0171111112\",\"0171111113\",\"0171111114\"]}", bad, err));
  CHECK(!parse("{\"notify\":true,\"to\":[\"+8801712345678\"]}", bad, err) && has(err, "alert"));
  CHECK(!parse("{\"kinds\":[\"nope\"]}", bad, err));
  CHECK(!parse("{\"when\":\"sometimes\"}", bad, err));
  CHECK(!parse("{\"tz\":900}", bad, err));
  CHECK(!parse("{\"max_day\":0}", bad, err));
  CHECK(!parse("{\"max_day\":101}", bad, err));
  CHECK(!parse("{\"extra\":1}", bad, err) && has(err, "unknown"));
  CHECK(!parse("{\"v\":2}", bad, err));
  CHECK(!parse("[1]", bad, err));
  CHECK(!parse("not json", bad, err));
  CHECK(!parseConfig(nullptr, 0, Config(), "o", bad, err));
  CHECK(!parse("{\"name\":\"a\\u0001b\"}", bad, err));
  CHECK(!parse("{\"name\":\"0123456789012345678901234567890123456789012345678\"}", bad, err));  // 49 B
  // empty object = everything off, still a valid config
  CHECK(parse("{}", bad, err) && !bad.cmd && !bad.notify && bad.maxDay == 20);
  CHECK(weakPin("0000") && weakPin("4567") && weakPin("3210") && !weakPin("4821") && !weakPin("1243"));
}

static void testNumbers() {
  CHECK(sameNumber("+8801712345678", "01712345678"));
  CHECK(sameNumber("008801712345678", "+8801712345678"));
  CHECK(!sameNumber("+8801712345678", "+8801712345679"));
  CHECK(sameNumber("16222", "16222") && !sameNumber("16222", "116222"));
  CHECK(!sameNumber("", "") && !sameNumber("Robi", "Robi"));  // alphanumeric senders never match
  Config c;
  std::string err;
  CHECK(parse(FULL, c, err));
  CHECK(isAuthorized(c, "+8801898765432") && isAuthorized(c, "01712345678"));
  CHECK(!isAuthorized(c, "+8801900000000") && !isAuthorized(c, "") && !isAuthorized(c, nullptr));
  c.cmd = false;
  CHECK(!isAuthorized(c, "01712345678"));  // commands off
}

static void testCommands() {
  char pin[16];
  CHECK(parseCommand("LOC 4821", pin, sizeof pin) == Cmd::Loc && !strcmp(pin, "4821"));
  CHECK(parseCommand("  where   4821 \r\n", pin, sizeof pin) == Cmd::Loc);
  CHECK(parseCommand("Status 4821", pin, sizeof pin) == Cmd::Status);
  CHECK(parseCommand("help 1", pin, sizeof pin) == Cmd::Help && !strcmp(pin, "1"));
  CHECK(parseCommand("LOC", pin, sizeof pin) == Cmd::None);
  CHECK(parseCommand("LOC 4821 now", pin, sizeof pin) == Cmd::None);
  CHECK(parseCommand("where are you", pin, sizeof pin) == Cmd::None);
  CHECK(parseCommand("Your balance is low", pin, sizeof pin) == Cmd::None);
  CHECK(parseCommand("LOC 12345678901234567890", pin, sizeof pin) == Cmd::None);  // absurd word
  CHECK(parseCommand(nullptr, pin, sizeof pin) == Cmd::None);
  std::string m;
  maskCommand("loc 4821", m);
  CHECK(m == "LOC ****");
  maskCommand("STATUS 999999", m);
  CHECK(m == "STATUS ****");
  Config c;
  strcpy(c.pin, "4821");
  CHECK(pinMatches(c, "4821") && !pinMatches(c, "4822") && !pinMatches(c, "48211") && !pinMatches(c, "482"));
  CHECK(!pinMatches(c, ""));
  Config none;
  CHECK(!pinMatches(none, ""));  // no PIN set never matches
}

static void testGuard() {
  PinGuard g;
  uint32_t t = 1000;
  for (int i = 0; i < 4; i++) g.fail("+8801712345678", t + i);
  CHECK(!g.locked("+8801712345678", t + 10));
  g.fail("01712345678", t + 11);  // same phone, national form
  CHECK(g.locked("+8801712345678", t + 12));
  CHECK(!g.locked("+8801898765432", t + 12));  // another number is not affected
  CHECK(g.locked("+8801712345678", t + 11 + PinGuard::LOCK_MS - 1));
  CHECK(!g.locked("+8801712345678", t + 11 + PinGuard::LOCK_MS + 1));
  // a correct PIN clears the count (not an active lock)
  PinGuard g2;
  for (int i = 0; i < 4; i++) g2.fail("+8801700000001", 0);
  g2.ok("+8801700000001");
  g2.fail("+8801700000001", 1);
  CHECK(!g2.locked("+8801700000001", 2));
  // failures spread over more than the window do not add up
  PinGuard g3;
  for (int i = 0; i < 4; i++) g3.fail("+8801700000002", (uint32_t)i * 2000000);
  CHECK(!g3.locked("+8801700000002", 9000000));
  // global: 15 failures from many numbers lock everyone
  PinGuard g4;
  char num[20];
  for (int i = 0; i < 15; i++) {
    snprintf(num, sizeof num, "+88017000000%02d", i);
    g4.fail(num, 100);
  }
  CHECK(g4.locked("+8801899999999", 101));
  CHECK(!g4.locked("+8801899999999", 100 + PinGuard::LOCK_MS + 1));
  // millis wrap
  PinGuard g5;
  for (int i = 0; i < 5; i++) g5.fail("+8801700000003", 0xFFFFFFF0u);
  CHECK(g5.locked("+8801700000003", 0x10));
}

static void testBudget() {
  Budget b;
  uint32_t t = 5000;
  for (unsigned i = 0; i < MAX_HOUR; i++) CHECK(b.take(t + i, 20));
  CHECK(!b.take(t + 20, 20));                 // hourly cap
  CHECK(b.take(t + 3600000UL + 20, 20));      // next hour
  CHECK(b.lastDay(t + 3600000UL + 21) == 11);
  Budget d;
  for (unsigned i = 0; i < 5; i++) CHECK(d.take(i * 4000000UL, 5));  // spread: hourly cap never hit
  CHECK(!d.take(21000000UL, 5));              // daily cap 5
  CHECK(d.take(86400000UL + 4000001UL, 5));   // the first one left the 24 h window
  Budget w;                                   // millis wrap
  CHECK(w.take(0xFFFFFF00u, 1) && !w.take(0x100, 1));
}

static Snapshot snap() {
  Snapshot s;
  s.utc = 1797480000;  // 2026-12-17 04:00 UTC = 10:00 in Dhaka
  s.locValid = true;
  s.src = 'g';
  s.lat = 23.812345;
  s.lon = 90.412345;
  s.sats = 9;
  s.fixUtc = s.utc - 5;
  s.kmh = 42;
  s.kmhValid = true;
  s.ign = 1;
  s.engine = 1;
  s.vpow = 1;
  s.volt = 12.6f;
  s.voltValid = true;
  strcpy(s.op, "Robi");
  strcpy(s.rat, "LTE");
  s.csq = 18;
  s.online = false;
  return s;
}

static size_t smsParts(const std::string& t) {
  sms::Submit out[4];
  return sms::encodeSubmit("+8801712345678", t.c_str(), 0, out, 4);
}

static void testTexts() {
  Config c;
  std::string err, t;
  CHECK(parse(FULL, c, err));
  Snapshot s = snap();
  formatLoc(c, s, t);
  CHECK(has(t, "DHA-METRO-1004 at 17 Dec 09:59") && has(t, "GPS, 9 satellites"));  // UTC+6
  CHECK(has(t, "https://maps.google.com/?q=23.81235,90.41235") && has(t, "Speed 42 km/h, ignition on"));
  CHECK(smsParts(t) == 1);
  formatStatus(c, s, t);
  CHECK(has(t, "Power: vehicle (12.6 V)") && has(t, "Ignition: on, engine running, 42 km/h"));
  CHECK(has(t, "Network: Robi LTE, signal 18/31, NO internet") && has(t, "GPS: fix, 9 satellites"));
  CHECK(smsParts(t) >= 1 && smsParts(t) <= MAX_PARTS);
  s.vpow = 0;
  s.onBattery = true;
  s.locValid = false;
  s.noFixS = 1500;
  formatStatus(c, s, t);
  CHECK(has(t, "UNPLUGGED") && has(t, "no fix for 25 min") && !has(t, "maps.google"));
  formatLoc(c, s, t);
  CHECK(has(t, "location unknown") && has(t, "25 min without fix"));
  s = snap();
  s.src = 'n';
  s.accM = 300;
  formatLoc(c, s, t);
  CHECK(has(t, "network, about 300 m"));
  s.src = 'k';
  s.ageS = 7200;
  formatLoc(c, s, t);
  CHECK(has(t, "last known, 2 h ago"));
  Config unnamed;
  formatHelp(unnamed, t);
  CHECK(has(t, "Tracker SMS commands") && has(t, "LOC <PIN>") && smsParts(t) == 1);
  // Bangla vehicle name: still within 3 UCS-2 parts
  Config bn = c;
  strcpy(bn.name, "\xE0\xA6\x97\xE0\xA6\xBE\xE0\xA6\xA1\xE0\xA6\xBC\xE0\xA6\xBF");  // গাড়ি
  formatStatus(bn, snap(), t);
  CHECK(smsParts(t) >= 2 && smsParts(t) <= MAX_PARTS);
}

static void testAlerts() {
  Config c;
  std::string err, t;
  CHECK(parse(FULL, c, err));
  const char* cut = "{\"ts\":1797480000,\"kind\":\"power_cut\",\"lat\":23.8,\"lon\":90.4,\"d\":{}}";
  CHECK(formatAlert(c, cut, false, t));
  CHECK(has(t, "DHA-METRO-1004: Tracker unplugged from vehicle power (17 Dec 10:00)") && has(t, "?q=23.80000,90.40000"));
  CHECK(!formatAlert(c, cut, true, t));  // offline-only and the tracker is online
  c.offlineOnly = false;
  CHECK(formatAlert(c, cut, true, t));
  c.loc = false;
  CHECK(formatAlert(c, cut, true, t) && !has(t, "maps.google"));
  CHECK(!formatAlert(c, "{\"ts\":1,\"kind\":\"overspeed\",\"d\":{\"kmh\":90,\"limit\":80}}", true, t));  // not chosen
  c.kinds |= 1u << 2;
  CHECK(formatAlert(c, "{\"ts\":0,\"kind\":\"overspeed\",\"d\":{\"kmh\":91.6,\"limit\":80}}", true, t));
  CHECK(has(t, "Overspeed: 92 km/h (limit 80)") && !has(t, "("  "1 Jan"));
  CHECK(!formatAlert(c, "{\"kind\":\"power_cut\",\"lat\":\"x\"", true, t));  // malformed
  CHECK(!formatAlert(c, "{\"kind\":\"nope\"}", true, t));
  CHECK(!formatAlert(c, nullptr, true, t));
  c.loc = true;
  CHECK(formatAlert(c, "{\"ts\":0,\"kind\":\"power_cut\",\"lat\":123.0,\"lon\":90.4}", true, t) && !has(t, "maps"));
  c.notify = false;
  CHECK(!formatAlert(c, cut, false, t));
}

static void testCusd() {
  int m, dcs;
  std::string s;
  CHECK(parseCusd("+CUSD: 1,\"0031002E0020\",72", m, s, dcs) && m == 1 && s == "0031002E0020" && dcs == 72);
  CHECK(parseCusd("+CUSD: 0,\"Balance Tk 12.40, valid \"till\" 31/12\",15", m, s, dcs) && m == 0 && dcs == 15);
  CHECK(s == "Balance Tk 12.40, valid \"till\" 31/12");
  CHECK(parseCusd("+CUSD: 2", m, s, dcs) && m == 2 && s.empty() && dcs == -1);
  CHECK(parseCusd("+CUSD:4", m, s, dcs) && m == 4);
  CHECK(!parseCusd("+CUSD: 9", m, s, dcs));
  CHECK(!parseCusd("+CUSD: 12", m, s, dcs));
  CHECK(!parseCusd("+CUSD: x", m, s, dcs));
  CHECK(!parseCusd("+CUSD: 1,\"unterminated", m, s, dcs));
  CHECK(!parseCusd("+CMTI: \"SM\",1", m, s, dcs));
  CHECK(!parseCusd(nullptr, m, s, dcs));
  // a menu in plain text spans several UART lines: joined until the closing quote (1.5.1)
  using atlines::cusdOpen;
  CHECK(cusdOpen("+CUSD: 1,\"1. Balance"));
  CHECK(cusdOpen("+CUSD: 1,\""));
  CHECK(cusdOpen("+CUSD: 1,\"Say \"hi\" now\n2. Packs"));
  CHECK(!cusdOpen("+CUSD: 1,\"1. Balance\n2. Packs\",15"));
  CHECK(!cusdOpen("+CUSD: 0,\"Tk 12\""));
  CHECK(!cusdOpen("+CUSD: 2") && !cusdOpen("+CUSD: 4,") && !cusdOpen("+CUSD: x\""));
  CHECK(!cusdOpen("+CMTI: \"SM") && !cusdOpen("") && !cusdOpen(nullptr));
  CHECK(parseCusd("+CUSD: 1,\"1. Balance\n2. Packs\",15", m, s, dcs) && m == 1 && s == "1. Balance\n2. Packs" && dcs == 15);
  std::string t;
  cusdText("1. Balance\n2. Packs", 15, false, t); CHECK(t == "1. Balance\n2. Packs");
  cusdText("1234", 15, false, t); CHECK(t == "1234");               // digits are text, not hex
  cusdText("0031002E", 15, true, t); CHECK(t == "1.");              // UCS2 character set
  cusdText("09AC", 72, false, t); CHECK(t == "\xE0\xA6\xAC");       // Bangla announced by dcs
  cusdText("Balance", 72, false, t); CHECK(t == "Balance");         // not hex after all
  cusdText("Tk \xA3 5", 15, false, t); CHECK(t == "Tk ? 5");        // never invalid UTF-8
  cusdText("", 72, true, t); CHECK(t.empty());
  CHECK(validUssdCode("*123#") && validUssdCode("*247#") && validUssdCode("*121*3*1#"));
  CHECK(!validUssdCode("*123") && !validUssdCode("#") && !validUssdCode("*12\"3#") && !validUssdCode(""));
  CHECK(!validUssdCode("*1234567890123456789012345678901#"));  // 33 chars
  // no internet is no reason (1.8.13); no network is
  CHECK(ussdRefusal(true, "no IP address (APN / data plan?)") == nullptr && ussdRefusal(true, "SIM not inserted") == nullptr);
  CHECK(!strcmp(ussdRefusal(false, "+CME ERROR: SIM not inserted"), "SIM card not ready"));
  CHECK(!strcmp(ussdRefusal(false, "registration denied"), "SIM refused by the operator"));
  CHECK(!strcmp(ussdRefusal(false, "registration timeout"), "no mobile network"));
  CHECK(!strcmp(ussdRefusal(false, nullptr), "no mobile network"));
  CHECK(validUssdReply("1") && validUssdReply("Yes please") && validUssdReply("12345"));
  CHECK(!validUssdReply("") && !validUssdReply("a\"b") && !validUssdReply("a\nb"));
  CHECK(!validUssdReply(std::string(65, '1').c_str()));
}

int main() {
  testSubmitVectors();
  testSubmitEdges();
  testUcs2();
  testKinds();
  testConfig();
  testNumbers();
  testCommands();
  testGuard();
  testBudget();
  testTexts();
  testAlerts();
  testCusd();
  printf("phone: %d passed, %d failed\n", s_pass, s_fail);
  return s_fail ? 1 : 0;
}
