// SIM inbox - see phone.h and docs/MQTT_PROTOCOL.md "`sms` and `call`".
#include "services/phone.h"

#include <Preferences.h>

#include <deque>
#include <mutex>
#include <string>

#include "core/clock.h"
#include "core/counters.h"
#include "core/log.h"
#include "core/msgbus.h"
#include "core/privacy.h"
#include "drivers/at_channel.h"
#include "drivers/at_lines.h"
#include "services/cellular.h"
#include "services/e2ee/e2ee.h"
#include "services/gnss.h"
#include "services/mqtt_client.h"
#include "services/obd/obd.h"
#include "services/phone_ctl.h"
#include "services/power.h"
#include "services/sms_pdu.h"

namespace phone {

static const char* TAG = "PHONE";

static constexpr uint32_t SWEEP_EVERY_MS = 10UL * 60 * 1000;  // catches a +CMTI lost in sleep / reboot
static constexpr size_t MAX_PER_STEP = 4;   // SMS read per loop: the cell task keeps serving MQTT
static constexpr size_t MAX_INDICES = 64;

// Written by onUrc (cellular task, inside AT parsing), read by step (same task): no lock.
static bool s_configured = false;
static bool s_sweepDue = true;
static uint32_t s_nextSweep = 0;
static sms::CallTracker s_call;
static uint16_t s_used = 0, s_total = 0;  // SIM storage, from the last sweep
static bool s_storageKnown = false;
static uint32_t s_rx = 0, s_bad = 0, s_other = 0, s_kept = 0, s_calls = 0, s_rejected = 0, s_unsealed = 0;

// ---- SMS control / SMS alerts / USSD (since 1.2.0). s_mtx guards everything below that
// other tasks touch: settings, the SMS outbox, the budget and the USSD request.
static std::mutex s_mtx;
typedef std::lock_guard<std::mutex> Lock;
static phonectl::Config s_cfg;
static phonectl::Budget s_budget;
static phonectl::PinGuard s_guard;  // cellular task only
struct OutSms {
  char to[phonectl::NUM_CAP];
  std::string text;
  uint8_t tries;
};
static constexpr size_t MAX_OUT = 8;  // queued SMS (each <= 3 parts)
static std::deque<OutSms> s_out;
static uint8_t s_ref = 0;  // concatenation reference of the next long SMS
static uint32_t s_txOk = 0, s_txFail = 0, s_limited = 0, s_cmds = 0, s_cmdRefused = 0, s_alertSms = 0;

// USSD: one session at a time (the modem cannot run two).
enum class Us : uint8_t { Idle, Queued, Waiting, Menu };
enum class Ua : uint8_t { Send, Reply, Cancel };
struct Ussd {
  Us st = Us::Idle;
  Ua act = Ua::Send;
  char req[65] = "";   // command id of the request being served (echoed as "req")
  char text[65] = "";  // code / reply to dial
  uint32_t deadline = 0, menuUntil = 0, queuedMs = 0;
};
static Ussd s_ussd;
static bool s_ucs2 = false;  // AT+CSCS="UCS2" in effect (cellular task only)
// How codes are dialled: plain text (IRA) first; the UCS2 form is tried when the modem or the
// network refuses that, and kept for the next codes once it worked. (cellular task only)
static bool s_dialUcs2 = false;
// +CUSD answer captured by onUrc (cellular task) for step() to process
static bool s_cusdHave = false;
static int s_cusdM = 0, s_cusdDcs = -1;
static std::string s_cusdStr;
// A request that could not be dialled for so long (modem busy or restarting) is given up: a
// code dialled much later, when nobody waits for it any more, could still spend credit.
static constexpr uint32_t USSD_QUEUED_MS = 75000;
static constexpr uint32_t USSD_MENU_MS = 170000;  // networks end an idle menu after ~3 min
static uint32_t s_ussdTx = 0;

void modemReset() {
  s_configured = false;
  s_sweepDue = true;
}

bool onUrc(const char* line) {
  if (!strcmp(line, "RING")) { s_call.onRing(millis()); return true; }
  char num[40];
  if (sms::parseClip(line, num, sizeof num)) { s_call.onClip(num, millis()); return true; }
  if (!strncmp(line, "+CMTI", 5)) { s_sweepDue = true; return true; }
  if (!strncmp(line, "+CUSD:", 6)) {
    int m, dcs;
    std::string str;
    if (phonectl::parseCusd(line, m, str, dcs) && str.size() <= 1400) {
      s_cusdHave = true; s_cusdM = m; s_cusdDcs = dcs; s_cusdStr.swap(str);
    }
    return true;
  }
  return false;
}

// Settings honoured only while paired with the organization that stored them.
static bool activeLocked() {
  if (!s_cfg.set || !privacy::active()) return false;
  return e2ee::pinnedOrg() == s_cfg.org;
}

// Queue one SMS (budget checked by the caller). False if the outbox is full.
static bool enqueueLocked(const char* to, const std::string& text) {
  if (s_out.size() >= MAX_OUT) return false;
  OutSms o{};
  strncpy(o.to, to, sizeof o.to - 1);
  o.text = text;
  s_out.push_back(std::move(o));
  return true;
}

static void configure(AtChannel& at) {
  // PDU mode: only the PDU carries the long-SMS header and an unambiguous alphabet.
  bool ok = at.cmd(2000, nullptr, "AT+CMGF=0") == At::OK;
  ok &= at.cmd(5000, nullptr, "AT+CPMS=\"SM\",\"SM\",\"SM\"") == At::OK;
  ok &= at.cmd(2000, nullptr, "AT+CNMI=2,1,0,0,0") == At::OK;
  ok &= at.cmd(2000, nullptr, "AT+CLIP=1") == At::OK;
  if (!ok) LOGW(TAG, "SMS / caller id setup incomplete - retry next sweep");
  s_configured = ok;
}

static void handleCall(AtChannel& at) {
  uint32_t now = millis();
  if (!s_call.hangupDue(now)) return;
  bool hung = at.cmd(3000, nullptr, "AT+CHUP") == At::OK || at.cmd(3000, nullptr, "ATH") == At::OK;
  char num[40];
  if (!s_call.finish(millis(), num, sizeof num)) return;  // later RING of the same call
  s_calls++;
  CNT_INC(call_rx);
  if (hung) { s_rejected++; CNT_INC(call_rejected); }
  LOGI(TAG, "incoming call %s", hung ? "rejected" : "- hang-up failed");
  if (!privacy::active()) { s_unsealed++; CNT_INC(call_unsealed); return; }  // unpaired: not recorded
  std::string j = "{\"ts\":" + std::to_string((unsigned long)clockx::now()) + ",\"from\":\"" + num + "\",\"act\":\"" +
                  (hung ? "rejected" : "failed") + "\"}";  // num: digits / + * # only (parseClip)
  bus::publishPrivate("call", j.c_str(), 1, false, true);
}

static void readStorage(AtChannel& at) {
  AtResp r;
  char v[64];
  if (at.cmd(3000, &r, "AT+CPMS?") != At::OK || !r.get("+CPMS:", v, sizeof v)) return;
  // +CPMS: "SM",<used>,<total>,...
  const char* c = strchr(v, ',');
  if (!c) return;
  s_used = (uint16_t)atoi(c + 1);
  c = strchr(c + 1, ',');
  if (!c) return;
  s_total = (uint16_t)atoi(c + 1);
  s_storageKnown = true;
}

// The PDU is the line after "+CMGR: <stat>,,<len>" in the collected response.
static bool pduOf(const AtResp& r, char* out, size_t cap) {
  const char* h = strstr(r.buf, "+CMGR:");
  if (!h) return false;
  const char* nl = strchr(h, '\n');
  if (!nl) return false;
  const char* s = nl + 1;
  size_t k = 0;
  while (s[k] && s[k] != '\n' && k + 1 < cap) { out[k] = s[k]; k++; }
  out[k] = 0;
  return k > 0;
}

// Everything the replies report, from the services (cellular task).
static void snapshot(phonectl::Snapshot& s) {
  LocInfo li{};
  gnss::snapshot(li);
  NetInfo ni{};
  cell::snapshot(ni);
  s.utc = clockx::now();
  s.locValid = li.valid;
  s.src = li.src == LocSrc::Gnss ? 'g' : li.src == LocSrc::Net ? 'n' : li.src == LocSrc::Lbs ? 'c' : 'k';
  s.lat = li.lat;
  s.lon = li.lon;
  s.accM = li.accuracyM;
  s.sats = li.sats;
  s.fixUtc = li.fixEpoch;
  s.ageS = li.ageMs / 1000;
  s.noFixS = li.noFixSec;
  bool v = false;
  float kmh = obd::speedKmh(&v);
  if (v) { s.kmh = kmh; s.kmhValid = true; }
  else if (li.valid && li.src == LocSrc::Gnss && li.ageMs < 10000) { s.kmh = li.speedKmh; s.kmhValid = true; }
  obd::State st = obd::state();
  s.ign = st == obd::State::Running ? 1 : st == obd::State::IgnOff ? 0 : -1;
  s.engine = obd::engineRunning() ? 1 : -1;
  obd::Supply sup = obd::vehicleSupply();
  s.vpow = sup == obd::Supply::Present ? 1 : sup == obd::Supply::Absent ? 0 : -1;
  s.onBattery = power::onBattery();
  s.volt = obd::ecuVoltage(&s.voltValid);
  snprintf(s.op, sizeof s.op, "%s", ni.op);
  snprintf(s.rat, sizeof s.rat, "%s", ni.rat);
  s.csq = ni.csq;
  s.online = mqtt::connected();
}

// Authorized number + PIN -> reply by SMS. Returns true if `m` was a command (j = its masked
// inbox copy with "cmd":{"c","st"}); false = an ordinary SMS.
static __attribute__((noinline)) bool handleCommand(const sms::Message& m, std::string& j) {
  char pin[16];
  phonectl::Cmd c = phonectl::parseCommand(m.text, pin, sizeof pin);
  if (c == phonectl::Cmd::None) return false;
  const char* st;
  {
    Lock l(s_mtx);
    if (!activeLocked() || !phonectl::isAuthorized(s_cfg, m.from)) return false;  // ordinary SMS
    uint32_t now = millis();
    if (s_guard.locked(m.from, now)) st = "locked";
    else if (!phonectl::pinMatches(s_cfg, pin)) { s_guard.fail(m.from, now); st = "bad_pin"; }
    else {
      s_guard.ok(m.from);
      std::string reply;
      if (c == phonectl::Cmd::Help) phonectl::formatHelp(s_cfg, reply);
      else {
        phonectl::Snapshot snap;
        snapshot(snap);
        if (c == phonectl::Cmd::Loc) phonectl::formatLoc(s_cfg, snap, reply);
        else phonectl::formatStatus(s_cfg, snap, reply);
      }
      if (!s_budget.take(now, s_cfg.maxDay)) { st = "limited"; s_limited++; CNT_INC(sms_limited); }
      else if (!enqueueLocked(m.from, reply)) st = "busy";
      else st = "replied";
    }
  }
  memset(pin, 0, sizeof pin);
  bool ok = !strcmp(st, "replied");
  if (ok) { s_cmds++; CNT_INC(sms_cmd); } else { s_cmdRefused++; CNT_INC(sms_cmd_refused); }
  LOGI(TAG, "SMS command %s: %s", phonectl::cmdName(c), st);  // no number, no PIN
  static sms::Message masked;  // cellular task only; static keeps ~700 B off the stack
  masked = m;
  std::string t;
  phonectl::maskCommand(m.text, t);
  strncpy(masked.text, t.c_str(), sizeof masked.text - 1);
  masked.text[sizeof masked.text - 1] = 0;
  sms::toJson(masked, clockx::now(), j);
  j.pop_back();  // '}'
  j += ",\"cmd\":{\"c\":\"";
  j += phonectl::cmdName(c);
  j += "\",\"st\":\"";
  j += st;
  j += "\"}}";
  memset(masked.text, 0, sizeof masked.text);
  return true;
}

// Read, publish and delete up to MAX_PER_STEP messages. Returns true when the SIM has
// been fully processed (or nothing more can be done now).
static bool sweep(AtChannel& at) {
  readStorage(at);
  if (s_storageKnown && s_used == 0) return true;
  uint16_t idx[MAX_INDICES];
  size_t n = 0;
  AtResp r;
  char line[256];
  if (at.cmd(5000, &r, "AT+CMGD=?") == At::OK && r.get("+CMGD:", line, sizeof line)) {
    n = sms::parseIndexList(line, idx, MAX_INDICES);
  } else if (s_storageKnown) {  // CMGD=? unsupported: try every slot
    for (uint16_t i = 0; i <= s_total && n < MAX_INDICES; i++) idx[n++] = i;
  }
  size_t done = 0;
  for (size_t k = 0; k < n; k++) {
    if (done >= MAX_PER_STEP) return false;  // more next loop
    r.clear();
    if (at.cmd(5000, &r, "AT+CMGR=%u", idx[k]) != At::OK) continue;
    char pdu[420];
    if (!pduOf(r, pdu, sizeof pdu)) continue;  // empty slot
    done++;
    static sms::Message m;  // cellular task only; static keeps ~700 B off the stack
    m = sms::Message();
    std::string j;
    sms::Result res = sms::decode(pdu, m);
    if (res == sms::Result::NotDeliver) {  // status report / stored outgoing: not an inbox message
      s_other++;
      at.cmd(5000, nullptr, "AT+CMGD=%u", idx[k]);
      continue;
    }
    bool command = false;  // command SMS: answered once, deleted even if its inbox copy is lost
    if (res == sms::Result::Ok) {
      if (!m.hasPart && !m.bin) command = handleCommand(m, j);
      if (!command) sms::toJson(m, clockx::now(), j);
    } else {
      sms::badJson(pdu, m.err, clockx::now(), j);
    }
    if (!bus::publishPrivate("sms", j.c_str(), 1, false, true) && !command) {
      s_kept++;
      CNT_INC(sms_kept);
      LOGW(TAG, "SMS kept on the SIM (could not be queued)");
      return true;  // queue full / unpaired: stop, retry next sweep
    }
    if (res == sms::Result::Ok) { s_rx++; CNT_INC(sms_rx); LOGI(TAG, "SMS delivered (%u bytes)", (unsigned)j.size()); }
    else { s_bad++; CNT_INC(sms_bad); LOGW(TAG, "SMS could not be decoded (%s) - sent as raw PDU", m.err); }
    if (at.cmd(5000, nullptr, "AT+CMGD=%u", idx[k]) != At::OK) LOGW(TAG, "SMS delete failed");
  }
  return true;
}

// ---------------------------------------------------------------- outgoing SMS
// Send the oldest queued SMS (all its parts). Cellular task. A part that fails is retried
// on a later loop (the whole SMS: parts already sent arrive twice at worst), 3 tries.
static void sendOne(AtChannel& at) {
  OutSms o;
  {
    Lock l(s_mtx);
    if (s_out.empty()) return;
    o = s_out.front();
  }
  sms::Submit parts[phonectl::MAX_PARTS];
  const char* err = "";
  size_t n = sms::encodeSubmit(o.to, o.text.c_str(), s_ref++, parts, phonectl::MAX_PARTS, &err);
  bool ok = n > 0;
  if (!n) LOGW(TAG, "SMS not sent: %s", err);
  uint32_t to = cell::onGsm() ? 60000 : 30000;
  for (size_t i = 0; i < n && ok; i++) {
    std::string data = parts[i].hex;
    data += '\x1A';  // Ctrl-Z ends the PDU
    ok = at.cmdData(to, data.data(), data.size(), nullptr, "AT+CMGS=%u", parts[i].tpduLen) == At::OK;
  }
  Lock l(s_mtx);
  if (s_out.empty()) return;
  if (ok || !n || ++s_out.front().tries >= 3) {
    if (ok) { s_txOk++; CNT_INC(sms_tx); LOGI(TAG, "SMS sent (%u part%s)", (unsigned)n, n == 1 ? "" : "s"); }
    else { s_txFail++; CNT_INC(sms_tx_fail); LOGW(TAG, "SMS dropped after failures"); }
    std::fill(s_out.front().text.begin(), s_out.front().text.end(), '\0');
    s_out.pop_front();
  }
}

// ---------------------------------------------------------------- USSD
static const char* ussdAct(Ua a) { return a == Ua::Send ? "send" : a == Ua::Reply ? "reply" : "cancel"; }

// One AT+CUSD=1 in the given form. The character set stays as set for the whole session.
static At ussdDial(AtChannel& at, const char* text, bool ucs2, AtResp& r, char* err, size_t errLen) {
  s_cusdHave = false;
  At res = At::ERROR;
  if (at.cmd(2000, nullptr, ucs2 ? "AT+CSCS=\"UCS2\"" : "AT+CSCS=\"IRA\"") != At::OK) {
    snprintf(err, errLen, "%s character set not accepted", ucs2 ? "UCS2" : "IRA");
    return res;
  }
  s_ucs2 = ucs2;
  if (ucs2) {
    std::string hex;
    if (sms::utf8ToUcs2Hex(text, hex)) res = at.cmd(10000, &r, "AT+CUSD=1,\"%s\",15", hex.c_str());
  } else {
    res = at.cmd(10000, &r, "AT+CUSD=1,\"%s\",15", text);
  }
  if (res != At::OK) snprintf(err, errLen, "%s", at.lastError());
  return res;
}

static void setCharset(AtChannel& at, bool ucs2) {
  if (s_ucs2 == ucs2) return;
  if (at.cmd(2000, nullptr, ucs2 ? "AT+CSCS=\"UCS2\"" : "AT+CSCS=\"IRA\"") == At::OK) s_ucs2 = ucs2;
}

// Sealed e2e/ussd: {"ts","req","act","st"[,"code"][,"in"][,"text"][,"err"]}.
static void publishUssd(const char* req, const char* act, const char* st, const char* code, const char* in,
                        const char* text, const char* err) {
  std::string j = "{\"ts\":" + std::to_string((unsigned long)clockx::now());
  auto field = [&](const char* k, const char* v) {
    if (!v) return;
    j += ",\"";
    j += k;
    j += "\":\"";
    for (const char* p = v; *p; p++) {
      unsigned char c = (unsigned char)*p;
      if (c == '"' || c == '\\') { j += '\\'; j += (char)c; }
      else if (c == '\n') j += "\\n";
      else if (c < 0x20) j += ' ';
      else j += (char)c;
    }
    j += '"';
  };
  field("req", req);
  field("act", act);
  field("st", st);
  field("code", code);
  field("in", in);
  field("text", text);
  field("err", err);
  j += '}';
  if (!bus::publishPrivate("ussd", j.c_str(), 1, false, true)) {
    if (!privacy::active()) LOGI(TAG, "USSD %s: %s%s%s", act, st, text ? " - " : "", text ? text : "");  // USB test, unpaired
    else LOGW(TAG, "USSD answer not queued");
  }
  std::fill(j.begin(), j.end(), '\0');
}

// Echo of what was dialled: the code; a menu reply only when short (a 4+ digit reply is
// likely a PIN, e.g. mobile money - shown as dots).
static void echoOf(Ua act, const char* text, char* code, char* in) {
  code[0] = in[0] = 0;
  if (act == Ua::Send) strcpy(code, text);
  if (act == Ua::Reply) {
    size_t n = strlen(text);
    bool digits = n >= 4;
    for (size_t i = 0; i < n && digits; i++) digits = isdigit((unsigned char)text[i]);
    if (digits) { memset(in, '*', n); in[n] = 0; }
    else strcpy(in, text);
  }
}

static void ussdStep(AtChannel& at) {
  Ussd u;
  { Lock l(s_mtx); u = s_ussd; }
  const uint32_t now = millis();  // after the copy: a request queued in between must not look old
  char code[65], in[65];
  if (u.st == Us::Queued) {
    echoOf(u.act, u.text, code, in);
    if (u.act == Ua::Cancel) {
      at.cmd(5000, nullptr, "AT+CUSD=2");
      setCharset(at, false);
      s_cusdHave = false;
      { Lock l(s_mtx); s_ussd.st = Us::Idle; }
      publishUssd(u.req, "cancel", "cancelled", nullptr, nullptr, nullptr, nullptr);
      return;
    }
    if (now - u.queuedMs > USSD_QUEUED_MS) {
      { Lock l(s_mtx); s_ussd.st = Us::Idle; }
      publishUssd(u.req, ussdAct(u.act), "error", code[0] ? code : nullptr, in[0] ? in : nullptr, nullptr,
                  "not sent, no mobile network in time");
      return;
    }
    AtResp r;
    char err[64] = "", err2[64];
    At res = ussdDial(at, u.text, s_dialUcs2, r, err, sizeof err);
    // Refused (not: no answer): nothing ran, so a code may be dialled again in the other
    // form. A reply never is: it belongs to an open menu and can be a PIN.
    if (res == At::ERROR && u.act == Ua::Send) {
      res = ussdDial(at, u.text, !s_dialUcs2, r, err2, sizeof err2);
      if (res == At::OK) s_dialUcs2 = !s_dialUcs2;
      else res = At::ERROR;  // report the first refusal (err)
    }
    s_ussdTx++;
    CNT_INC(ussd_tx);
    if (res != At::OK) {
      setCharset(at, false);
      { Lock l(s_mtx); s_ussd.st = Us::Idle; }
      publishUssd(u.req, ussdAct(u.act), "error", code[0] ? code : nullptr, in[0] ? in : nullptr, nullptr, err);
      return;
    }
    // some firmware prints the answer before OK (it then sits in the response)
    const char* c = strstr(r.buf, "+CUSD:");
    if (c && !s_cusdHave) {
      // r is ours: cut the answer in place at the first line end outside its quoted text
      for (char* nl = strchr(r.buf + (c - r.buf), '\n'); nl; nl = strchr(nl + 1, '\n')) {
        *nl = 0;
        if (!atlines::cusdOpen(c)) break;
        *nl = '\n';
      }
      onUrc(c);
    }
    Lock l(s_mtx);
    s_ussd.st = Us::Waiting;
    s_ussd.deadline = now + (cell::onGsm() ? 60000 : 40000);
    return;
  }
  if (s_cusdHave) {
    s_cusdHave = false;
    std::string raw, text;
    raw.swap(s_cusdStr);
    phonectl::cusdText(raw, s_cusdDcs, s_ucs2, text);
    static const char* const ST[] = {"done", "menu", "ended", "other", "unsupported", "timeout"};
    const char* st = ST[s_cusdM >= 0 && s_cusdM <= 5 ? s_cusdM : 3];
    bool ours = u.st == Us::Waiting;
    if (ours) echoOf(u.act, u.text, code, in);
    {
      Lock l(s_mtx);
      if (s_cusdM == 1) { s_ussd.st = Us::Menu; s_ussd.menuUntil = now + USSD_MENU_MS; }
      else if (s_ussd.st != Us::Queued) s_ussd.st = Us::Idle;
    }
    if (s_cusdM != 1) setCharset(at, false);
    publishUssd(ours ? u.req : "", ours ? ussdAct(u.act) : "net", st, ours && code[0] ? code : nullptr,
                ours && in[0] ? in : nullptr, text.empty() ? nullptr : text.c_str(), nullptr);
    std::fill(text.begin(), text.end(), '\0');
    std::fill(raw.begin(), raw.end(), '\0');
    return;
  }
  if (u.st == Us::Waiting && (int32_t)(now - u.deadline) >= 0) {
    at.cmd(5000, nullptr, "AT+CUSD=2");
    setCharset(at, false);
    echoOf(u.act, u.text, code, in);
    { Lock l(s_mtx); if (s_ussd.st == Us::Waiting) s_ussd.st = Us::Idle; }
    publishUssd(u.req, ussdAct(u.act), "timeout", code[0] ? code : nullptr, in[0] ? in : nullptr, nullptr,
                "no answer from the network");
    return;
  }
  if (u.st == Us::Menu && (int32_t)(now - u.menuUntil) >= 0) {
    at.cmd(5000, nullptr, "AT+CUSD=2");
    setCharset(at, false);
    { Lock l(s_mtx); if (s_ussd.st == Us::Menu) s_ussd.st = Us::Idle; }
    publishUssd(u.req, "reply", "expired", nullptr, nullptr, nullptr, "menu closed after 3 minutes without a reply");
    return;
  }
  if (u.st == Us::Idle && s_ucs2) setCharset(at, false);
}

void step(AtChannel& at) {
  if (!s_configured) {
    static uint32_t s_nextTry = 0;
    if ((int32_t)(millis() - s_nextTry) < 0) return;
    s_nextTry = millis() + 30000;
    configure(at);
    if (!s_configured) return;
  }
  if (s_call.pending()) handleCall(at);
  ussdStep(at);
  if ((int32_t)(millis() - s_nextSweep) >= 0) { s_sweepDue = true; s_nextSweep = millis() + SWEEP_EVERY_MS; }
  // Unpaired: leave SMS on the SIM - they are sealed and delivered once the tracker is paired.
  if (s_sweepDue && privacy::active()) {
    if (sweep(at)) s_sweepDue = false;
  } else if (s_sweepDue) {
    readStorage(at);
    s_sweepDue = false;
  }
  sendOne(at);
}

void print(Print& out) {
  out.printf("SMS: delivered %lu  undecodable %lu  other PDUs %lu  kept on SIM %lu\n", (unsigned long)s_rx,
             (unsigned long)s_bad, (unsigned long)s_other, (unsigned long)s_kept);
  if (s_storageKnown) out.printf("  SIM storage: %u of %u used\n", s_used, s_total);
  else out.println("  SIM storage: unknown");
  out.printf("calls: %lu  rejected %lu  not recorded (unpaired) %lu\n", (unsigned long)s_calls,
             (unsigned long)s_rejected, (unsigned long)s_unsealed);
  out.printf("setup: %s%s\n", s_configured ? "done" : "pending", privacy::active() ? "" : " - unpaired: SMS stay on the SIM");
  Lock l(s_mtx);
  bool act = activeLocked();
  out.printf("SMS control: %s  commands %s (%u numbers)  SMS alerts %s (%u numbers)\n",
             !s_cfg.set ? "not set up" : act ? "active" : "inactive (other owner / unpaired)", s_cfg.cmd ? "on" : "off",
             s_cfg.nAuth, s_cfg.notify ? "on" : "off", s_cfg.nTo);
  out.printf("  sent %lu  failed %lu  over budget %lu  in queue %u  last 24 h %u of %u\n", (unsigned long)s_txOk,
             (unsigned long)s_txFail, (unsigned long)s_limited, (unsigned)s_out.size(), s_budget.lastDay(millis()),
             s_cfg.maxDay);
  out.printf("  commands answered %lu  refused %lu  alerts by SMS %lu\n", (unsigned long)s_cmds,
             (unsigned long)s_cmdRefused, (unsigned long)s_alertSms);
  static const char* const US[] = {"idle", "queued", "waiting for the network", "menu open"};
  out.printf("USSD: %s  requests %lu\n", US[(int)s_ussd.st], (unsigned long)s_ussdTx);
}

// ---------------------------------------------------------------- settings / commands
static void saveLocked() {
  Preferences nv;
  if (!nv.begin("phone", false)) { LOGW(TAG, "NVS phone unavailable"); return; }
  if (!s_cfg.set) { nv.clear(); nv.end(); return; }
  std::string j;
  phonectl::configJson(s_cfg, true, j);
  nv.putBytes("cfg", j.data(), j.size());
  nv.putString("org", s_cfg.org);
  nv.end();
  std::fill(j.begin(), j.end(), '\0');
}

void begin() {
  Preferences nv;
  if (!nv.begin("phone", true)) return;  // nothing stored yet
  size_t n = nv.isKey("cfg") ? nv.getBytesLength("cfg") : 0;
  if (n > 0 && n < 2048) {
    std::string j(n, '\0');
    nv.getBytes("cfg", &j[0], n);
    String org = nv.getString("org", "");
    std::string err;
    phonectl::Config c;
    Lock l(s_mtx);
    if (phonectl::parseConfig(j.data(), j.size(), phonectl::Config(), org.c_str(), c, err)) s_cfg = c;
    else LOGW(TAG, "stored SMS settings unreadable (%s) - ignored", err.c_str());
    std::fill(j.begin(), j.end(), '\0');
  }
  nv.end();
}

void eraseAll() {
  Lock l(s_mtx);
  s_cfg = phonectl::Config();
  s_out.clear();
  s_guard.reset();
  saveLocked();
}

static bool ussdCommand(const std::string& id, const char* verb, const char* arg, std::string& out) {
  NetInfo net;
  cell::snapshot(net);
  Lock l(s_mtx);
  // a request nobody took (no SIM) must not block the next one; step() does not run then
  if (s_ussd.st == Us::Queued && millis() - s_ussd.queuedMs > USSD_QUEUED_MS) s_ussd.st = Us::Idle;
  if (!strcmp(verb, "cancel")) {
    if (s_ussd.st == Us::Idle) { out = "no USSD session"; return false; }
    s_ussd.act = Ua::Cancel;
    s_ussd.st = Us::Queued;
    s_ussd.queuedMs = millis();
    strncpy(s_ussd.req, id.c_str(), sizeof s_ussd.req - 1);
    out = "ussd cancel queued";
    return true;
  }
  bool send = !strcmp(verb, "send");
  if (!send && strcmp(verb, "reply")) { out = "usage: ussd send <code> | reply <text> | cancel"; return false; }
  if (send ? !phonectl::validUssdCode(arg) : !phonectl::validUssdReply(arg)) {
    out = send ? "invalid USSD code (digits, * and #, ending with #)" : "invalid reply (1-64 characters, no quotes)";
    return false;
  }
  if (send && s_ussd.st == Us::Menu) { out = "a USSD menu is open - reply or cancel it first"; return false; }
  if (send && s_ussd.st != Us::Idle) { out = "ussd busy - another request is running"; return false; }
  if (!send && s_ussd.st != Us::Menu) { out = "no USSD menu open"; return false; }
  if (const char* why = phonectl::ussdRefusal(net.phase == NetPhase::Attach || net.phase == NetPhase::Online,
                                              // registering: the card was read, an old SIM failure is over
                                              net.phase == NetPhase::Register && strstr(net.lastFailure, "SIM") ? "" : net.lastFailure)) {
    out = why;
    return false;
  }
  s_ussd.act = send ? Ua::Send : Ua::Reply;
  strncpy(s_ussd.text, arg, sizeof s_ussd.text - 1);
  s_ussd.text[sizeof s_ussd.text - 1] = 0;
  strncpy(s_ussd.req, id.c_str(), sizeof s_ussd.req - 1);
  s_ussd.req[sizeof s_ussd.req - 1] = 0;
  s_ussd.st = Us::Queued;
  s_ussd.queuedMs = millis();
  out = "ussd queued";
  return true;
}

bool ussdBusy() {
  Lock l(s_mtx);
  const uint32_t now = millis();
  // The times are checked here too: step() does not get to them while the modem is being set up, and
  // a conversation that is over must not keep the internet away.
  const auto open = [now](uint32_t until) { return (int32_t)(now - until) < 10000; };
  switch (s_ussd.st) {
    case Us::Waiting: return open(s_ussd.deadline);
    case Us::Menu: return open(s_ussd.menuUntil);
    case Us::Queued: return now - s_ussd.queuedMs <= USSD_QUEUED_MS;
    default: return false;
  }
}

bool command(const std::string& id, const std::string& line, const std::string& args, std::string& out) {
  char w0[16] = "", w1[16] = "";
  const char* p = line.c_str();
  auto nextWord = [&](char* w) {
    while (*p == ' ' || *p == '\t') p++;
    size_t k = 0;
    while (*p && *p != ' ' && *p != '\t') { if (k < 15) w[k++] = (char)tolower((unsigned char)*p); p++; }
    w[k] = 0;
  };
  nextWord(w0);
  nextWord(w1);
  while (*p == ' ' || *p == '\t') p++;
  std::string rest(p);
  while (!rest.empty() && (rest.back() == ' ' || rest.back() == '\r' || rest.back() == '\n')) rest.pop_back();
  if (!strcmp(w0, "ussd")) {
    if (!privacy::active()) { out = "pair the tracker first"; return false; }
    return ussdCommand(id, w1, rest.c_str(), out);
  }
  std::string org = e2ee::pinnedOrg();
  if (org.empty()) { out = "pair the tracker first"; return false; }
  Lock l(s_mtx);
  bool mine = s_cfg.set && org == s_cfg.org;
  if (!strcmp(w1, "get")) {
    if (!mine) { out = "{\"v\":1,\"set\":false}"; return true; }
    phonectl::configJson(s_cfg, false, out);
    out.pop_back();
    out += ",\"set\":true,\"sent_day\":" + std::to_string(s_budget.lastDay(millis())) + "}";
    return true;
  }
  if (!strcmp(w1, "clear")) {
    s_cfg = phonectl::Config();
    s_out.clear();
    s_guard.reset();
    saveLocked();
    out = "SMS settings cleared";
    LOGI(TAG, "SMS settings cleared");
    return true;
  }
  if (!strcmp(w1, "set")) {
    phonectl::Config c;
    std::string err;
    // the PIN carries over only within the same organization
    if (!phonectl::parseConfig(args.data(), args.size(), mine ? s_cfg : phonectl::Config(), org.c_str(), c, err)) {
      out = err;
      return false;
    }
    s_cfg = c;
    s_guard.reset();
    saveLocked();
    out = "SMS settings saved";
    LOGI(TAG, "SMS settings saved: commands %s, alerts %s", c.cmd ? "on" : "off", c.notify ? "on" : "off");
    return true;
  }
  out = "usage: phone set | get | clear";
  return false;
}

void notifyAlert(const char* alertJson) {
  Lock l(s_mtx);
  if (!activeLocked()) return;
  std::string text;
  if (!phonectl::formatAlert(s_cfg, alertJson, mqtt::connected(), text)) return;
  uint32_t now = millis();
  for (uint8_t i = 0; i < s_cfg.nTo; i++) {
    if (!s_budget.take(now, s_cfg.maxDay)) { s_limited++; CNT_INC(sms_limited); LOGW(TAG, "SMS alert over budget"); break; }
    if (!enqueueLocked(s_cfg.to[i], text)) { LOGW(TAG, "SMS outbox full - alert SMS dropped"); break; }
    s_alertSms++;
  }
  std::fill(text.begin(), text.end(), '\0');
}

void console(int argc, char** argv, Print& out) {
  if (argc < 2) { out.println("ussd send <code> | reply <text> | cancel   (answer: e2e/ussd; log while unpaired)"); return; }
  std::string o;
  // USB hardware test: allowed unpaired too (the answer is then printed to the log)
  ussdCommand("usb", argv[1], argc > 2 ? argv[2] : "", o);
  out.println(o.c_str());
}

}  // namespace phone
