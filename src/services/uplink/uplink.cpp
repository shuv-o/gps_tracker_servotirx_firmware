// Known Wi-Fi: radio, settings and commands - see uplink.h.
#include "services/uplink/uplink.h"

#include <Preferences.h>
#include <WiFi.h>
#include <esp_sntp.h>
#include <freertos/semphr.h>

#include <algorithm>

#include "core/clock.h"
#include "core/config.h"
#include "core/counters.h"
#include "core/log.h"
#include "core/privacy.h"
#include "core/supervisor.h"
#include "drivers/wifi_radio.h"
#include "services/e2ee/e2ee.h"
#include "services/mqtt_client.h"
#include "services/obd/obd.h"
#include "services/power.h"
#include "services/uplink/uplink_logic.h"
#include "services/uplink/wifi_net.h"
#include "services/wifiloc.h"

// Network time, only asked for while the tracker has no clock at all (no SIM, no GPS). Goes
// through clockx like the operator's time instead of setting the system clock itself.
static volatile uint32_t s_ntp = 0;
extern "C" void sntp_sync_time(struct timeval* tv) { s_ntp = (uint32_t)tv->tv_sec; }

namespace uplink {

static const char* TAG = "WIFINET";
static constexpr uint32_t STEP_MS = 200;
static constexpr uint8_t JOIN_TRIES = 3;

static SemaphoreHandle_t s_mtx;
static Config s_cfg;       // under s_mtx, like s_policy: commands come from other tasks
static Policy s_policy;
static bool s_mine = false;  // paired with the organization that saved the settings
static volatile bool s_use = false;

// radio (cellular task only)
static bool s_held = false, s_scanning = false;
static uint8_t s_bssid[SLOTS][6];
static int32_t s_channel[SLOTS];
static uint8_t s_joinTries = 0;
static volatile uint8_t s_reason = 0;  // of the last disconnect (Wi-Fi event task)
static bool s_ntpOn = false;

// `wifi try`: the network being tried, in RAM only until it has reached the server. The
// password is wiped as soon as the try is over, the name stays for the answer.
static Net s_cand = {};
static char s_candOrg[40] = "";
// `wifi scan` / `wifi seen`: networks around, for the owner to choose from. RAM only.
enum class List : uint8_t { None, Wanted, Running, Done, Failed };
static List s_list = List::None;
static Seen s_seen[MAX_SEEN];
static size_t s_seenN = 0;
static uint32_t s_listAt = 0;
static constexpr uint32_t LIST_WAIT_MS = 45000, LIST_KEEP_MS = 300000;

struct Lock {
  Lock() { xSemaphoreTake(s_mtx, portMAX_DELAY); }
  ~Lock() { xSemaphoreGive(s_mtx); }
};

static void save() {
  Preferences nv;
  if (!nv.begin("wifinet", false)) { LOGW(TAG, "NVS unavailable"); return; }
  if (!s_cfg.set) { nv.clear(); nv.end(); return; }
  std::string j;
  configJson(s_cfg, true, nullptr, j);
  nv.putBytes("cfg", j.data(), j.size());
  nv.putString("org", s_cfg.org);
  nv.end();
  std::fill(j.begin(), j.end(), '\0');
}

void begin() {
  s_mtx = xSemaphoreCreateMutex();
  s_policy.begin(millis());
  WiFi.onEvent([](arduino_event_t* e) { s_reason = e->event_info.wifi_sta_disconnected.reason; },
               ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  Preferences nv;
  if (!nv.begin("wifinet", true)) return;  // nothing stored
  const size_t n = nv.isKey("cfg") ? nv.getBytesLength("cfg") : 0;
  if (n > 0 && n < 2048) {
    std::string j(n, '\0'), err;
    nv.getBytes("cfg", &j[0], n);
    const String org = nv.getString("org", "");
    if (!parseConfig(j.data(), j.size(), Config(), org.c_str(), s_cfg, err))
      LOGW(TAG, "stored networks unreadable (%s) - ignored", err.c_str());
    std::fill(j.begin(), j.end(), '\0');
  }
  nv.end();
  s_policy.networks(s_cfg.n, millis());
}

static void wipePsk() {
  volatile char* p = s_cand.psk;
  for (size_t i = 0; i < sizeof s_cand.psk; i++) p[i] = 0;
}
static void forgetTry() {
  wipePsk();
  s_cand.ssid[0] = s_candOrg[0] = 0;
}
static void forgetList() {
  s_seenN = 0;
  memset(s_seen, 0, sizeof s_seen);
  if (s_list != List::Running) s_list = List::None;
}

static bool passwordReason(uint8_t r) {
  return r == WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT || r == WIFI_REASON_HANDSHAKE_TIMEOUT || r == WIFI_REASON_AUTH_FAIL ||
         r == WIFI_REASON_MIC_FAILURE;
}

static void radioOff() {
  if (!s_held) return;
  if (s_scanning) WiFi.scanDelete();
  if (s_ntpOn) { sntp_stop(); s_ntpOn = false; }
  s_scanning = false;
  s_held = false;
  radio::linkOff();
}

static void joinPicked() {
  const size_t i = s_policy.pick();
  s_reason = 0;
  const Net& n = i == CAND ? s_cand : s_cfg.nets[i];
  WiFi.begin(n.ssid, n.psk, s_channel[i], s_bssid[i]);
}

static Kind kindOf(wifi_auth_mode_t a) {
  switch (a) {
    case WIFI_AUTH_OPEN: return Kind::Open;
    case WIFI_AUTH_WPA2_PSK:
    case WIFI_AUTH_WPA_WPA2_PSK:
    case WIFI_AUTH_WPA3_PSK:
    case WIFI_AUTH_WPA2_WPA3_PSK: return Kind::Psk;
    case WIFI_AUTH_WPA2_ENTERPRISE: return Kind::Login;
    default: return Kind::Old;  // WEP, WPA: not joined
  }
}

// Fills the list from any finished scan, also one of the policy's own.
static void listFrom(int16_t n, uint32_t now) {
  s_seenN = 0;
  for (int16_t k = 0; k < n; k++) addSeen(s_seen, s_seenN, WiFi.SSID(k).c_str(), WiFi.RSSI(k), kindOf(WiFi.encryptionType(k)));
  s_list = List::Done;
  s_listAt = now;
}

// A scan only for the list, while the policy has no scan or join going. True: it has the radio.
static bool listStep(uint32_t now, bool radioBusy) {
  if (s_list == List::Running) {
    const int16_t n = WiFi.scanComplete();
    if (n == WIFI_SCAN_RUNNING && !passed(now, s_listAt + SCAN_MS)) return true;
    if (n >= 0) listFrom(n, now);
    else { CNT_INC(wifi_fail); s_list = List::Failed; }
    WiFi.scanDelete();
    s_scanning = false;
    radio::linkBusy(false);
    return false;
  }
  if (s_list == List::Done && passed(now, s_listAt + LIST_KEEP_MS)) forgetList();
  if (s_list != List::Wanted) return false;
  const Policy::St st = s_policy.state();
  if (radioBusy || st == Policy::St::Scanning || st == Policy::St::Joining) {
    if (passed(now, s_listAt + LIST_WAIT_MS)) s_list = List::Failed;
    return false;
  }
  s_held = radio::linkOn();
  radio::linkBusy(true);
  if (s_held) s_scanning = WiFi.scanNetworks(true, false, true, 120) == WIFI_SCAN_RUNNING;
  s_listAt = now;
  if (s_scanning) { s_list = List::Running; return true; }
  CNT_INC(wifi_fail);
  radio::linkBusy(false);
  s_list = List::Failed;
  return false;
}

static void scanStep(uint32_t now) {
  const int16_t n = WiFi.scanComplete();
  if (n == WIFI_SCAN_RUNNING) return;
  s_scanning = false;
  if (n < 0) {
    CNT_INC(wifi_fail);
    WiFi.scanDelete();
    s_policy.scanFailed(now);
    return;
  }
  int rssi[SLOTS] = {};
  const bool cand = s_policy.trying();
  if (s_list == List::Wanted) listFrom(n, now);
  for (int16_t k = 0; k < n; k++) {
    const String name = WiFi.SSID(k);
    // same name without a password is someone else's (or a trap)
    if (WiFi.encryptionType(k) == WIFI_AUTH_OPEN || !WiFi.BSSID(k)) continue;
    for (size_t i = 0; i < SLOTS; i++) {
      if (i == CAND ? !cand : i >= s_cfg.n) continue;
      if (strcmp(name.c_str(), i == CAND ? s_cand.ssid : s_cfg.nets[i].ssid) || (rssi[i] && WiFi.RSSI(k) <= rssi[i])) continue;
      rssi[i] = std::min<int>(WiFi.RSSI(k), -1);
      memcpy(s_bssid[i], WiFi.BSSID(k), 6);
      s_channel[i] = WiFi.channel(k);
    }
  }
  WiFi.scanDelete();
  s_policy.scanned(now, rssi);
  if (s_policy.state() == Policy::St::Joining) {
    LOGI(TAG, "joining a network (%d dBm)", rssi[s_policy.pick()]);  // never its name
    s_joinTries = 1;
    joinPicked();
  }
}

static bool connectedNow() { return WiFi.status() == WL_CONNECTED && (uint32_t)WiFi.localIP() != 0; }

static void clockStep() {
  if (s_ntp) {
    const uint32_t t = s_ntp;
    s_ntp = 0;
    if (!clockx::valid()) clockx::set(t, clockx::NETWORK);
  }
  if (clockx::valid()) {
    if (s_ntpOn) { sntp_stop(); s_ntpOn = false; }
  } else if (!s_ntpOn) {
    sntp_setoperatingmode(SNTP_OPMODE_POLL);
    sntp_setservername(0, "pool.ntp.org");
    sntp_setservername(1, "time.google.com");
    sntp_init();
    s_ntpOn = true;
  }
}

void step(bool mayBlock) {
  static uint32_t last = 0;
  const uint32_t now = millis();
  if (now - last < STEP_MS && last) return;
  last = now | 1;
  bool check = false;
  const std::string org = e2ee::pinnedOrg();  // before our lock: a command holds theirs, then ours
  {
    Lock l;
    s_mine = s_cfg.set && !org.empty() && org == s_cfg.org;
    In in;
    in.now = now;
    in.allowed = s_mine && s_cfg.on && !sup::safeMode();
    in.mobile = mqtt::viaModem();
    const bool others = wifiloc::scanning() || radio::apActive();
    const bool listing = listStep(now, others);
    in.radioBusy = others || listing;
    in.mayTry = s_candOrg[0] && org == s_candOrg && !sup::safeMode();
    in.driving = obd::ignitionOn();
    in.battery = power::onBattery();
    const Policy::St before = s_policy.state();
    if (s_policy.step(in)) {
      s_held = radio::linkOn();
      radio::linkBusy(true);
      if (s_held) s_scanning = WiFi.scanNetworks(true, false, true, 120) == WIFI_SCAN_RUNNING;  // passive
      if (!s_scanning) {
        CNT_INC(wifi_fail);
        s_policy.scanFailed(now);
      }
    } else if (s_policy.state() == Policy::St::Scanning && s_scanning) {
      scanStep(now);
    } else if (s_policy.state() == Policy::St::Joining) {
      if (connectedNow()) {
        s_policy.joined(now);
        radio::linkBusy(false);
        CNT_INC(wifinet_joins);
        LOGI(TAG, "joined");
      } else if (s_reason) {  // access points refuse once now and then: ask again before believing it
        const uint8_t r = s_reason;
        if (s_joinTries++ < JOIN_TRIES) joinPicked();
        else {
          LOGW(TAG, "join failed (reason %u)", r);
          s_policy.joinFailed(now, passwordReason(r));
        }
      }
    } else if (s_policy.state() == Policy::St::Joined) {
      if (!connectedNow()) {
        LOGI(TAG, "network gone (reason %u)", s_reason);
        s_policy.lost(now);
      } else {
        clockStep();
        check = mayBlock && s_policy.checkOnly();
      }
    }
    if (!s_policy.trying() && s_cand.psk[0]) wipePsk();
    if (s_policy.state() == Policy::St::Idle && s_list != List::Running) {
      radioOff();
      radio::linkBusy(false);
      if (before == Policy::St::Joined) LOGI(TAG, "Wi-Fi left");
    }
    s_use = s_policy.useWifi();
  }
  if (!check) return;
  const bool ok = serverReachable(cfg().mqtt_host, cfg().mqtt_port);
  Lock l;
  if (!s_policy.trying()) ok ? s_policy.serverUp(millis()) : s_policy.serverFailed(millis());
  else if (!ok) s_policy.serverFailed(millis());
  else if (s_policy.tryJoined() && org == s_candOrg) {  // it works: only now it is saved
    const size_t i = addNet(s_cfg, s_cand, org.c_str());
    save();
    s_policy.tryOk(millis(), i, s_cfg.n);
    s_mine = true;
    LOGI(TAG, "tried network works, saved (%u networks)", s_cfg.n);
  }
  s_use = s_policy.useWifi();
}

bool useWifi() { return s_use; }

void serverUp() { Lock l; s_policy.serverUp(millis()); }
void serverFailed() {
  Lock l;
  s_policy.serverFailed(millis());
  s_use = s_policy.useWifi();
}
bool trialDue(bool lte) { Lock l; return s_policy.trialDue(millis(), lte); }
void trialStart() {
  Lock l;
  s_policy.trialStart(millis());
  s_use = false;
}
void trialFailed() {
  Lock l;
  s_policy.trialFailed(millis());
  s_use = s_policy.useWifi();
}
bool trial() { Lock l; return s_policy.trial(); }
bool trialExpired() { Lock l; return s_policy.trialExpired(millis()); }

// ---------------------------------------------------------------- commands
static const char* stateText() {
  if (!s_cfg.on) return "off";
  switch (s_policy.state()) {
    case Policy::St::Idle: return "idle";
    case Policy::St::Scanning: return "searching";
    case Policy::St::Joining: return "joining";
    case Policy::St::Joined: return "joined";
  }
  return "?";
}

bool command(const std::string& line, const std::string& args, std::string& out) {
  char verb[8] = "";
  sscanf(line.c_str(), "%*s %7s", verb);
  for (char* p = verb; *p; p++) *p = (char)tolower((unsigned char)*p);
  const std::string org = e2ee::pinnedOrg();
  if (org.empty()) { out = "pair the tracker first"; return false; }
  Lock l;
  const bool mine = s_cfg.set && org == s_cfg.org;
  if (!strcmp(verb, "get")) {
    std::string t;
    if (s_cand.ssid[0] && org == s_candOrg) {
      t = ",\"try\":{\"ssid\":";
      jsonStr(t, s_cand.ssid);
      t += s_policy.trying() ? ",\"busy\":true}" : std::string(",\"busy\":false,\"st\":\"") + stateName(s_policy.result(CAND)) + "\"}";
    }
    if (!mine) { out = "{\"v\":1,\"set\":false" + t + "}"; return true; }
    NetState st[MAX_NETS];
    configJson(s_cfg, false, s_policy.results(st), out);
    out.pop_back();
    out += ",\"set\":true,\"state\":\"";
    out += stateText();
    out += s_policy.testing() ? "\",\"testing\":true" : "\",\"testing\":false";
    if (s_policy.state() == Policy::St::Joined && s_policy.pick() < s_cfg.n) {
      out += ",\"now\":{\"ssid\":";
      jsonStr(out, s_cfg.nets[s_policy.pick()].ssid);
      out += ",\"rssi\":" + std::to_string((int)WiFi.RSSI());
      out += mqtt::viaWifi() ? ",\"server\":true}" : ",\"server\":false}";
    }
    out += t + '}';
    return true;
  }
  if (!strcmp(verb, "seen")) {
    const bool done = s_list == List::Done;
    out = s_list == List::Wanted || s_list == List::Running ? "{\"v\":1,\"scanning\":true" : "{\"v\":1,\"scanning\":false";
    if (s_list == List::Failed) out += ",\"failed\":true";
    if (done) {
      out += ",\"age\":" + std::to_string((millis() - s_listAt) / 1000) + ",\"nets\":";
      seenJson(s_seen, s_seenN, out);
    }
    out += '}';
    return true;
  }
  if (!strcmp(verb, "scan") || !strcmp(verb, "try")) {
    if (sup::safeMode()) { out = "not available now, try again later"; return false; }
    if (radio::apActive()) { out = "the tracker's own Wi-Fi is in use: disconnect the phone from it first"; return false; }
    if (verb[0] == 's') {
      if (s_policy.trying()) { out = "busy"; return false; }
      if (s_list != List::Running) s_list = List::Wanted, s_listAt = millis();
      out = "looking for networks";
      return true;
    }
    Net n = {};
    std::string err;
    if (!parseTry(args.data(), args.size(), mine ? s_cfg : Config(), n, err)) { out = err; return false; }
    s_cand = n;
    snprintf(s_candOrg, sizeof s_candOrg, "%s", org.c_str());
    volatile char* p = n.psk;
    for (size_t i = 0; i < sizeof n.psk; i++) p[i] = 0;
    s_policy.tryNew(millis());
    out = "trying the network";
    LOGI(TAG, "trying a network");
    return true;
  }
  if (!strcmp(verb, "set")) {
    Config c;
    std::string err;
    if (!parseConfig(args.data(), args.size(), mine ? s_cfg : Config(), org.c_str(), c, err)) { out = err; return false; }
    bool same = mine && c.n == s_cfg.n;  // only switched on / off: what is known about them stays
    for (size_t i = 0; same && i < c.n; i++) same = c.nets[i] == s_cfg.nets[i];
    s_cfg = c;
    c.wipe();
    save();
    if (!same) { forgetTry(); s_policy.networks(s_cfg.n, millis()); }
    if (s_cfg.on && !same) s_policy.test(millis());
    out = "Wi-Fi settings saved";
    LOGI(TAG, "settings saved: %s, %u networks", s_cfg.on ? "on" : "off", s_cfg.n);
    return true;
  }
  if (!strcmp(verb, "test")) {
    if (!mine || !s_cfg.on || !s_cfg.n) { out = "switch it on and add a network first"; return false; }
    s_policy.test(millis());
    out = "checking the networks";
    return true;
  }
  if (!strcmp(verb, "clear")) {
    s_cfg.wipe();
    forgetTry();
    s_policy.networks(0, millis());
    save();
    out = "Wi-Fi settings cleared";
    LOGI(TAG, "settings cleared");
    return true;
  }
  out = "usage: wifi scan | seen | try | set | get | test | clear";
  return false;
}

void eraseAll() {
  Lock l;
  s_cfg.wipe();
  forgetTry();
  forgetList();
  s_policy.networks(0, millis());
  save();
}

bool configured() { Lock l; return s_cfg.set; }
void toJson(JsonObject o) {
  Lock l;
  o["st"] = stateText();
  o["nets"] = s_cfg.n;
  if (s_policy.state() == Policy::St::Joined) o["rssi"] = WiFi.RSSI();
}

void console(int argc, char**, Print& out) {
  if (argc > 1) { out.println("scan | seen | try | set | get | test | clear are E2EE commands (app or portal)"); return; }
  Lock l;
  out.printf("known Wi-Fi: %s%s, %u networks, joined %lu times\n", stateText(), s_mine || !s_cfg.set ? "" : " (other owner)",
             s_cfg.n, (unsigned long)g_cnt.wifinet_joins);
  if (s_policy.state() == Policy::St::Joined) out.printf("  signal %d dBm, server over Wi-Fi: %s\n", (int)WiFi.RSSI(), mqtt::viaWifi() ? "yes" : "no");
  for (size_t i = 0; i < s_cfg.n; i++)
    out.printf("  %u: %s\n", (unsigned)i + 1, stateName(s_policy.result(i)));  // results, never names
}

}  // namespace uplink
