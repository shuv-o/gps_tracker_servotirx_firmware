#include "services/mqtt_client.h"
#include <Preferences.h>
#include <freertos/queue.h>
#include "core/clock.h"
#include "core/config.h"
#include "core/counters.h"
#include "core/deadline.h"
#include "core/log.h"
#include "core/msgbus.h"
#include "core/supervisor.h"
#include "services/cellular.h"
#include "services/net_logic.h"
#include "services/uplink/server_ca.h"
#include "services/uplink/uplink.h"
#include "services/uplink/wifi_net.h"

namespace mqtt {

static const char* TAG = "MQTT";

enum class St : uint8_t { Stopped, Connected };
static volatile St s_st = St::Stopped;
static volatile bool s_wifi = false;     // the connection runs over the Wi-Fi (services/uplink)
static uint32_t s_wifiNextMs = 0;
// CMQTTSTART done. Starts true: after an ESP32 reboot the modem may still hold the old
// session (it keeps running and answers keep-alives by itself), so the first connect
// stops it cleanly instead of failing once on "already started / client in use".
static bool s_started = true;
static uint32_t s_nextAttemptMs = 0;
static uint32_t s_fails = 0;
static uint32_t s_netFails = 0;         // of these, on the current network (cell::networkReady)
static uint8_t s_broker = 0;            // 0 primary, 1 fallback
static uint32_t s_connectedSince = 0;
static volatile bool s_lost = false;
static int s_lastLostCause = 0;
static char s_lastError[48] = "";
static ConnectedHook s_hook = nullptr;
static QueueHandle_t s_cmdQ;
static bool s_healthyMarked = false;

void init() { s_cmdQ = xQueueCreate(6, sizeof(Inbound)); }
void setConnectedHook(ConnectedHook h) { s_hook = h; }
bool connected() { return s_st == St::Connected && !s_lost; }
const char* lastError() { return s_lastError; }
bool viaModem() { return connected() && !s_wifi; }
bool viaWifi() { return connected() && s_wifi; }
void wifiLost() { if (s_wifi) s_lost = true; }

void topic(char* out, size_t n, const char* suffix) {
  snprintf(out, n, "%s/%s/%s", cfg().topic_root, cell::deviceId(), suffix);
}

void onUrc(const char* line) {
  if (s_wifi && strncmp(line, "+CMQTTRX", 8)) return;  // the modem's client is not in use
  if (!strncmp(line, "+CMQTTCONNLOST", 14)) {
    sscanf(line, "+CMQTTCONNLOST: %*d,%d", &s_lastLostCause);
    s_lost = true;
  } else if (!strncmp(line, "+CMQTTNONET", 11)) {
    s_lost = true;
  }
}

// Subscribed topics (exact match): cmd (plaintext commands incl. keyupdate), pair
// (E2EE PairRequest) and e2e/cmd (E2EE CmdEnvelope). Payloads up to the 8 KB RX buffer;
// PairRequests / keyupdates (~0.6 KB) and command envelopes no longer fit a fixed slot.
void onRx(const char* t, const char* payload, size_t len) {
  static const struct { const char* suffix; InKind kind; } SUBS[] = {
      {"cmd", InKind::Cmd}, {"pair", InKind::Pair}, {"e2e/cmd", InKind::E2eCmd}};
  char want[96];
  for (auto& s : SUBS) {
    topic(want, sizeof want, s.suffix);
    if (strcmp(t, want)) continue;
    Inbound in{s.kind, len, (char*)(psramFound() ? ps_malloc(len + 1) : malloc(len + 1))};
    if (!in.data) { LOGW(TAG, "no memory for incoming %s", s.suffix); return; }
    memcpy(in.data, payload, len);
    in.data[len] = 0;
    if (xQueueSend(s_cmdQ, &in, 0) != pdTRUE) {
      LOGW(TAG, "inbound queue full, %s dropped", s.suffix);
      free(in.data);
    }
    return;
  }
  LOGW(TAG, "message on unexpected topic %s", t);
}

bool popInbound(Inbound& in) { return xQueueReceive(s_cmdQ, &in, 0) == pdTRUE; }

void release(Inbound& in) {
  free(in.data);
  in.data = nullptr;
}

// ---- remote password change (docs/MQTT_PROTOCOL.md "Remote password change") ----
// Rule: the tracker must never lock itself out. mqtt_pass_old (NVS) is the password of
// the session that received `mqtt newpass` - proven good. Until a login succeeds, the
// new password is tried first; after NEWPASS_TRIES CONNECT failures in a row the old one
// is tried, then they alternate (a network outage must not pin the wrong one).
static const uint8_t NEWPASS_TRIES = 3;
static volatile bool s_usingOld = false;  // current/next CONNECT uses mqtt_pass_old
static uint8_t s_newPassFails = 0;

static bool validPassword(const char* p) {
  size_t n = strlen(p);
  if (n < 8 || n > 63) return false;
  for (size_t i = 0; i < n; i++) {
    char ch = p[i];
    if (!(isalnum((unsigned char)ch) || ch == '-' || ch == '_' || ch == '.' || ch == '~')) return false;
  }
  return true;
}

bool setNewPassword(const char* pw, String& err) {
  if (!pw || !validPassword(pw)) {
    err = "password must be 8-63 characters of A-Z a-z 0-9 - _ . ~";
    return false;
  }
  if (!connected()) {
    err = "not connected - only a connected session proves the current password";
    return false;
  }
  Config& c = config::mut();
  char good[sizeof c.mqtt_pass_old];
  strlcpy(good, s_usingOld && c.mqtt_pass_old[0] ? c.mqtt_pass_old : c.mqtt_pass, sizeof good);
  strlcpy(c.mqtt_pass_old, good, sizeof c.mqtt_pass_old);
  strlcpy(c.mqtt_pass, pw, sizeof c.mqtt_pass);
  memset(good, 0, sizeof good);
  config::save();
  s_usingOld = false;
  s_newPassFails = 0;
  LOGI(TAG, "new MQTT password stored; the previous one stays as fallback until a login succeeds");
  return true;
}

// After a successful CONNECT: finish a pending change (keep the accepted password only).
static void credentialAccepted() {
  Config& c = config::mut();
  if (!c.mqtt_pass_old[0]) { s_usingOld = false; return; }
  const bool rolledBack = s_usingOld;
  if (rolledBack) strlcpy(c.mqtt_pass, c.mqtt_pass_old, sizeof c.mqtt_pass);
  memset(c.mqtt_pass_old, 0, sizeof c.mqtt_pass_old);
  config::save();
  s_usingOld = false;
  s_newPassFails = 0;
  if (rolledBack) LOGW(TAG, "new MQTT password was refused; back on the previous password");
  else LOGI(TAG, "new MQTT password accepted; previous password erased");
  bus::event("mqtt_cred", rolledBack ? "{\"state\":\"rolled_back\"}" : "{\"state\":\"confirmed\"}");
}

// After a failed CONNECT while a change is pending: decide which password to try next.
static void credentialFailed() {
  if (!cfg().mqtt_pass_old[0]) return;
  if (!s_usingOld) {
    if (++s_newPassFails >= NEWPASS_TRIES) {
      s_usingOld = true;
      LOGW(TAG, "login with the new password failed %u times - trying the previous one", (unsigned)s_newPassFails);
    }
  } else {
    s_usingOld = false;  // old failed too (network?): alternate, give the new one another round
    s_newPassFails = 0;
  }
}

uint32_t failStreak() { return s_fails; }
uint32_t netFails() { return s_netFails; }

static uint32_t s_session = 0, s_sessionsThisBoot = 0;
uint32_t session() { return s_session; }

static void hardStop(AtChannel& at) {
  at.cmdUrc(8000, "+CMQTTDISC", nullptr, 0, nullptr, "AT+CMQTTDISC=0,60");
  at.cmd(3000, nullptr, "AT+CMQTTREL=0");
  at.cmdUrc(8000, "+CMQTTSTOP", nullptr, 0, nullptr, "AT+CMQTTSTOP");
  s_started = false;
}

static void onConnectFail(const char* why) {
  strlcpy(s_lastError, why, sizeof s_lastError);
  s_fails++;
  CNT_INC(mqtt_connect_fail);
  s_netFails++;
  uint32_t backoff = netlogic::retryS(s_netFails);
  backoff += esp_random() % (backoff / 4 + 1);
  s_nextAttemptMs = after(backoff * 1000);
  LOGW(TAG, "connect failed (%s), attempt %lu, retry in %lu s", why, (unsigned long)s_fails, (unsigned long)backoff);
  if (s_fails % 3 == 0 && cfg().mqtt_host2[0]) {
    s_broker ^= 1;
    CNT_INC(broker_failovers);
    LOGW(TAG, "switching to %s broker", s_broker ? "fallback" : "primary");
  }
  cell::dataFailure("mqtt connect", s_netFails);
}

// "Not provisioned" is not a connection failure: no failure counter, no broker failover
// and above all no cell::dataFailure() - that would escalate modem recovery (up to
// power-cycling the modem) for a tracker that is simply waiting for credentials.
static void notConfigured(const char* why) {
  if (strcmp(s_lastError, why)) LOGW(TAG, "not connecting: %s", why);
  strlcpy(s_lastError, why, sizeof s_lastError);
  s_nextAttemptMs = after(60000);  // re-check the config once a minute
}

static bool sendWithPrompt(AtChannel& at, const char* data, size_t len, const char* fmtCmd, int a, int b) {
  char c[48];
  snprintf(c, sizeof c, fmtCmd, a, b);
  return at.cmdData(10000, data, len, nullptr, "%s", c) == At::OK;
}

// Next session number and the last will that carries it.
static void newSession(char* will, size_t n) {
  s_session = sup::bootCount() * 1000u + (++s_sessionsThisBoot % 1000u);
  snprintf(will, n, "{\"online\":false,\"s\":%lu}", (unsigned long)s_session);
}

static void nowConnected(AtChannel& at, bool wifi) {
  s_wifi = wifi;
  s_st = St::Connected;
  s_lost = false;
  s_fails = 0;
  if (!wifi) s_netFails = 0;
  s_connectedSince = millis();
  s_healthyMarked = false;
  s_lastError[0] = 0;
  CNT_INC(mqtt_connects);
  LOGI(TAG, "connected to %s broker over %s", s_broker ? "fallback" : "primary", wifi ? "Wi-Fi" : "mobile data");
  credentialAccepted();
  if (wifi) uplink::serverUp();
  else cell::dataSuccess();
  if (s_hook) s_hook(at);
}

// ---- is it our server? (net_logic.h ServerCheck)
// The modem gets the root certificate once (its own file system) and checks the server's chain
// against it, in TLS context 1. Context 0 = the way without a check, as in every release before;
// HTTP (updates are signed, position requests) uses it too.
static netlogic::ServerCheck s_check;
static bool s_checked = false;  // the present connection
static const char* const CA_FILE = "svx-isrg-x1.pem";

static uint32_t serverHash() {  // the proof belongs to one server
  uint32_t h = 2166136261u;
  for (const char* p : {cfg().mqtt_host, cfg().mqtt_host2})
    for (; *p; p++) h = (h ^ (uint8_t)*p) * 16777619u;
  return h ? h : 1;
}
static void loadCheck() {
  static uint32_t loadedFor = 0;
  const uint32_t h = serverHash();
  if (loadedFor == h) return;
  loadedFor = h;
  s_check.forget();
  Preferences nv;
  if (nv.begin("srvcheck", true)) {
    s_check.load(nv.getUInt("proven", 0) == h);
    nv.end();
  }
}
static void saveCheck() {
  Preferences nv;
  if (nv.begin("srvcheck", false)) {
    nv.putUInt("proven", serverHash());
    nv.end();
  }
  LOGI(TAG, "server certificate checked - from now on required");
}

static bool installCa(AtChannel& at) {
  AtResp r;
  if (at.cmd(5000, &r, "AT+CCERTLIST") == At::OK && r.has(CA_FILE)) return true;
  static const char END[] = "-----END CERTIFICATE-----\n";
  const char* end = strstr(uplink::SERVER_CA, END);  // first of the bundle: ISRG Root X1
  if (!end) return false;
  const size_t n = (size_t)(end - uplink::SERVER_CA) + sizeof END - 1;
  const bool ok = at.cmdData(10000, uplink::SERVER_CA, n, nullptr, "AT+CCERTDOWN=\"%s\",%u", CA_FILE, (unsigned)n) == At::OK;
  LOGI(TAG, "root certificate %s", ok ? "stored in the modem" : "not accepted by the modem");
  return ok;
}

static bool setTls(AtChannel& at, int ctx, bool check, int negotiate) {
  if (at.cmd(3000, nullptr, "AT+CSSLCFG=\"sslversion\",%d,4", ctx) != At::OK ||
      at.cmd(3000, nullptr, "AT+CSSLCFG=\"authmode\",%d,%d", ctx, check ? 1 : 0) != At::OK ||
      at.cmd(3000, nullptr, "AT+CSSLCFG=\"ignorelocaltime\",%d,1", ctx) != At::OK ||
      at.cmd(3000, nullptr, "AT+CSSLCFG=\"negotiatetime\",%d,%d", ctx, negotiate) != At::OK ||
      at.cmd(3000, nullptr, "AT+CSSLCFG=\"enableSNI\",%d,1", ctx) != At::OK)
    return false;
  return !check || at.cmd(3000, nullptr, "AT+CSSLCFG=\"cacert\",%d,\"%s\"", ctx, CA_FILE) == At::OK;
}

static bool connectNow(AtChannel& at) {
  const Config& c = cfg();
  const char* host = s_broker ? c.mqtt_host2 : c.mqtt_host;
  int port = s_broker ? c.mqtt_port2 : c.mqtt_port;
  if (!host[0]) { notConfigured("no broker host configured"); return false; }
  // Never connect anonymously: a tracker without credentials would publish to whatever
  // accepts it. Provision with `config set mqtt_user <IMEI>` / `config set mqtt_pass ...`.
  if (!c.mqtt_user[0] || !c.mqtt_pass[0]) {
    notConfigured("no MQTT credentials (mqtt_user/mqtt_pass)");
    return false;
  }
  if (!c.mqtt_tls) LOGW(TAG, "MQTT without TLS: credentials and data are sent unencrypted");

  if (s_started) hardStop(at);
  // The TLS context is configured BEFORE AT+CMQTTSTART, in the order of SIMCom's
  // "SIM7672X Series MQTT(S) Application Note" §3.2/3.3, and every result is checked
  // (a silently rejected setting used to surface only later as "handshake fail").
  //   sslversion 4      = all versions, the documented default (server picks TLS 1.2)
  //   authmode 1 / 0    = check the server against our root certificate / do not (setTls)
  //   ignorelocaltime 1 = no certificate time check (clock may be unset at boot)
  //   negotiatetime     = TLS handshake timeout: 2G (GPRS/EDGE) needs far longer than
  //                       LTE for a multi-KB certificate chain; 300 s is the maximum
  //   enableSNI 1       = required: the broker sits behind Traefik, which routes by SNI
  loadCheck();
  bool check = c.mqtt_tls && s_check.want(millis());
  if (c.mqtt_tls) {
    const int negotiate = netlogic::tlsS(cell::onGsm(), s_netFails);
    if (check && (!installCa(at) || !setTls(at, 1, true, negotiate))) {
      if (s_check.proven()) { onConnectFail("server check not possible"); return false; }
      s_check.result(true, false, millis());
      check = false;
    }
    if (!check && !setTls(at, 0, false, negotiate)) {
      onConnectFail("TLS context config rejected");
      return false;
    }
  }
  char urc[64];
  At r = at.cmdUrc(12000, "+CMQTTSTART:", urc, sizeof urc, nullptr, "AT+CMQTTSTART");
  if (r != At::OK && !strstr(urc, "23")) {   // 23 = already started
    // stale session from a previous run: stop and retry once
    hardStop(at);
    r = at.cmdUrc(12000, "+CMQTTSTART:", urc, sizeof urc, nullptr, "AT+CMQTTSTART");
    if (r != At::OK) { onConnectFail("CMQTTSTART"); return false; }
  }
  s_started = true;

  char clientId[48];
  snprintf(clientId, sizeof clientId, "ft-%s", cell::deviceId());
  if (at.cmd(5000, nullptr, "AT+CMQTTACCQ=0,\"%s\",%d", clientId, c.mqtt_tls ? 1 : 0) != At::OK) {
    // the client of the session before the network was lost is still in use: free it now
    // instead of losing a whole attempt
    hardStop(at);
    if (at.cmdUrc(12000, "+CMQTTSTART:", urc, sizeof urc, nullptr, "AT+CMQTTSTART") == At::OK) s_started = true;
    if (!s_started || at.cmd(5000, nullptr, "AT+CMQTTACCQ=0,\"%s\",%d", clientId, c.mqtt_tls ? 1 : 0) != At::OK) {
      onConnectFail("CMQTTACCQ");
      return false;
    }
  }
  // MQTT protocol version: the A76XX default is MQTT 3.1 (protocol name "MQIsdp", level 3)
  // per the A76XX AT Command Manual (AT+CMQTTCFG "version": 3 = MQTT 3.1, the default;
  // 4 = MQTT 3.1.1). Our broker - like most current brokers - speaks 3.1.1 and drops a
  // 3.1 CONNECT, which the modem reports as "+CMQTTCONNECT: 0,15" (require connection
  // fail) right after a successful TLS handshake. Must be set after CMQTTACCQ.
  if (at.cmd(3000, nullptr, "AT+CMQTTCFG=\"version\",0,4") != At::OK) {
    onConnectFail("CMQTTCFG version");
    return false;
  }
  // bind client 0 to the SSL context (after ACCQ, as documented)
  if (c.mqtt_tls && at.cmd(3000, nullptr, "AT+CMQTTSSLCFG=0,%d", check ? 1 : 0) != At::OK) {
    onConnectFail("CMQTTSSLCFG");
    return false;
  }

  // Last will on the status topic, stamped with this session's number. The broker sends
  // the will of a session that died without DISCONNECT only after the keepalive timeout
  // (~1.5 x keepalive) - often AFTER this tracker has already reconnected (seen on 2G->LTE
  // switches). SIMCom's AT+CMQTTWILLMSG has no retain flag, so the late will reaches live
  // subscribers but not the retained copy; with "s" the portal can tell it is stale.
  char t[96], will[96];
  newSession(will, sizeof will);
  topic(t, sizeof t, "status");
  if (!sendWithPrompt(at, t, strlen(t), "AT+CMQTTWILLTOPIC=%d,%d", 0, (int)strlen(t)) ||
      !sendWithPrompt(at, will, strlen(will), "AT+CMQTTWILLMSG=%d,%d,1", 0, (int)strlen(will))) {
    LOGW(TAG, "could not set last will");
  }

  // +CMQTTCONNECT arrives after TCP + TLS handshake + MQTT CONNACK. On 2G the TLS part
  // alone can take minutes, so the wait must exceed negotiatetime (else we abandon a
  // connect the modem is still completing and the next attempt collides with it).
  const bool gsm = cell::onGsm();
  const uint32_t connectWait = c.mqtt_tls ? (netlogic::tlsS(gsm, s_netFails) + 20) * 1000 : (gsm ? 90000 : 45000);
  LOGI(TAG, "connecting %s:%d (%s, %s)", host, port, c.mqtt_tls ? "tls" : "tcp", gsm ? "2G" : "LTE");
  if (s_usingOld && !c.mqtt_pass_old[0]) s_usingOld = false;
  const char* pass = s_usingOld ? c.mqtt_pass_old : c.mqtt_pass;
  if (c.mqtt_user[0])
    r = at.cmdUrc(connectWait, "+CMQTTCONNECT:", urc, sizeof urc, nullptr, "AT+CMQTTCONNECT=0,\"tcp://%s:%d\",%ld,1,\"%s\",\"%s\"",
                  host, port, (long)c.mqtt_keepalive, c.mqtt_user, pass);
  else
    r = at.cmdUrc(connectWait, "+CMQTTCONNECT:", urc, sizeof urc, nullptr, "AT+CMQTTCONNECT=0,\"tcp://%s:%d\",%ld,1", host,
                  port, (long)c.mqtt_keepalive);
  int cid = -1, err = -1;
  sscanf(urc, "+CMQTTCONNECT: %d,%d", &cid, &err);
  if (r != At::OK || err != 0) {
    char why[96];
    snprintf(why, sizeof why, "CONNECT err %d (%s)%s", err, at.lastError(), check ? " checked" : "");
    s_check.result(check, false, millis());
    credentialFailed();
    onConnectFail(why);
    return false;
  }

  // subscribe to commands, E2EE pairing and E2EE commands (exact topics, QoS 1). The
  // SUBACK round trip is seconds on GPRS/EDGE (measured 3-9 s for a command round trip on
  // Robi 2G), so allow 30 s per topic there; 10 s on LTE.
  const uint32_t subWait = gsm ? 30000 : 10000;
  bool sub = true;
  for (const char* s : {"cmd", "pair", "e2e/cmd"}) {
    topic(t, sizeof t, s);
    sub = sub && sendWithPrompt(at, t, strlen(t), "AT+CMQTTSUB=%d,%d,1", 0, (int)strlen(t)) &&
          at.waitLine("+CMQTTSUB:", subWait, urc, sizeof urc) && strstr(urc, ",0");
  }
  if (!sub) {
    // without the command topic the device cannot be managed remotely: retry the whole session
    hardStop(at);
    onConnectFail("command subscribe failed");
    return false;
  }

  if (s_check.result(check, true, millis())) saveCheck();
  s_checked = check;
  nowConnected(at, false);
  return true;
}

// Over the Wi-Fi. TLS only, and the server has to prove who it is (wifi_net.h). A failure
// says nothing about mobile data: no broker failover, no cell::dataFailure().
static void connectWifi(AtChannel& at) {
  const Config& c = cfg();
  const char* bad = !c.mqtt_host[0] ? "no broker host configured"
                    : !c.mqtt_user[0] || !c.mqtt_pass[0] ? "no MQTT credentials (mqtt_user/mqtt_pass)"
                    : !c.mqtt_tls ? "Wi-Fi needs mqtt_tls=1"
                    : strlen(cell::deviceId()) != 15 ? "IMEI not known yet"
                                                     : nullptr;
  if (bad) {
    if (strcmp(s_lastError, bad)) LOGW(TAG, "not connecting over Wi-Fi: %s", bad);
    strlcpy(s_lastError, bad, sizeof s_lastError);
    s_wifiNextMs = after(10000);
    return;
  }
  char clientId[48], status[96], will[96], t[3][96], why[sizeof s_lastError] = "";
  snprintf(clientId, sizeof clientId, "ft-%s", cell::deviceId());
  newSession(will, sizeof will);
  topic(status, sizeof status, "status");
  topic(t[0], sizeof t[0], "cmd");
  topic(t[1], sizeof t[1], "pair");
  topic(t[2], sizeof t[2], "e2e/cmd");
  const char* const subs[] = {t[0], t[1], t[2]};
  if (s_usingOld && !c.mqtt_pass_old[0]) s_usingOld = false;
  LOGI(TAG, "connecting %s:%ld (tls, Wi-Fi)", c.mqtt_host, (long)c.mqtt_port);
  const uplink::Session s{c.mqtt_host, clientId, c.mqtt_user, s_usingOld ? c.mqtt_pass_old : c.mqtt_pass, status, will,
                          (int)c.mqtt_port, (int)c.mqtt_keepalive};
  if (uplink::mqttOpen(s, subs, 3, why, sizeof why)) {
    s_broker = 0;
    nowConnected(at, true);
    return;
  }
  strlcpy(s_lastError, why, sizeof s_lastError);
  s_fails++;
  CNT_INC(mqtt_connect_fail);
  LOGW(TAG, "%s", why);
  credentialFailed();
  s_wifiNextMs = after(5000);
  uplink::serverFailed();
}

void poll(AtChannel& at) {
  if (s_wifi && s_st == St::Connected && !uplink::useWifi()) {  // back to mobile data, or the network is gone
    uplink::mqttClose(!s_lost);
    s_st = St::Stopped;
    s_wifi = s_lost = false;
    networkReady();
    LOGI(TAG, "left the Wi-Fi");
  }
  if (s_lost && s_st == St::Connected) {
    if (s_wifi) uplink::mqttClose(false);
    s_st = St::Stopped;
    CNT_INC(mqtt_conn_lost);
    if (s_wifi) LOGW(TAG, "connection over Wi-Fi lost");
    else LOGW(TAG, "connection lost (cause %d)", s_lastLostCause);
    // cause (since 1.8.7): the modem's +CMQTTCONNLOST code, 0 = noticed by the tracker itself
    char d[48];
    snprintf(d, sizeof d, "{\"cause\":%d,\"via\":\"%s\"}", s_wifi ? 0 : s_lastLostCause, s_wifi ? "wifi" : "cell");
    s_lastLostCause = 0;
    s_wifi = false;
    s_nextAttemptMs = s_wifiNextMs = after(1000);
    bus::event("mqtt_lost", d);
  }
  if (s_st == St::Connected) {
    // confirm a freshly installed OTA image once we have been connected for 30 s
    if (!s_healthyMarked && millis() - s_connectedSince > 30000) {
      s_healthyMarked = true;
      sup::markHealthy();
    }
    return;
  }
  if (!uplink::useWifi() || !due(s_wifiNextMs)) return;
  s_lost = false;
  connectWifi(at);
}

void step(AtChannel& at, bool mayConnect) {
  if (s_st == St::Connected || uplink::useWifi() || !mayConnect || !due(s_nextAttemptMs)) return;
  s_lost = false;
  connectNow(at);
}

void networkLost() {
  if (!s_wifi) {
    if (s_st == St::Connected) CNT_INC(mqtt_conn_lost);
    s_st = St::Stopped;
  }
  s_started = false;  // modem stack is gone with the network / reset
  s_nextAttemptMs = after(2000);
}

void networkReady() {
  s_netFails = 0;
  s_nextAttemptMs = 0;
}

void reconnectNow() {
  s_lost = true;
  s_nextAttemptMs = s_wifiNextMs = 0;
}

void disconnect(AtChannel& at) {
  if (s_started) hardStop(at);
  if (!s_wifi) s_st = St::Stopped;
}

bool publish(AtChannel& at, const char* suffix, const char* payload, size_t len, uint8_t qos, bool retain) {
  if (!connected()) return false;
  char t[96];
  topic(t, sizeof t, suffix);
  if (s_wifi) {
    const bool sent = uplink::mqttPublish(t, payload, len, qos, retain);
    if (sent) CNT_INC(mqtt_pub_ok);
    else {
      CNT_INC(mqtt_pub_fail);
      LOGW(TAG, "publish %s over Wi-Fi failed", suffix);
      s_lost = true;
    }
    return sent;
  }
  char urc[48] = "";
  bool ok = sendWithPrompt(at, t, strlen(t), "AT+CMQTTTOPIC=%d,%d", 0, (int)strlen(t)) &&
            sendWithPrompt(at, payload, len, "AT+CMQTTPAYLOAD=%d,%d", 0, (int)len) &&
            at.cmdUrc(qos ? 20000 : 8000, "+CMQTTPUB:", urc, sizeof urc, nullptr, "AT+CMQTTPUB=0,%d,60%s", qos,
                      retain ? ",1" : "") == At::OK &&
            strstr(urc, ",0") != nullptr;
  if (ok) {
    CNT_INC(mqtt_pub_ok);
    LOGD(TAG, "pub %s (%u B)", suffix, (unsigned)len);
  } else {
    CNT_INC(mqtt_pub_fail);
    strlcpy(s_lastError, at.lastError(), sizeof s_lastError);
    LOGW(TAG, "publish %s failed: %s %s", suffix, at.lastError(), urc);
    s_lost = true;  // force a clean reconnect
  }
  return ok;
}

void toJson(JsonObject o) {
  o["conn"] = connected();
  if (connected()) o["via"] = s_wifi ? "wifi" : "cell";
  // was the server's certificate checked? over Wi-Fi always (since 1.8.6)
  if (connected()) o["srv"] = s_wifi || s_checked ? "checked" : "unchecked";
  o["broker"] = s_broker;
  o["host"] = s_broker ? cfg().mqtt_host2 : cfg().mqtt_host;
  o["up_s"] = connected() ? (millis() - s_connectedSince) / 1000 : 0;
  o["fails"] = s_fails;
  if (s_lastError[0]) o["err"] = s_lastError;
}

void print(Print& out) {
  const Config& c = cfg();
  out.printf("MQTT %s%s  broker=%s (%s:%ld)  connected %lus  fails=%lu  last error='%s'\n",
             connected() ? "CONNECTED" : "disconnected", viaWifi() ? " (Wi-Fi)" : "", s_broker ? "fallback" : "primary",
             s_broker ? c.mqtt_host2 : c.mqtt_host, (long)(s_broker ? c.mqtt_port2 : c.mqtt_port),
             connected() ? (unsigned long)((millis() - s_connectedSince) / 1000) : 0UL, (unsigned long)s_fails,
             s_lastError);
  char t[96];
  topic(t, sizeof t, "#");
  out.printf("topics: %s\n", t);
}

}  // namespace mqtt
