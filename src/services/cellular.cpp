#include "services/cellular.h"
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <memory>
#include "board_pins.h"
#include "core/clock.h"
#include "core/config.h"
#include "core/counters.h"
#include "core/deadline.h"
#include "core/log.h"
#include "core/privacy.h"
#include "core/msgbus.h"
#include "core/night_logic.h"
#include "core/supervisor.h"
#include "core/watch_logic.h"
#include "drivers/modem_hw.h"
#include "services/commands.h"
#include "services/e2ee/e2ee.h"
#include "services/gnss.h"
#include "services/immob/immob.h"
#include "services/local/local_link.h"
#include "services/mqtt_client.h"
#include "services/net_logic.h"
#include "services/obd/obd.h"
#include "services/offline_store.h"
#include "services/ota.h"
#include "services/phone.h"
#include "services/power.h"
#include "services/reporter.h"
#include "services/uplink/uplink.h"

namespace cell {

static const char* TAG = "NET";
static AtChannel s_at;
static TaskHandle_t s_task = nullptr;
static int s_hb = -1;
static SemaphoreHandle_t s_mtx;
static NetInfo s_info{};
static char s_devId[24] = "";

// state machine
static NetPhase s_phase = NetPhase::Off;
static uint32_t s_phaseSince = 0;
static uint8_t s_level = 0;              // recovery level reached
static uint32_t s_backoffUntil = 0;
static uint8_t s_powerCycles = 0;
static uint32_t s_nextRefresh = 0, s_nextSlow = 0, s_nextClock = 0;
static uint32_t s_regLostSince = 0;
static uint8_t s_atFailStreak = 0;
static netlogic::RatPolicy s_rat;         // 4G / 2G choice, only used with rat_mode 0
static netlogic::FailLog s_failLog;
static uint32_t s_inetOkMs = 0;           // the internet answered (HTTP 204) at this time
static bool s_inetOk = false;
static uint32_t s_brokerTryAt = 0;        // next time 2G may be tried although the internet works
static uint32_t s_nextRegPoll = 0;
static uint8_t s_attachBounces = 0;       // registration lost while attaching, in a row
static uint32_t s_mqttOkSince = 0;
static volatile uint8_t s_forceLevel = 0;
static bool s_ratDirty = true;            // apply AT+CNMP on the next Register pass
static volatile int8_t s_ratRequest = -1; // rat mode change requested by another task
static uint32_t s_curBaud = 115200;
static void handleRatRequest();
static void endProbe(const char* why);

// URC flags
static volatile bool f_modemRebooted = false, f_simLost = false, f_pdpLost = false, f_timeUpdate = false;
static volatile bool f_dataFailure = false;
static volatile bool f_test2G = false;    // console `rat test2g`
static char s_dataFailWhy[48];

struct JobBox {
  Job fn;
  SemaphoreHandle_t done;
  JobBox() : done(xSemaphoreCreateBinary()) {}
  ~JobBox() { vSemaphoreDelete(done); }
};
static QueueHandle_t s_jobQ;

struct Lock {
  Lock() { xSemaphoreTake(s_mtx, portMAX_DELAY); }
  ~Lock() { xSemaphoreGive(s_mtx); }
};

const char* phaseName(NetPhase p) {
  switch (p) {
    case NetPhase::Off:      return "off";
    case NetPhase::PowerOn:  return "power_on";
    case NetPhase::Sync:     return "at_sync";
    case NetPhase::Sim:      return "sim";
    case NetPhase::Register: return "registering";
    case NetPhase::Attach:   return "attaching";
    case NetPhase::Online:   return "online";
    case NetPhase::Recover:  return "recovering";
  }
  return "?";
}

const char* deviceId() { return s_devId; }
bool onGsm() { return !strncmp(s_info.rat, "GSM", 3) || (s_rat.forced2G() && !s_rat.probing()); }
bool online() { return s_phase == NetPhase::Online; }

static void setPhase(NetPhase p) {
  if (p != s_phase) LOGI(TAG, "%s -> %s", phaseName(s_phase), phaseName(p));
  if (p == NetPhase::Register) { s_ratDirty = true; s_nextRegPoll = 0; }
  s_phase = p;
  s_phaseSince = millis();
  Lock l;
  s_info.phase = p;
  s_info.dataUp = p == NetPhase::Online;
  s_info.phaseSinceMs = millis();
  if (p == NetPhase::Online) s_info.onlineSinceMs = millis();
}

static uint32_t inPhaseMs() { return millis() - s_phaseSince; }

static void failNote(const char* why) {
  Lock l;
  strlcpy(s_info.lastFailure, why, sizeof s_info.lastFailure);
}

// ------------------------------------------------------------------ URCs
static void onUrc(const char* line) {
  if (!strncmp(line, "+CMQTT", 6)) { mqtt::onUrc(line); return; }
  if (line[0] == '$') { gnss::onNmea(line); return; }  // GSV sky window (never logged: NMEA)
  if (!strcmp(line, "RDY") || !strncmp(line, "*ATREADY", 8)) {
    if (s_phase > NetPhase::Sync) f_modemRebooted = true;
  } else if (!strncmp(line, "+CPIN: NOT", 10) || !strncmp(line, "+CPIN: SIM REMOVED", 18)) {
    f_simLost = true;
  } else if (!strncmp(line, "+CGEV:", 6) && (strstr(line, "DEACT") || strstr(line, "DETACH"))) {
    f_pdpLost = true;
  } else if (!strncmp(line, "+CTZV", 5) || !strncmp(line, "*PSUTTZ", 7)) {
    f_timeUpdate = true;
  } else if (phone::onUrc(line)) {  // RING / +CLIP / +CMTI: handled in phone::step
  }
  LOGD(TAG, "URC %s",
       privacy::personalAtLine(line) || (privacy::active() && privacy::sensitiveAtLine(line)) ? privacy::REDACTED : line);
}

static void onMqttRx(const char* topic, const char* payload, size_t len) { mqtt::onRx(topic, payload, len); }

// ------------------------------------------------------------------ helpers
static int regStat(const char* q, const char* prefix) {
  AtResp r;
  char v[48];
  if (s_at.cmd(3000, &r, "%s", q) != At::OK || !r.get(prefix, v, sizeof v)) return -1;
  const char* c = strchr(v, ',');
  return c ? atoi(c + 1) : -1;
}
static bool isReg(int s) { return s == 1 || s == 5; }

static int splitCsv(char* s, char** tok, int max) {
  int n = 0;
  for (char* p = s; n < max;) {
    while (*p == ' ') p++;
    tok[n++] = p;
    char* c = strchr(p, ',');
    if (!c) break;
    *c = 0;
    p = c + 1;
  }
  return n;
}

static void unquote(char* s) {
  size_t n = strlen(s);
  if (n && s[n - 1] == '"') s[n - 1] = 0;
  if (s[0] == '"') memmove(s, s + 1, strlen(s));
}

static void readClock() {
  AtResp r;
  char v[40];
  if (s_at.cmd(2000, &r, "AT+CCLK?") != At::OK || !r.get("+CCLK:", v, sizeof v)) return;
  unquote(v);  // yy/MM/dd,hh:mm:ss+zz (zz = quarter hours)
  int y, mo, d, h, mi, s, tz = 0;
  char sign = '+';
  if (sscanf(v, "%d/%d/%d,%d:%d:%d%c%d", &y, &mo, &d, &h, &mi, &s, &sign, &tz) >= 6 && y >= 23 && y < 80) {
    uint32_t local = clockx::fromYmdHms(2000 + y, mo, d, h, mi, s);
    long off = (sign == '-' ? -1 : 1) * tz * 15L * 60L;
    clockx::set(local - off, clockx::NETWORK);
  }
}

static void readIdentity() {
  AtResp r;
  char model[24] = "", fw[40] = "", imei[20] = "";
  if (s_at.cmd(2000, &r, "AT+CGMM") == At::OK) r.first(model, sizeof model);
  if (s_at.cmd(2000, &r, "AT+CGMR") == At::OK) r.get("+CGMR:", fw, sizeof fw);
  if (!(s_at.cmd(2000, &r, "AT+SIMEI?") == At::OK && r.get("+SIMEI:", imei, sizeof imei)) &&
      s_at.cmd(2000, &r, "AT+CGSN") == At::OK)
    r.first(imei, sizeof imei);
  Lock l;
  if (model[0]) strlcpy(s_info.model, model, sizeof s_info.model);
  if (fw[0]) strlcpy(s_info.modemFw, fw, sizeof s_info.modemFw);
  if (imei[0]) strlcpy(s_info.imei, imei, sizeof s_info.imei);
  if (s_info.imei[0] && strcmp(s_devId, s_info.imei)) {
    strlcpy(s_devId, s_info.imei, sizeof s_devId);
    LOGI(TAG, "device id (IMEI) %s", s_devId);
  }
}

static void refreshSignal(bool slow) {
  AtResp r;
  char v[160];
  int csq = 99, rsrp = 0, rsrq = 0;
  bool ok = false;
  if (s_at.cmd(2000, &r, "AT+CSQ") == At::OK && r.get("+CSQ:", v, sizeof v)) { csq = atoi(v); ok = true; }
  char rat[12] = "", mccmnc[8] = "", tac[12] = "", band[20] = "";
  uint32_t cid = 0;
  if (s_at.cmd(2000, &r, "AT+CPSI?") == At::OK && r.get("+CPSI:", v, sizeof v)) {
    char* t[16];
    int n = splitCsv(v, t, 16);
    strlcpy(rat, t[0], sizeof rat);
    if (n > 4) { strlcpy(mccmnc, t[2], sizeof mccmnc); strlcpy(tac, t[3], sizeof tac); cid = strtoul(t[4], nullptr, 0); }
    if (!strcmp(rat, "LTE") && n > 6) strlcpy(band, t[6], sizeof band);
    else if (n > 5) strlcpy(band, t[5], sizeof band);
  }
  if (s_at.cmd(2000, &r, "AT+CESQ") == At::OK && r.get("+CESQ:", v, sizeof v)) {
    char* t[6];
    if (splitCsv(v, t, 6) == 6) {
      int q = atoi(t[4]), p = atoi(t[5]);
      if (p != 255) rsrp = -141 + p;
      if (q != 255) rsrq = (int)lround(-20 + q * 0.5);
    }
  }
  s_atFailStreak = ok ? 0 : s_atFailStreak + 1;
  {
    Lock l;
    s_info.csq = csq;
    s_info.rsrp = rsrp;
    s_info.rsrq = rsrq;
    if (rat[0]) strlcpy(s_info.rat, rat, sizeof s_info.rat);
    if (mccmnc[0]) strlcpy(s_info.mccmnc, mccmnc, sizeof s_info.mccmnc);
    if (tac[0]) strlcpy(s_info.tac, tac, sizeof s_info.tac);
    if (band[0]) strlcpy(s_info.band, band, sizeof s_info.band);
    if (cid) s_info.cellId = cid;
    s_info.forced2G = s_rat.forced2G();
    s_info.recoveryLevel = s_level;
  }
  if (!slow) return;
  float vb = 0;
  int temp = 0;
  if (s_at.cmd(2000, &r, "AT+CBC") == At::OK && r.get("+CBC:", v, sizeof v)) vb = atof(v);
  if (s_at.cmd(2000, &r, "AT+CPMUTEMP") == At::OK && r.get("+CPMUTEMP:", v, sizeof v)) temp = atoi(v);
  char op[24] = "";
  if (s_at.cmd(5000, &r, "AT+COPS?") == At::OK && r.get("+COPS:", v, sizeof v)) {
    char* t[4];
    if (splitCsv(v, t, 4) >= 3) { unquote(t[2]); strlcpy(op, t[2], sizeof op); }
  }
  Lock l;
  if (vb > 0) s_info.vbat = vb;
  s_info.modemTemp = temp;
  if (op[0]) strlcpy(s_info.op, op, sizeof s_info.op);
}

// ------------------------------------------------------------------ recovery
static void use2G(const char* why, bool serverTrial = false) {
  s_rat.fallback(millis(), cfg().lte_retry_s, serverTrial);
  CNT_INC(rat_fallbacks);
  char d[96];
  snprintf(d, sizeof d, "{\"from\":\"LTE\",\"to\":\"GSM\",\"why\":\"%s\"}", why);
  bus::event("rat_fallback", d);
  setPhase(NetPhase::Register);
}

static void recover(const char* why) {
  failNote(why);
  mqtt::networkLost();
  bool forced = s_forceLevel != 0;
  if (forced) { s_level = s_forceLevel - 1; s_forceLevel = 0; }

  // 2G was only another way to a server that does not answer on a working 4G: no step
  if (!forced && s_rat.serverTrial()) {
    LOGW(TAG, "server not reached over 2G either (%s): all networks again, no modem reset", why);
    s_rat.giveUp2G();
    setPhase(NetPhase::Register);
    return;
  }

  // 4G -> 2G failover: LTE registers but data keeps failing
  if (!forced && cfg().rat_mode == 0 && !s_rat.forced2G() && !s_rat.probing() && s_level >= 1 &&
      !strcmp(s_info.rat, "LTE")) {
    use2G(why);
    return;
  }
  // 2G failed too: search 4G and 2G again, together with the next recovery step
  if (s_rat.forced2G()) LOGW(TAG, "2G does not work either (%s): all networks again", why);
  s_rat.giveUp2G();

  if (s_level < 5) s_level++;
  LOGW(TAG, "RECOVERY L%u: %s", s_level, why);
  char d[96];
  snprintf(d, sizeof d, "{\"level\":%u,\"why\":\"%s\"}", s_level, why);
  bus::event("net_recovery", d);
  setPhase(NetPhase::Recover);

  switch (s_level) {
    case 1:
      CNT_INC(pdp_reattach);
      sup::report("modem", "reattach", "recovery ladder L1 (data session)");
      s_at.cmd(40000, nullptr, "AT+CGACT=0,1");
      setPhase(NetPhase::Attach);
      break;
    case 2:
      CNT_INC(radio_cycles);
      sup::report("modem", "radio_cycle", "recovery ladder L2 (CFUN 0/1)");
      s_at.cmd(15000, nullptr, "AT+CFUN=0");
      delay(3000);
      s_at.cmd(15000, nullptr, "AT+CFUN=1");
      setPhase(NetPhase::Register);
      break;
    case 3:
      CNT_INC(modem_soft_resets);
      sup::report("modem", "soft_reset", "recovery ladder L3");
      s_at.cmd(5000, nullptr, "AT+CRESET");
      delay(8000);
      setPhase(NetPhase::Sync);
      break;
    case 4:
      CNT_INC(modem_hard_resets);
      sup::report("modem", "hard_reset", "recovery ladder L4 (RESET pin)");
      modemhw::hardReset();
      delay(8000);
      setPhase(NetPhase::Sync);
      break;
    default: {
      CNT_INC(modem_power_cycles);
      s_at.cmd(5000, nullptr, "AT+CPOF");
      if (!modemhw::powerOffHard(12000)) {
        // STATUS stays on after AT+CPOF and a 3 s PWRKEY press (RESET already failed at
        // L4): the modem is latched up. Only removing its supply helps - the board has no
        // switch on the modem rail, so this needs a power cycle of the tracker (report it).
        LOGE(TAG, "modem refuses to power off");
        sup::report("modem", "stuck", "ignores AT, RESET and PWRKEY - needs a power cycle");
      } else {
        sup::report("modem", "power_cycle", "recovery ladder L5");
      }
      delay(5000);
      // keep power cycling, with growing pauses (2, 4, 8 min) to save power
      uint32_t mins = netlogic::powerPauseMin(s_powerCycles);
      if (s_powerCycles < 255) s_powerCycles++;
      s_backoffUntil = after(mins * 60000UL);
      LOGW(TAG, "modem power cycled; next full retry pause %lu min", (unsigned long)mins);
      setPhase(NetPhase::Off);
      break;
    }
  }
  gnss::modemReset();  // engine restarts with the modem
}

// ------------------------------------------------------------------ phases
static void initModem() {
  s_at.cmd(1000, nullptr, "ATE0");
  s_at.cmd(1000, nullptr, "AT+CMEE=2");
  s_at.cmd(1000, nullptr, "AT+CTZU=1");
  s_at.cmd(1000, nullptr, "AT+CREG=0");
  s_at.cmd(1000, nullptr, "AT+CEREG=0");
  s_at.cmd(1000, nullptr, "AT+CGREG=0");
  s_at.cmd(1000, nullptr, "AT+CGEREP=2,0");
  // SMS (PDU mode, SIM storage, +CMTI) and caller id are applied by phone::step once the
  // SIM is ready - CPMS needs it.
  phone::modemReset();
  // CSCLK=1: the modem sleeps only while DTR is released (sleepTick); DTR is held awake
  // otherwise, so this alone changes nothing. modem_sleep=0 keeps the old behaviour.
  s_at.cmd(1000, nullptr, "AT+CSCLK=%d", cfg().modem_sleep ? 1 : 0);
  s_at.cmd(1000, nullptr, "AT+COPS=3,0");
  readIdentity();
}

static void applyRat() {
  int want = (int)s_rat.want(cfg().rat_mode);
  AtResp r;
  char v[16];
  int cur = -1;
  if (s_at.cmd(2000, &r, "AT+CNMP?") == At::OK && r.get("+CNMP:", v, sizeof v)) cur = atoi(v);
  if (cur != want) {
    LOGI(TAG, "network mode %d -> %d", cur, want);
    if (s_at.cmd(10000, nullptr, "AT+CNMP=%d", want) != At::OK) s_ratDirty = true;  // next pass again
    Lock l;
    s_info.rat[0] = 0;  // the old network is no longer the current one
  }
}

static void phaseOff() {
  // a car that drives has left the place without coverage: do not sit out the long pause
  if (!due(s_backoffUntil) && !(inPhaseMs() > 120000 && ota::vehicleMoving())) return;
  setPhase(NetPhase::PowerOn);
  if (!modemhw::isOn() && !modemhw::powerOn(15000)) {
    failNote("modem did not power on (STATUS stays off)");
    sup::report("modem", "no_power_on", "STATUS stays off after PWRKEY");
    LOGE(TAG, "modem power-on failed");
    s_backoffUntil = after(30000);
    setPhase(NetPhase::Off);
    return;
  }
  setPhase(NetPhase::Sync);
}

static void applyBaud() {
  uint32_t want = cfg().modem_baud;
  if (want == s_curBaud) return;
  if (s_at.cmd(2000, nullptr, "AT+IPR=%lu", (unsigned long)want) == At::OK) {
    delay(100);
    s_at.setBaud(want);
    if (s_at.ping(1000)) { s_curBaud = want; LOGI(TAG, "modem UART now %lu baud", (unsigned long)want); return; }
  }
  LOGW(TAG, "baud %lu not usable, staying at %lu", (unsigned long)want, (unsigned long)s_curBaud);
  s_at.setBaud(s_curBaud);
}

static void phaseSync() {
  if (s_at.ping(500)) {
    applyBaud();
    initModem();
    s_atFailStreak = 0;
    setPhase(NetPhase::Sim);
    return;
  }
  if (!modemhw::isOn() && inPhaseMs() > 10000) { setPhase(NetPhase::Off); return; }
  // modem restarts at its default 115200: try the other rate before escalating
  if (inPhaseMs() > 8000 && (inPhaseMs() / 4000) % 2) {
    uint32_t alt = s_curBaud == 115200 ? (uint32_t)cfg().modem_baud : 115200;
    if (alt != s_curBaud) {
      s_at.setBaud(alt);
      if (s_at.ping(500)) { LOGW(TAG, "modem answers at %lu baud", (unsigned long)alt); s_curBaud = alt; return; }
      s_at.setBaud(s_curBaud);
    }
  }
  if (inPhaseMs() > 30000) {
    if (s_level < 3) s_level = 3;  // AT dead: skip the soft levels
    recover("modem not answering AT");
  }
  delay(300);
}

static void phaseSim() {
  AtResp r;
  char v[32];
  At res = s_at.cmd(5000, &r, "AT+CPIN?");
  if (res == At::OK && r.get("+CPIN:", v, sizeof v)) {
    if (!strcmp(v, "READY")) {
      char iccid[24] = "", imsi[20] = "";
      if (s_at.cmd(2000, &r, "AT+CICCID") == At::OK) r.get("+ICCID:", iccid, sizeof iccid);
      if (s_at.cmd(2000, &r, "AT+CIMI") == At::OK) r.first(imsi, sizeof imsi);
      {
        Lock l;
        strlcpy(s_info.iccid, iccid, sizeof s_info.iccid);
        strlcpy(s_info.imsi, imsi, sizeof s_info.imsi);
      }
      setPhase(NetPhase::Register);
      return;
    }
    if (!strcmp(v, "SIM PIN") && cfg().sim_pin[0]) {
      s_at.cmd(10000, nullptr, "AT+CPIN=\"%s\"", cfg().sim_pin);
      delay(2000);
      return;
    }
    failNote(v);
  } else {
    failNote(s_at.lastError());
  }
  if (inPhaseMs() > 60000) {
    LOGE(TAG, "SIM not ready: %s", s_info.lastFailure);
    recover("SIM not ready");
  } else {
    delay(2000);
  }
}

static void phaseRegister() {
  if (!due(s_nextRegPoll)) return;
  s_nextRegPoll = after(2000);
  if (s_ratDirty) {
    s_ratDirty = false;
    applyRat();  // refused = still dirty: again in 2 s
  }
  int ce = regStat("AT+CEREG?", "+CEREG:");
  int cr = regStat("AT+CREG?", "+CREG:");
  int cg = regStat("AT+CGREG?", "+CGREG:");
  if (isReg(ce) || isReg(cr) || isReg(cg)) {
    refreshSignal(true);
    if (!netlogic::ratFits(s_rat.want(cfg().rat_mode), isReg(ce), isReg(cr) || isReg(cg), s_info.rat)) {
      failNote("still changing the network");
    } else {
      LOGI(TAG, "registered on %s (%s) CSQ %d", s_info.op, s_info.rat, s_info.csq);
      f_pdpLost = false;  // of the network it came from
      setPhase(NetPhase::Attach);
      return;
    }
  }
  if (s_rat.probing() && inPhaseMs() > netlogic::PROBE_REGISTER_MS) { endProbe("no cell"); return; }
  if (ce == 3 || cr == 3) failNote("registration denied");
  if (inPhaseMs() > (uint32_t)cfg().reg_timeout_s * 1000UL) {
    CNT_INC(reg_failures);
    recover(ce == 3 || cr == 3 ? "registration denied" : "registration timeout");
  }
}

static void phaseAttach() {
  const Config& c = cfg();
  AtResp r;
  char v[96];
  if (c.apn[0]) {
    s_at.cmd(3000, &r, "AT+CGDCONT?");
    if (!r.has(c.apn)) s_at.cmd(5000, nullptr, "AT+CGDCONT=1,\"IP\",\"%s\"", c.apn);
    if (c.apn_user[0]) s_at.cmd(5000, nullptr, "AT+CGAUTH=1,1,\"%s\",\"%s\"", c.apn_pass, c.apn_user);
  }
  bool attached = s_at.cmd(3000, &r, "AT+CGATT?") == At::OK && r.get("+CGATT:", v, sizeof v) && atoi(v) == 1;
  if (!attached) attached = s_at.cmd(75000, nullptr, "AT+CGATT=1") == At::OK;
  if (attached) {
    s_at.cmd(3000, &r, "AT+CGACT?");
    if (!r.has("+CGACT: 1,1") && s_at.cmd(150000, nullptr, "AT+CGACT=1,1") != At::OK) attached = false;
  }
  char ip[48] = "";
  if (attached && s_at.cmd(3000, &r, "AT+CGPADDR=1") == At::OK && r.get("+CGPADDR:", v, sizeof v)) {
    char* t[3];
    int n = splitCsv(v, t, 3);
    if (n >= 2) { unquote(t[1]); strlcpy(ip, t[1], sizeof ip); }
  }
  if (!ip[0] || !strcmp(ip, "0.0.0.0")) {
    // a 4G probe must never cost the 2G connection that works: no recovery step for it
    if (s_rat.probing()) {
      if (inPhaseMs() > 30000) endProbe("no data session");
      else delay(3000);
      return;
    }
    // not registered any more: wait for the network, not for an address
    if (!isReg(regStat("AT+CEREG?", "+CEREG:")) && !isReg(regStat("AT+CGREG?", "+CGREG:")) &&
        !isReg(regStat("AT+CREG?", "+CREG:")) && ++s_attachBounces < 4) {
      LOGW(TAG, "registration lost while attaching");
      setPhase(NetPhase::Register);
    } else if (inPhaseMs() > (onGsm() ? 120000 : 60000)) {
      s_attachBounces = 0;
      recover("no IP address (APN / data plan?)");
    } else delay(3000);
    return;
  }
  {
    Lock l;
    strlcpy(s_info.ip, ip, sizeof s_info.ip);
  }
  s_regLostSince = 0;
  s_backoffUntil = 0;
  s_attachBounces = 0;
  setPhase(NetPhase::Online);
  readClock();
  char d[200];
  snprintf(d, sizeof d, "{\"rat\":\"%s\",\"op\":\"%s\",\"csq\":%d,\"ip\":\"%s\",\"fb2g\":%s}", s_info.rat, s_info.op,
           s_info.csq, ip, s_rat.forced2G() ? "true" : "false");
  bus::event("net_online", d);
  mqtt::networkReady();
}

// Operator block check: DNS and TCP connects can work while the operator diverts all
// traffic to a captive portal - e.g. Robi redirects SIMs without a data package to
// filter.ncnd.robi.com.bd - so TLS handshakes stall and MQTT shows "handshake fail"
// (err 32) that looks like a broker or TLS problem. A plain-HTTP connectivity check must
// answer 204; any other status means the operator intercepts traffic. Not a modem
// fault: never reset the modem for it (that cannot fix a missing data package).
// Returns the HTTP status, -1 = no answer (the link does not carry data), 0 = not asked.
static int connectivityCheck() {
  char urc[64] = "";
  s_at.cmd(5000, nullptr, "AT+HTTPTERM");  // a stale HTTP session would make INIT fail
  if (s_at.cmd(5000, nullptr, "AT+HTTPINIT") != At::OK) return 0;
  int status = 0;
  if (s_at.cmd(5000, nullptr, "AT+HTTPPARA=\"URL\",\"http://connectivitycheck.gstatic.com/generate_204\"") ==
      At::OK) {
    int method = -1, code = 0, len = 0;
    status = -1;
    // 6xx / 7xx are the modem's own codes: no connection, DNS or network error
    if (s_at.cmdUrc(onGsm() ? 60000 : 30000, "+HTTPACTION:", urc, sizeof urc, nullptr, "AT+HTTPACTION=0") == At::OK &&
        sscanf(urc, "+HTTPACTION: %d,%d,%d", &method, &code, &len) == 3 && code > 0 && code < 600)
      status = code;
  }
  s_at.cmd(5000, nullptr, "AT+HTTPTERM");
  return status;
}

// After the user recharges / activates data, operators usually keep the captive-portal
// rule on the EXISTING data session: only a new PDP context (or a new attach) gets the
// new package. So while blocked, refresh the data session on a slow, growing schedule:
// LTE: radio re-registration (CFUN 0/1); 2G: PDP re-attach, re-registration every 3rd
// time. Never a
// modem reset or 2G fallback - the modem is fine. Ends when data flows (dataSuccess()).
static uint32_t s_blockRefreshAt = 0;
static uint8_t s_blockRefreshes = 0;

static bool blockedRefresh() {
  if (s_blockRefreshAt && !due(s_blockRefreshAt)) return false;
  s_blockRefreshes++;
  uint32_t mins = min<uint32_t>(15, 2u * s_blockRefreshes);
  s_blockRefreshAt = after(mins * 60000UL);
  mqtt::networkLost();
  // LTE: the default EPS bearer belongs to the attach itself - AT+CGACT=0,1 does not
  // renew it (verified on A7672: back "online" in <100 ms with the same IP), so only a
  // re-registration gives a new session. 2G: PDP contexts are separate, CGACT renews
  // the session cheaply; re-register only every 3rd time.
  if (!onGsm() || s_blockRefreshes % 3 == 0) {
    LOGW(TAG, "operator block: radio re-registration (refresh #%u, next in %lu min)", s_blockRefreshes,
         (unsigned long)mins);
    CNT_INC(radio_cycles);
    s_at.cmd(15000, nullptr, "AT+CFUN=0");
    delay(3000);
    s_at.cmd(15000, nullptr, "AT+CFUN=1");
    setPhase(NetPhase::Register);
  } else {
    LOGW(TAG, "operator block: new data session (refresh #%u, next in %lu min)", s_blockRefreshes,
         (unsigned long)mins);
    CNT_INC(pdp_reattach);
    s_at.cmd(40000, nullptr, "AT+CGACT=0,1");
    setPhase(NetPhase::Attach);
  }
  return true;
}

// Distinguish "broker down" from "no internet" before resetting anything.
static bool internetReachable() {
  char urc[96];
  s_at.cmdUrc(15000, "+NETOPEN:", urc, sizeof urc, nullptr, "AT+NETOPEN");  // may say "already opened"
  // a well-known host first, so a broken broker DNS name never looks like "no internet"
  static const char* const HOSTS[] = {"www.google.com", "cloudflare.com"};
  for (const char* h : HOSTS) {
    At r = s_at.cmdUrc(20000, "+CDNSGIP:", urc, sizeof urc, nullptr, "AT+CDNSGIP=\"%s\"", h);
    if (r == At::OK && strncmp(urc, "+CDNSGIP: 0", 11) != 0) return true;
  }
  return false;
}

// Does the internet answer? Remembered for the "restart or wait" decision in task().
static int checkInternet() {
  const int http = internetReachable() ? connectivityCheck() : -1;
  s_inetOk = http == 204;
  if (s_inetOk) s_inetOkMs = millis();
  return http;
}
static bool internetWorks() { return s_inetOk && millis() - s_inetOkMs < 30u * 60000u; }

// Tell staff why the server is not reached (event `mqtt_fail`, MQTT_PROTOCOL.md). It waits in
// flash, so it also arrives after a restart. Ops data only.
static void reportFail(int http) {
  char err[48];
  strlcpy(err, mqtt::lastError(), sizeof err);
  netlogic::plainText(err);
  const char* net = http == 204 ? "ok" : http > 0 ? "blocked" : http == 0 ? "unknown" : "none";
  const char* rat = onGsm() ? "GSM" : "LTE";
  if (!s_failLog.due(netlogic::failKey(err, net, rat), millis())) return;
  // a name that no longer resolves looks like a dead server otherwise
  bool named = true;
  const char* host = cfg().mqtt_host;
  if (http > 0 && strpbrk(host, "ghijklmnopqrstuvwxyzGHIJKLMNOPQRSTUVWXYZ")) {
    char urc[96] = "";
    named = s_at.cmdUrc(20000, "+CDNSGIP:", urc, sizeof urc, nullptr, "AT+CDNSGIP=\"%s\"", host) == At::OK &&
            strncmp(urc, "+CDNSGIP: 0", 11) != 0;
  }
  char d[176];
  snprintf(d, sizeof d, "{\"err\":\"%s\",\"net\":\"%s\",\"dns\":%s,\"rat\":\"%s\",\"n\":%lu}", err, net,
           named ? "true" : "false", rat, (unsigned long)mqtt::netFails());
  bus::eventDurable("mqtt_fail", d);
}

static void phaseOnline() {
  uint32_t now = millis();
  if (f_modemRebooted) { f_modemRebooted = false; LOGW(TAG, "modem rebooted by itself"); sup::report("modem", "self_reboot"); mqtt::networkLost(); gnss::modemReset(); setPhase(NetPhase::Sync); return; }
  if (f_simLost) { f_simLost = false; { Lock l; s_info.blockedHttp = 0; } mqtt::networkLost(); setPhase(NetPhase::Sim); return; }
  if (f_pdpLost) { f_pdpLost = false; LOGW(TAG, "PDP context lost"); mqtt::networkLost(); setPhase(NetPhase::Attach); return; }
  if (s_forceLevel) { recover("forced by command"); return; }

  if (f_dataFailure) {
    f_dataFailure = false;
    if (s_rat.probing()) {
      if (s_rat.serverTrial() && checkInternet() == 204) {
        // 4G is fine and the server still away: stay here instead of going back and forth
        reportFail(204);
        s_rat.giveUp2G();
        return;
      }
      endProbe(s_dataFailWhy);
      return;
    }
    const int http = checkInternet();
    reportFail(http);
    netlogic::Act act = netlogic::decide({http >= 0, http, cfg().rat_mode == 0 && !onGsm(),
                                          netlogic::weakLte(s_info.csq, s_info.rsrp), mqtt::netFails(),
                                          due(s_brokerTryAt)});
    s_info.blockedHttp = act == netlogic::Act::Blocked ? http : 0;
    if (act == netlogic::Act::Recover) { recover(s_dataFailWhy); return; }
    if (act == netlogic::Act::Try2G) {
      s_brokerTryAt = after(netlogic::BROKER_TRY_MS);
      mqtt::networkLost();
      use2G("mqtt connect, internet works", http == 204);
      return;
    }
    {
      const int blk = s_info.blockedHttp;
      if (blk) {
        LOGE(TAG, "operator intercepts data (HTTP %u instead of 204): no data package or blocked SIM - "
                  "recharge / activate data on the SIM; no modem reset", blk);
        char d[48];
        snprintf(d, sizeof d, "{\"http\":%u}", blk);
        bus::event("net_blocked", d);
        if (blockedRefresh()) return;  // new data session requested - continue after reattach
      } else {
        LOGW(TAG, "data failure (%s) but internet works -> broker side, no reset", s_dataFailWhy);
      }
    }
  }
  if (f_test2G) {
    f_test2G = false;
    if (cfg().rat_mode == 0 && !onGsm()) {
      mqtt::disconnect(s_at);
      mqtt::networkLost();
      use2G("test");
      return;
    }
  }

  // the server connection has just ended: look at the network now, not at the next slow check
  if (!mqtt::viaModem() && s_mqttOkSince) s_nextRefresh = 0;
  if (due(s_nextRefresh)) {
    bool slow = due(s_nextSlow);
    s_nextRefresh = after(!mqtt::connected() ? 10000 : power::parked() ? 120000 : 20000);  // parked: let the modem sleep
    if (slow) s_nextSlow = after(120000);
    refreshSignal(slow);
    if (s_atFailStreak >= 3) { recover("AT timeouts while online"); return; }
    int ce = regStat("AT+CEREG?", "+CEREG:"), cr = regStat("AT+CREG?", "+CREG:");
    if (!isReg(ce) && !isReg(cr)) {
      if (!s_regLostSince) s_regLostSince = now;
      if (now - s_regLostSince > (mqtt::connected() ? 60000u : 20000u)) {
        LOGW(TAG, "registration lost");
        mqtt::networkLost();
        bus::event("net_lost", nullptr);
        setPhase(NetPhase::Register);
        return;
      }
    } else {
      s_regLostSince = 0;
    }
  }
  if (f_timeUpdate || due(s_nextClock)) {
    f_timeUpdate = false;
    s_nextClock = after(3600000UL);
    readClock();
  }

  // healthy for 5 min -> forget past escalation
  if (mqtt::viaModem()) {
    if (!s_mqttOkSince) s_mqttOkSince = now;
    if (now - s_mqttOkSince > 300000UL && (s_level || s_powerCycles)) {
      LOGI(TAG, "stable again, recovery level reset");
      s_level = 0;
      s_powerCycles = 0;
    }
    if (now - s_mqttOkSince > 300000UL && !onGsm()) s_rat.lteStable();
  } else {
    s_mqttOkSince = 0;
  }

  // The server is reached over a saved Wi-Fi: does mobile data work again? Asked every 10, 20,
  // 40, 60 min; the server connection moves only when the answer is a clean yes.
  if (cfg().rat_mode == 0 && onGsm() && uplink::trialDue(true)) {
    // 2G is not worth leaving a working Wi-Fi for, but the search for 4G is free now
    LOGI(TAG, "server over Wi-Fi, modem on 2G: searching all networks");
    uplink::trialFailed();
    s_rat.giveUp2G();
    setPhase(NetPhase::Register);
    return;
  }
  if (uplink::trialDue(!onGsm())) {
    const int http = connectivityCheck();
    if (http == 204) {
      LOGI(TAG, "mobile data answers: server connection back to it");
      s_info.blockedHttp = 0;
      uplink::trialStart();
      return;
    }
    uplink::trialFailed();
    s_info.blockedHttp = http > 0 ? http : 0;
    if (http > 0) blockedRefresh();  // a recharged SIM needs a new data session
    else if (http < 0) recover("no data (server over Wi-Fi)");
    return;
  }

  // 4G probe while on 2G (net_logic.h); not while the Wi-Fi carries the connection
  if (cfg().rat_mode != 0 || mqtt::viaWifi()) return;
  if (s_rat.probing()) {
    if (mqtt::connected()) {
      s_rat.probeWon();  // AT+CNMP stays "4G only" until the next registration: a change now could drop it
      CNT_INC(rat_restores);
      bus::event("rat_restore", "{\"to\":\"LTE\"}");
    }
  } else if (s_rat.probeDue(now, onGsm(), cfg().lte_retry_s) && !ota::inProgress()) {
    LOGI(TAG, "on 2G: looking for 4G");
    s_rat.startProbe(now);
    f_dataFailure = false;
    mqtt::disconnect(s_at);  // cleanly, so the server does not report the tracker as offline
    mqtt::networkLost();
    setPhase(NetPhase::Register);
  }
}

static void endProbe(const char* why) {
  LOGI(TAG, "no 4G (%s), back to 2G", why);
  s_rat.probeFailed(millis(), cfg().lte_retry_s);
  f_dataFailure = false;
  mqtt::networkLost();
  setPhase(NetPhase::Register);
}

static void netStep() {
  if (s_rat.probeExpired(millis()) && !mqtt::viaModem() && s_phase >= NetPhase::Register) {
    endProbe("timeout");
    return;
  }
  switch (s_phase) {
    case NetPhase::Off:      phaseOff(); break;
    case NetPhase::PowerOn:  setPhase(NetPhase::Sync); break;
    case NetPhase::Sync:     phaseSync(); break;
    case NetPhase::Sim:      phaseSim(); break;
    case NetPhase::Register: phaseRegister(); break;
    case NetPhase::Attach:
      // the SIM is registered, only the internet is missing: a balance code goes first (1.8.13).
      // Attaching blocks the modem for minutes and its recovery restarts it.
      if (!phone::ussdBusy()) phaseAttach();
      break;
    case NetPhase::Online:   phaseOnline(); break;
    case NetPhase::Recover:  setPhase(NetPhase::Sync); break;
  }
}

// ------------------------------------------------------------------ delivery
static void deliver() {
  if (ota::inProgress()) return;
  if (mqtt::connected()) {
    for (int i = 0; i < 5 && mqtt::connected(); i++) {  // replay stored data, oldest first
      OutMsg* m = offline::peek();
      if (!m) break;
      bool ok = mqtt::publish(s_at, m->suffix, m->payload, m->len, m->qos, m->retain);
      bus::release(m);
      if (!ok) break;
      offline::ack();
    }
    for (int i = 0; i < 10; i++) {
      OutMsg* m = bus::take(0);
      if (!m) break;
      if (!mqtt::publish(s_at, m->suffix, m->payload, m->len, m->qos, m->retain)) {
        if (m->persist) offline::store(m);
        else CNT_INC(msg_dropped);
      }
      bus::release(m);
    }
  } else {
    // keep RAM free: persistable data goes to flash until we are back
    while (OutMsg* m = bus::take(0)) {
      if (m->persist) offline::store(m);
      else CNT_INC(msg_dropped);
      bus::release(m);
    }
  }
}

// The modem can keep this task waiting for minutes while mobile data is broken - exactly when
// the Wi-Fi is needed. So the Wi-Fi goes on, and messages leave over it, during those waits.
// Commands wait for the end of the modem step (they may use the modem themselves).
static void onAtWait() {
  static bool inside = false;
  if (inside) return;
  inside = true;
  uplink::step(false);
  if (mqtt::viaWifi()) deliver();
  inside = false;
}

static void onMqttConnected(AtChannel& at) {
  char buf[128];
  // "s" = MQTT session number (mqtt::session(), same value as in this session's last will)
  snprintf(buf, sizeof buf, "{\"online\":true,\"ts\":%lu,\"fw\":\"%s\",\"s\":%lu}", (unsigned long)clockx::now(),
           report::fwVersion(), (unsigned long)mqtt::session());
  mqtt::publish(at, "status", buf, strlen(buf), 1, true);
  String info;
  report::buildInfo(info);
  mqtt::publish(at, "info", info.c_str(), info.length(), 1, true);
  report::sendVehicleInfo();  // sealed e2e/info via the bus (withheld while unpaired)
}

// ------------------------------------------------------------------ modem sleep
// Parked + idle -> release DTR: the A7672 (AT+CSCLK=1) sleeps between network events and
// wakes by itself to send URCs (incoming MQTT, connection lost, SMS). Every AT command
// wakes it first (AtChannel::ensureAwake). Never while driving, connecting, during OTA or
// with undelivered messages; MQTT keep-alive is sent by the modem's own stack.
static uint32_t s_sleepReleases = 0;

bool modemAsleep() { return s_at.released(); }

static void sleepTick() {
  bool allow = cfg().modem_sleep && s_phase == NetPhase::Online && mqtt::connected() && power::parked() &&
               !ota::inProgress() && bus::pending() == 0;
  if (!allow) { s_at.holdAwake(); return; }
  uint32_t now = millis();
  if (!s_at.released() && now - s_at.lastTxMs() > 2000 && now - s_at.lastRxMs() > 1000) {
    s_at.releaseToSleep();
    s_sleepReleases++;
  }
}

// Planned restart once a night (core/night_logic.h). Engaged or pending immobilizer: never, the
// relay is released for a moment while the processor starts.
static void nightStep() {
  static uint32_t next = 0;
  if (!due(next)) return;
  next = after(5000);
  night::State s;
  s.epoch = clockx::now();
  s.upS = (uint32_t)(esp_timer_get_time() / 1000000);
  s.parkedS = power::parkedForS();
  s.online = mqtt::connected();
  s.queued = bus::pending() + offline::count();
  s.busy = power::onBattery() || ota::inProgress() || ota::phoneBusy() || ota::vehicleMoving() || sup::otaPendingVerify() ||
           sup::safeMode() || immob::level() != 0 || local::inUse() || report::liveRemainingS() > 0;
  if (!night::due(cfg().night_rb_h, cfg().tz_min, night::slotMin(deviceId()), s)) return;
  LOGW(TAG, "parked and nothing to do -> planned night restart");
  mqtt::disconnect(s_at);  // properly: no last will, and nothing is published into a dead modem
  // The modem restarts itself (GPS receiver included) and is never switched off: PWRKEY could
  // leave it off or latched, and the board cannot cut its supply.
  s_at.cmd(5000, nullptr, "AT+CRESET");
  delay(8000);
  deliver();  // whatever happened meanwhile, e.g. somebody started the car: RAM queue -> flash
  sup::reboot("planned restart", false);
}

// ------------------------------------------------------------------ task
static void task(void*) {
  s_hb = sup::registerTask("cell", 90000);
  modemhw::begin();
  s_at.begin(Serial1, PIN_MODEM_RX, PIN_MODEM_TX, 115200);  // modem default; applyBaud() switches
  s_at.setUrcHandler(onUrc);
  s_at.setMqttRxHandler(onMqttRx);
  s_at.setWaitHook(onAtWait);
  s_at.setDtrControl(modemhw::setAwake);
  mqtt::init();
  mqtt::setConnectedHook(onMqttConnected);
  bus::setConsumer(xTaskGetCurrentTaskHandle());  // queued messages wake the idle wait
  setPhase(NetPhase::Off);

  uint32_t lastOnlineMs = millis();
  for (;;) {
    sup::beat(s_hb);
    s_at.poll();

    // Last resort (automotive practice): no server connection for offline_rb_min minutes
    // although the recovery ladder kept power cycling the modem -> something below it is
    // stuck (ESP32 UART / driver state, a modem that only a cold start clears). Power the
    // modem off, then reboot the whole tracker. Data waits in the flash queue meanwhile.
    // During a drive it waits for the stop (watch_logic.h).
    // Not while an image a phone brought is being received, waits for parking or is on trial: the
    // restart would throw it away (E2EE_PROTOCOL §14.9; each of these has its own end).
    // The internet works and only the server is away: one restart, then rarely (watch_logic.h).
    if (mqtt::connected()) sup::noteServerReached();
    if (mqtt::connected() || ota::phoneBusy() || sup::otaPendingOffline()) lastOnlineMs = millis();
    else if (watch::offlineTooLong(millis(), lastOnlineMs,
                                   watch::offlineLimitMin((uint32_t)cfg().offline_rb_min, sup::offlineReboots(), internetWorks()),
                                   obd::ignitionOn() || ota::vehicleMoving())) {
      LOGE(TAG, "no server connection for %ld min -> modem off, tracker reboot", (long)cfg().offline_rb_min);
      s_at.cmd(5000, nullptr, "AT+CPOF");
      modemhw::powerOffHard(12000);
      deliver();  // offline: RAM queue -> flash, e.g. the trip_end of the drive that just ended
      sup::noteOfflineReboot();
      sup::reboot("offline too long", false);
    }
    nightStep();

    JobBox* jb;
    while (xQueueReceive(s_jobQ, &jb, 0) == pdTRUE) {
      auto* sp = reinterpret_cast<std::shared_ptr<JobBox>*>(jb);
      sup::setNote(s_hb, "job");
      (*sp)->fn(s_at);
      xSemaphoreGive((*sp)->done);
      delete sp;
      sup::setNote(s_hb, "");
    }

    sup::setNote(s_hb, phaseName(s_phase));
    handleRatRequest();
    netStep();
    bool on = s_phase == NetPhase::Online;
    uplink::step(true);
    mqtt::poll(s_at);
    if (on) mqtt::step(s_at, !s_regLostSince);  // no cell: a connect would only block for its timeout
    if (uplink::trial() && !mqtt::viaModem() && (!on || mqtt::netFails() || uplink::trialExpired()))
      uplink::trialFailed();  // back over the Wi-Fi, which is still joined
    if (on || mqtt::viaWifi()) {
      mqtt::Inbound in;
      while (mqtt::popInbound(in)) {
        if (in.kind == mqtt::InKind::Cmd) cmd::handleRemote(in.data);
        else if (in.kind == mqtt::InKind::Pair) e2ee::onPair(in.data, in.len);
        else e2ee::onCmd(in.data, in.len);
        mqtt::release(in);
      }
    }
    e2ee::tick();  // DEK lifetime (boot / 24 h), IMEI, kept-DEK cleanup
    deliver();
    if (s_phase >= NetPhase::Sim && !sup::bareMode()) gnss::step(s_at, on && mqtt::viaModem());
    // SIM inbox: reject calls, deliver SMS (sealed) - from registration on, data not needed
    if (s_phase >= NetPhase::Register && s_phase != NetPhase::Recover && !sup::safeMode()) phone::step(s_at);
    sleepTick();
    // Idle until the next step is due - or earlier when the modem sends something (URC,
    // incoming MQTT), another task queues a job (exec notifies) or a message to send
    // (bus::setConsumer). Parked and online, every step is seconds apart (GNSS gnss_park_s,
    // signal checks, modem sleep after 2 s idle), so 250 ms; else 50 / 20 ms as before.
    // At least one tick, so a modem that streams data cannot keep this task spinning.
    uint32_t idleFrom = millis();
    s_at.waitRx(on ? (power::parked() && mqtt::connected() ? 250 : 50) : 20);
    if (millis() == idleFrom) vTaskDelay(1);
  }
}

void start() {
  s_mtx = xSemaphoreCreateMutex();
  s_jobQ = xQueueCreate(6, sizeof(void*));
  uint64_t mac = ESP.getEfuseMac();
  snprintf(s_devId, sizeof s_devId, "esp-%08lx", (unsigned long)(mac >> 16));
  memset(&s_info, 0, sizeof s_info);
  s_info.csq = 99;
  xTaskCreatePinnedToCore(task, "cell", 16384, nullptr, 5, &s_task, 0);
}

bool exec(Job job, uint32_t timeoutMs) {
  if (xTaskGetCurrentTaskHandle() == s_task) { job(s_at); return true; }
  auto* sp = new std::shared_ptr<JobBox>(std::make_shared<JobBox>());
  (*sp)->fn = std::move(job);
  std::shared_ptr<JobBox> mine = *sp;  // keep alive even if we time out
  if (xQueueSend(s_jobQ, &sp, pdMS_TO_TICKS(1000)) != pdTRUE) { delete sp; return false; }
  xTaskNotifyGive(s_task);  // wake the idle cell task now instead of at its next step
  // In slices: the caller waits on purpose (minutes for `gps net`, an update), its watchdog must
  // not take that for a hang. The cell task that does the work is watched by itself.
  const uint32_t t0 = millis();
  for (;;) {
    sup::feed();
    const uint32_t el = millis() - t0;
    if (el >= timeoutMs) return false;
    const uint32_t left = timeoutMs - el;
    if (xSemaphoreTake(mine->done, pdMS_TO_TICKS(left > 1000 ? 1000 : left)) == pdTRUE) return true;
  }
}

void dataFailure(const char* why, uint32_t fails) {
  if (!s_rat.probing() && !netlogic::checkNet(fails, s_level > 0)) return;
  if (phone::ussdBusy()) return;  // not in the middle of a code; the next failure tells again
  strlcpy(s_dataFailWhy, why, sizeof s_dataFailWhy);
  f_dataFailure = true;
}
void dataSuccess() {
  s_atFailStreak = 0;
  if (s_info.blockedHttp) LOGI(TAG, "operator block cleared - data flows");
  s_info.blockedHttp = 0;  // data flows again (e.g. the SIM was recharged)
  s_blockRefreshAt = 0;
  s_blockRefreshes = 0;
}

void forceRecovery(uint8_t level) { s_forceLevel = constrain(level, 1, 5); }

void setRatMode(int mode) {
  String err;
  char v[4];
  snprintf(v, sizeof v, "%d", mode);
  config::set("rat_mode", v, err);
  s_ratRequest = mode;  // applied by the cellular task
}

void test2G() { f_test2G = true; }

static void handleRatRequest() {
  if (s_ratRequest < 0) return;
  s_ratRequest = -1;
  s_rat.giveUp2G();
  if (s_phase >= NetPhase::Register) {
    mqtt::networkLost();
    setPhase(NetPhase::Register);
  }
}

void snapshot(NetInfo& out) {
  Lock l;
  out = s_info;
  out.phase = s_phase;
  out.recoveryLevel = s_level;
  out.forced2G = s_rat.forced2G();
}

void toJson(JsonObject o) {
  NetInfo n;
  snapshot(n);
  o["ph"] = phaseName(n.phase);
  o["rat"] = n.rat;
  o["csq"] = n.csq;
  if (n.rsrp) o["rsrp"] = n.rsrp;
  if (n.rsrq) o["rsrq"] = n.rsrq;
  o["op"] = n.op;
  o["mccmnc"] = n.mccmnc;  // operator code (country + network) - NOT tac / cell id (E2EE)
  o["band"] = n.band;
  o["on_s"] = n.phase == NetPhase::Online ? (millis() - n.onlineSinceMs) / 1000 : 0;
  o["fb2g"] = n.forced2G;
  o["rl"] = n.recoveryLevel;
  o["vbat"] = serialized(String(n.vbat, 2));
  o["mtemp"] = n.modemTemp;
  if (n.lastFailure[0]) o["fail"] = n.lastFailure;
  if (n.blockedHttp) o["blk"] = n.blockedHttp;  // operator intercepts data (captive portal)
}

void print(Print& out) {
  NetInfo n;
  snapshot(n);
  out.printf("NET phase=%s rat=%s%s op='%s' (%s) band=%s\n", phaseName(n.phase), n.rat, n.forced2G ? " [forced 2G]" : "",
             n.op, n.mccmnc, n.band);
  if (privacy::redactOutput())  // cell ids locate the car: E2EE-class once paired
    out.printf("  CSQ %d  RSRP %d dBm  RSRQ %d dB  TAC/cell %s  IP %s\n", n.csq, n.rsrp, n.rsrq, privacy::REDACTED, n.ip);
  else
    out.printf("  CSQ %d  RSRP %d dBm  RSRQ %d dB  TAC %s  cell %lu  IP %s\n", n.csq, n.rsrp, n.rsrq, n.tac,
               (unsigned long)n.cellId, n.ip);
  out.printf("  recovery level %u  online %lus  last failure '%s'\n", n.recoveryLevel,
             n.phase == NetPhase::Online ? (unsigned long)((millis() - n.onlineSinceMs) / 1000) : 0UL, n.lastFailure);
  if (n.blockedHttp)
    out.printf("  OPERATOR BLOCKS DATA: connectivity check answered HTTP %u (captive portal - no data package?)\n",
               n.blockedHttp);
  out.printf("  modem %s fw %s  IMEI %s  ICCID %s  VBAT %.2f V  %d C  RI pulses %lu\n", n.model, n.modemFw, n.imei,
             n.iccid, n.vbat, n.modemTemp, (unsigned long)modemhw::ringCount());
  AtChannel::RxWaitStats w = AtChannel::rxWaitStats();
  out.printf("  UART RX wait: events %s, %lu events, woken %lu, timed out %lu, polled %lu\n",
             w.eventsOk ? "in use" : "NOT WORKING (polling)", (unsigned long)w.events, (unsigned long)w.woken,
             (unsigned long)w.timeouts, (unsigned long)w.polled);
  out.printf("  modem sleep %s (modem_sleep=%ld, %s)  releases %lu  wakes %lu  wake failures %lu\n",
             s_at.released() ? "ALLOWED" : "held awake", (long)cfg().modem_sleep,
             power::parked() ? "parked" : "not parked", (unsigned long)s_sleepReleases,
             (unsigned long)s_at.wakeCount(), (unsigned long)s_at.wakeFailCount());
}

void sleepTest(Print& out) {
  auto res = std::make_shared<int>(-1);
  exec([res](AtChannel& at) {
    at.cmd(1000, nullptr, "AT+CSCLK=1");
    *res = at.probeSleeps(3000) ? 1 : 0;
    if (!cfg().modem_sleep) at.cmd(1000, nullptr, "AT+CSCLK=0");
  }, 15000);
  out.printf("modem sleep test: %s\n", *res == 1   ? "SLEEPS (no answer with DTR released, awake again)"
                                        : *res == 0 ? "does NOT sleep (answered with DTR released - busy? GNSS?)"
                                                    : "not run (cellular task busy)");
}

}  // namespace cell
