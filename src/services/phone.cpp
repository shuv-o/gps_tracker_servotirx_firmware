// SIM inbox - see phone.h and docs/MQTT_PROTOCOL.md "`sms` and `call`".
#include "services/phone.h"

#include <string>

#include "core/clock.h"
#include "core/counters.h"
#include "core/log.h"
#include "core/msgbus.h"
#include "core/privacy.h"
#include "drivers/at_channel.h"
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

void modemReset() {
  s_configured = false;
  s_sweepDue = true;
}

bool onUrc(const char* line) {
  if (!strcmp(line, "RING")) { s_call.onRing(millis()); return true; }
  char num[40];
  if (sms::parseClip(line, num, sizeof num)) { s_call.onClip(num, millis()); return true; }
  if (!strncmp(line, "+CMTI", 5)) { s_sweepDue = true; return true; }
  return false;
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
    sms::Message m;
    std::string j;
    sms::Result res = sms::decode(pdu, m);
    if (res == sms::Result::NotDeliver) {  // status report / stored outgoing: not an inbox message
      s_other++;
      at.cmd(5000, nullptr, "AT+CMGD=%u", idx[k]);
      continue;
    }
    if (res == sms::Result::Ok) sms::toJson(m, clockx::now(), j);
    else sms::badJson(pdu, m.err, clockx::now(), j);
    if (!bus::publishPrivate("sms", j.c_str(), 1, false, true)) {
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

void step(AtChannel& at) {
  if (!s_configured) {
    static uint32_t s_nextTry = 0;
    if ((int32_t)(millis() - s_nextTry) < 0) return;
    s_nextTry = millis() + 30000;
    configure(at);
    if (!s_configured) return;
  }
  if (s_call.pending()) handleCall(at);
  if ((int32_t)(millis() - s_nextSweep) >= 0) { s_sweepDue = true; s_nextSweep = millis() + SWEEP_EVERY_MS; }
  // Unpaired: leave SMS on the SIM - they are sealed and delivered once the tracker is paired.
  if (s_sweepDue && privacy::active()) {
    if (sweep(at)) s_sweepDue = false;
  } else if (s_sweepDue) {
    readStorage(at);
    s_sweepDue = false;
  }
}

void print(Print& out) {
  out.printf("SMS: delivered %lu  undecodable %lu  other PDUs %lu  kept on SIM %lu\n", (unsigned long)s_rx,
             (unsigned long)s_bad, (unsigned long)s_other, (unsigned long)s_kept);
  if (s_storageKnown) out.printf("  SIM storage: %u of %u used\n", s_used, s_total);
  else out.println("  SIM storage: unknown");
  out.printf("calls: %lu  rejected %lu  not recorded (unpaired) %lu\n", (unsigned long)s_calls,
             (unsigned long)s_rejected, (unsigned long)s_unsealed);
  out.printf("setup: %s%s\n", s_configured ? "done" : "pending", privacy::active() ? "" : " - unpaired: SMS stay on the SIM");
}

}  // namespace phone
