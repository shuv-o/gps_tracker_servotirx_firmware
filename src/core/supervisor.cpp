#include "core/supervisor.h"
#include <Preferences.h>
#include "core/runtime.h"
#include <esp_core_dump.h>
#include <esp_heap_caps.h>
#include <esp_ota_ops.h>
#include <esp_system.h>
#include <esp_idf_version.h>
#include <esp_task_wdt.h>
#include "core/config.h"
#include "core/counters.h"
#include "core/log.h"
#include "core/msgbus.h"
#include "core/watch_logic.h"
#include "core/last_moments.h"

static const char* TAG = "SUP";

// Tell the Arduino core not to auto-confirm a freshly flashed OTA image:
// we confirm it ourselves once MQTT works (see markHealthy()).
extern "C" bool verifyRollbackLater() { return true; }

// Survives software/panic/watchdog resets (not power loss).
struct RtcInfo {
  uint32_t magic;
  uint32_t abnormalResets;
  bool     pendingAbnormal;      // we rebooted on purpose because something was stuck
  char     stalledTask[16];
  char     stalledNote[32];      // the task's breadcrumb (setNote) when it stalled
  char     rebootWhy[32];        // reboot(why): reported once in the next boot event
  uint32_t offlineReboots;       // see supervisor.h
};
RTC_NOINIT_ATTR static RtcInfo s_rtc;
static const uint32_t RTC_MAGIC = 0x5AFE0002;

// "Last moments" record (core/last_moments.h): kept apart from s_rtc, which is wiped on a
// power-on reset - this one must be read first to tell a real power loss from a glitch.
RTC_NOINIT_ATTR static moments::Slot s_moments[2];
static moments::Moments s_pre;       // record of the previous boot (valid if s_hasPre)
static bool s_hasPre = false;
static void (*s_momentsFn)(moments::Moments&) = nullptr;

struct TaskSlot {
  const char*  name;
  TaskHandle_t handle;
  uint32_t     maxSilence;
  volatile uint32_t lastBeat;
  const char*  note;
  bool         hw;               // subscribed to the hardware task watchdog
};
static TaskSlot s_tasks[10];
static int s_nTasks = 0;

static bool s_safe = false;
static bool s_abnormal = false;
static bool s_otaPending = false;
static uint32_t s_bootCount = 0;
static char s_reason[24];
static char s_crash[200];
static char s_stall[52];  // task (15) + " @ " + note (31) + NUL
static int s_mainId = -1;  // Arduino loop task: setup() + supervisor loop (hardware watchdog only)
static char s_why[32];
static bool s_stableMarked = false;
static bool s_otaOffline = false;  // the pending image came while there was no server connection
static const uint32_t OFFLINE_CONFIRM_S = 24 * 3600;
static bool s_forcedSafe = false;
static bool s_bare = false;
static const uint32_t BARE_MORE = 2;  // abnormal resets beyond safe_resets
static const uint32_t FORCED_SAFE_MS = 24 * 3600 * 1000UL;

static const char* reasonStr(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:   return "power_on";
    case ESP_RST_EXT:       return "external";
    case ESP_RST_SW:        return "software";
    case ESP_RST_PANIC:     return "panic";
    case ESP_RST_INT_WDT:   return "int_watchdog";
    case ESP_RST_TASK_WDT:  return "task_watchdog";
    case ESP_RST_WDT:       return "watchdog";
    case ESP_RST_DEEPSLEEP: return "deep_sleep";
    case ESP_RST_BROWNOUT:  return "brownout";
    case ESP_RST_SDIO:      return "sdio";
    default:                return "unknown";
  }
}

static void readCoreDump() {
  s_crash[0] = 0;
  if (esp_core_dump_image_check() != ESP_OK) return;
  esp_core_dump_summary_t* sum = (esp_core_dump_summary_t*)malloc(sizeof(esp_core_dump_summary_t));
  if (!sum) return;
  if (esp_core_dump_get_summary(sum) == ESP_OK) {
    int n = snprintf(s_crash, sizeof s_crash, "task=%s pc=0x%08lx bt=", sum->exc_task,
                     (unsigned long)sum->exc_pc);
    for (uint32_t i = 0; i < sum->exc_bt_info.depth && i < 8 && n < (int)sizeof s_crash - 12; i++)
      n += snprintf(s_crash + n, sizeof s_crash - n, "%08lx ", (unsigned long)sum->exc_bt_info.bt[i]);
  }
  free(sum);
  esp_core_dump_image_erase();  // report once
}

namespace sup {

void startWatchdog() {
  // Hardware task watchdog: 30 s, panic (-> reboot + core dump) on expiry. The idle tasks
  // are not watched (idle_core_mask 0): long flash / modem operations would starve them
  // legitimately; every working task is subscribed instead.
#if ESP_IDF_VERSION_MAJOR >= 5
  esp_task_wdt_config_t wdt = {.timeout_ms = 30000, .idle_core_mask = 0, .trigger_panic = true};
  if (esp_task_wdt_reconfigure(&wdt) != ESP_OK) esp_task_wdt_init(&wdt);
#else
  esp_task_wdt_init(30, true);  // IDF 4.4: re-configures the already running watchdog
#endif
  // setup() and loop() run in the Arduino loop task: from here on a hang in start-up
  // (flash, NVS, key generation) or in the supervisor loop reboots instead of leaving a
  // dead tracker until someone cuts the power. tick() feeds it every second.
  esp_task_wdt_add(nullptr);
}

static void reportsBegin(bool powerOn);
static void onError(const char* tag, const char* fmt);

void begin() {
  esp_reset_reason_t rr = esp_reset_reason();
  strlcpy(s_reason, reasonStr(rr), sizeof s_reason);
  if (const moments::Moments* m = moments::newest(s_moments)) {
    s_pre = *m;
    s_hasPre = true;
  }
  moments::invalidate(s_moments);  // report once; this boot writes its own from tick()

  if (s_rtc.magic != RTC_MAGIC || rr == ESP_RST_POWERON) {
    memset(&s_rtc, 0, sizeof s_rtc);
    s_rtc.magic = RTC_MAGIC;
  }
  s_abnormal = rr == ESP_RST_PANIC || rr == ESP_RST_INT_WDT || rr == ESP_RST_TASK_WDT ||
               rr == ESP_RST_WDT || rr == ESP_RST_BROWNOUT || s_rtc.pendingAbnormal;
  // brownouts (engine cranking) are reported but are not firmware faults
  bool firmwareFault = s_abnormal && rr != ESP_RST_BROWNOUT;
  if (s_rtc.stalledTask[0]) {
    s_rtc.stalledTask[sizeof s_rtc.stalledTask - 1] = 0;  // RTC memory: never trust termination
    s_rtc.stalledNote[sizeof s_rtc.stalledNote - 1] = 0;
    snprintf(s_stall, sizeof s_stall, "%s%s%s", s_rtc.stalledTask, s_rtc.stalledNote[0] ? " @ " : "",
             s_rtc.stalledNote);
  } else {
    s_stall[0] = 0;
  }
  s_rtc.stalledTask[0] = 0;
  s_rtc.stalledNote[0] = 0;
  s_rtc.rebootWhy[sizeof s_rtc.rebootWhy - 1] = 0;
  strlcpy(s_why, rr == ESP_RST_POWERON ? "" : s_rtc.rebootWhy, sizeof s_why);
  s_rtc.rebootWhy[0] = 0;
  s_rtc.pendingAbnormal = false;
  if (firmwareFault) s_rtc.abnormalResets++;
  reportsBegin(rr == ESP_RST_POWERON);
  logx::setErrorHook(onError);

  Preferences nv;
  nv.begin("sys", false);
  s_bootCount = nv.getUInt("boots", 0) + 1;
  nv.putUInt("boots", s_bootCount);
  bool forcedSafe = nv.getBool("safe", false);
  nv.end();

  s_forcedSafe = forcedSafe;
  s_safe = forcedSafe || s_rtc.abnormalResets >= (uint32_t)cfg().safe_resets;

  s_bare = s_rtc.abnormalResets >= (uint32_t)cfg().safe_resets + BARE_MORE;

  readCoreDump();

  const esp_partition_t* run = esp_ota_get_running_partition();
  esp_ota_img_states_t st;
  if (esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY) s_otaPending = true;
  nv.begin("sys", false);  // written by the image before: good for this one start only
  if (nv.getBool("ota_off", false)) {
    s_otaOffline = s_otaPending;
    nv.remove("ota_off");
  }
  nv.end();

  // the loop task was subscribed in startWatchdog(); give it a slot so feed() works
  s_mainId = registerTask("main", 0, false);
  if (s_mainId >= 0) s_tasks[s_mainId].hw = true;

  LOGI(TAG, "boot #%lu reason=%s abnormal=%d (streak %lu)%s%s", (unsigned long)s_bootCount, s_reason,
       s_abnormal, (unsigned long)s_rtc.abnormalResets, s_safe ? " SAFE MODE" : "",
       s_otaPending ? " OTA-PENDING-VERIFY" : "");
  if (s_crash[0]) LOGE(TAG, "last crash: %s", s_crash);
  if (s_stall[0]) LOGE(TAG, "rebooted because task '%s' stalled", s_stall);
  if (s_why[0]) LOGW(TAG, "previous reboot was deliberate: %s", s_why);
  if (s_hasPre) {
    char j[256];
    if (moments::toJson(s_pre, j, sizeof j)) LOGI(TAG, "before this reset: %s", j);
    if (rr == ESP_RST_POWERON)
      LOGW(TAG, "power-on reset but RTC RAM kept its contents: supply dip or EN-pin pulse, not a power loss");
  }
}

static portMUX_TYPE s_regMux = portMUX_INITIALIZER_UNLOCKED;

int registerTask(const char* name, uint32_t maxSilenceMs, bool hwWatchdog) {
  portENTER_CRITICAL(&s_regMux);
  if (s_nTasks >= (int)(sizeof s_tasks / sizeof s_tasks[0])) { portEXIT_CRITICAL(&s_regMux); return -1; }
  int id = s_nTasks;
  s_tasks[id] = {name, xTaskGetCurrentTaskHandle(), maxSilenceMs, millis(), "", hwWatchdog};
  s_nTasks++;
  portEXIT_CRITICAL(&s_regMux);
  if (hwWatchdog) esp_task_wdt_add(nullptr);
  return id;
}

// Only subscribed tasks reset the hardware watchdog: on ESP-IDF 5 a reset from an
// unsubscribed task fails and logs "task not found" - the console beats every 20 ms.
void beat(int id) {
  if (id < 0 || id >= s_nTasks) return;
  s_tasks[id].lastBeat = millis();
  if (s_tasks[id].hw) esp_task_wdt_reset();
}

void feed() {
  TaskHandle_t me = xTaskGetCurrentTaskHandle();
  for (int i = 0; i < s_nTasks; i++)
    if (s_tasks[i].handle == me) {
      s_tasks[i].lastBeat = millis();
      if (s_tasks[i].hw) esp_task_wdt_reset();
      return;
    }
}

void setNote(int id, const char* note) {
  if (id >= 0 && id < s_nTasks) s_tasks[id].note = note;
}

uint32_t offlineReboots() { return s_rtc.offlineReboots; }
void noteOfflineReboot() { if (s_rtc.offlineReboots < 1000) s_rtc.offlineReboots++; }
void noteServerReached() { s_rtc.offlineReboots = 0; }

void reboot(const char* why, bool abnormal) {
  LOGW(TAG, "reboot: %s", why);
  runtime::flush();  // keep the runtime totals of this start
  s_rtc.pendingAbnormal = abnormal;
  strlcpy(s_rtc.rebootWhy, why, sizeof s_rtc.rebootWhy);
  delay(300);
  Serial.flush();
  esp_restart();
}

// Set by the task that runs the command, read by tick(): the decision itself stays in one task.
static volatile bool s_rebootAsked = false;
void rebootSoon() { s_rebootAsked = true; }

static void sendReports();

void tick() {
  beat(s_mainId);  // the supervisor loop itself is alive (hardware watchdog)
  if (s_rebootAsked) {
    static watch::Restart s_restart;
    s_restart.ask(millis());
    if (s_restart.ready(millis(), bus::pending())) reboot("command");
  }
  if (s_momentsFn) {
    moments::Moments m = {};
    m.boot = s_bootCount;
    m.upS = millis() / 1000;
    m.mhz = (uint16_t)getCpuFrequencyMhz();
    uint32_t kb = ESP.getFreeHeap() / 1024;
    m.heapKb = kb > 0xFFFF ? 0xFFFF : (uint16_t)kb;
    m.wifiAgoS = moments::NO_AGE;
    s_momentsFn(m);  // the app fills modem / supply / power / Wi-Fi (main.cpp)
    moments::store(s_moments, m);
  }
  sendReports();   // due "watchdog" / "error" events -> flash queue
  uint32_t now = millis();
  for (int i = 0; i < s_nTasks; i++) {
    TaskSlot& t = s_tasks[i];
    if (watch::stalled(now, t.lastBeat, t.maxSilence)) {
      CNT_INC(task_stalls);
      LOGE(TAG, "task '%s' stalled %lu ms (note: %s) -> reboot with core dump", t.name,
           (unsigned long)watch::beatAge(now, t.lastBeat), t.note ? t.note : "");
      strlcpy(s_rtc.stalledTask, t.name, sizeof s_rtc.stalledTask);
      strlcpy(s_rtc.stalledNote, t.note ? t.note : "", sizeof s_rtc.stalledNote);
      strlcpy(s_rtc.rebootWhy, "task stall", sizeof s_rtc.rebootWhy);
      s_rtc.pendingAbnormal = true;
      delay(300);
      Serial.flush();
      // abort() instead of esp_restart(): the panic handler writes the core dump with
      // every task's stack, so the stuck task's position can be read afterwards
      // (reset reason "panic"; boot event: stall = task @ note)
      abort();
    }
  }

  // Last resort for memory: internal heap (TLS, JSON, FreeRTOS) persistently low or too
  // fragmented for a 4 KB buffer -> a leak or fragmentation; reboot before allocations fail
  // in random places. 30 s of sustained low memory, so a short peak (OTA, diagnosis) passes.
  static uint8_t lowHeapS = 0;
  const size_t freeInt = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  const size_t bigInt = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  if (watch::heapLow(freeInt, bigInt)) {
    if (++lowHeapS == 1) {
      LOGW(TAG, "low memory: free %u B, largest block %u B", (unsigned)freeInt, (unsigned)bigInt);
      report("mcu", "low_heap", "internal RAM low or fragmented");
    }
    if (lowHeapS >= 30) reboot("low heap", true);
  } else {
    lowHeapS = 0;
  }

  // Stack margins every 10 s: a task close to its limit is reported (once per boot) so
  // the stack can be raised before it overflows in the field (1.1.7 loop task lesson).
  static uint32_t lastStackCheck = 0;
  static uint32_t stackReported = 0;  // bit per task slot
  if (now - lastStackCheck >= 10000) {
    lastStackCheck = now;
    for (int i = 0; i < s_nTasks && i < 32; i++) {
      if (!s_tasks[i].handle || (stackReported & (1u << i))) continue;
      if (watch::stackLow(uxTaskGetStackHighWaterMark(s_tasks[i].handle))) {
        stackReported |= 1u << i;
        report("mcu", "stack_low", s_tasks[i].name);  // name: string literal of the task
      }
    }
  }

  // 10 min without trouble -> forget the crash streak
  if (!s_stableMarked && now > 600000UL) {
    s_stableMarked = true;
    s_rtc.abnormalResets = 0;
    if (s_safe) LOGW(TAG, "stable for 10 min in safe mode");
  }
  // safe mode ends after 1 h without trouble; ordered by 'safemode on' after a day (1.8.6: for
  // ever before, so one forgotten or forged command switched the tracker's features off)
  if (s_safe && now > (s_forcedSafe ? FORCED_SAFE_MS : 3600000UL)) {
    LOGW(TAG, "safe mode: stable -> rebooting into normal mode");
    clearSafeMode();
    reboot("leave safe mode");
  }

  // Unconfirmed OTA image past its deadline -> roll back. The deadline (default 20 min since
  // 1.8.4, 5 min before) leaves room for a weak cell: LTE attempts, 2G registration and up to
  // 300 s of TLS there. With 5 min such a tracker downloaded, installed and rolled back a good
  // image again and again.
  const uint32_t confirmS = s_otaOffline ? OFFLINE_CONFIRM_S : (uint32_t)cfg().ota_confirm_s;
  if (s_otaPending && now > confirmS * 1000UL) {
    LOGE(TAG, "new firmware not confirmed within %lu s -> ROLLBACK", (unsigned long)confirmS);
    delay(200);
    esp_ota_mark_app_invalid_rollback_and_reboot();
  }
}

bool safeMode() { return s_safe; }
bool bareMode() { return s_bare; }

void clearSafeMode() {
  Preferences nv;
  nv.begin("sys", false);
  nv.putBool("safe", false);
  nv.end();
  s_rtc.abnormalResets = 0;
  s_safe = false;
}

void markHealthy() {
  if (!s_otaPending) return;
  if (esp_ota_mark_app_valid_cancel_rollback() == ESP_OK) {
    s_otaPending = false;
    CNT_INC(ota_ok);
    LOGI(TAG, "firmware image confirmed (rollback cancelled)");
    bus::event("ota_confirmed", "{}");
  }
}

bool otaPendingVerify() { return s_otaPending; }
bool otaPendingOffline() { return s_otaPending && s_otaOffline; }

void noteOfflineInstall() {
  Preferences nv;
  nv.begin("sys", false);
  nv.putBool("ota_off", true);
  nv.end();
}
const char* resetReason() { return s_reason; }
bool abnormalBoot() { return s_abnormal; }
uint32_t bootCount() { return s_bootCount; }
const char* lastCrash() { return s_crash; }
const char* lastStall() { return s_stall; }
const char* lastRebootWhy() { return s_why; }
void setMomentsSource(void (*fill)(moments::Moments&)) { s_momentsFn = fill; }
bool lastMomentsJson(char* out, size_t len) { return s_hasPre && moments::toJson(s_pre, out, len) > 0; }
bool rtcKept() { return s_hasPre && !strcmp(s_reason, "power_on"); }

// ---- recovery and error reports (events "watchdog" / "error") ----------------------
// report() and the LOGE hook only COUNT, under a spinlock: they run in any task, also
// while a driver or the flash queue holds its own lock, so they must not publish. tick()
// sends what is due once a second, straight into the flash queue (bus::eventDurable).
// The table lives in RTC memory: occurrences not yet sent survive a crash, watchdog or
// deliberate reset and go out after the next boot (not a power loss).
struct ReportSlot {
  uint8_t  kind;      // 0 free, 1 watchdog, 2 error
  char     src[10];   // watchdog: mcu | modem | mqtt | can | system;  error: log tag
  char     act[64];   // watchdog: action;  error: message TEMPLATE (format string, no values)
  char     why[48];
  uint32_t lastMs;    // last event sent (this boot; 0 = never -> send at once)
  uint32_t pending;   // occurrences not yet sent
};
struct ReportTable {
  uint32_t   magic;
  uint32_t   overflow;  // occurrences that found no free slot
  ReportSlot slot[20];
};
RTC_NOINIT_ATTR static ReportTable s_rep;
static const uint32_t REP_MAGIC = 0x5EB0A701;
static portMUX_TYPE s_repMux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool s_reportReady = false;  // tick() may publish (bus + flash queue up)

static void reportsBegin(bool powerOn) {
  if (s_rep.magic != REP_MAGIC || powerOn) {
    memset(&s_rep, 0, sizeof s_rep);
    s_rep.magic = REP_MAGIC;
    return;
  }
  for (auto& r : s_rep.slot) {  // RTC memory: never trust it
    if (r.kind > 2) { memset(&r, 0, sizeof r); continue; }
    r.src[sizeof r.src - 1] = r.act[sizeof r.act - 1] = r.why[sizeof r.why - 1] = 0;
    r.lastMs = 0;
    if (r.kind && !r.pending) r.kind = 0;  // keep only what still has to be sent
  }
}

static void count(uint8_t kind, const char* src, const char* act, const char* why) {
  portENTER_CRITICAL(&s_repMux);
  ReportSlot* slot = nullptr;
  for (auto& r : s_rep.slot)
    if (r.kind == kind && !strncmp(r.src, src, sizeof r.src - 1) && !strncmp(r.act, act, sizeof r.act - 1)) {
      slot = &r;
      break;
    }
  if (!slot)
    for (auto& r : s_rep.slot)
      if (!r.kind) {
        memset(&r, 0, sizeof r);
        r.kind = kind;
        strlcpy(r.src, src, sizeof r.src);
        strlcpy(r.act, act, sizeof r.act);
        slot = &r;
        break;
      }
  if (slot) {
    slot->pending++;
    strlcpy(slot->why, why ? why : "", sizeof slot->why);  // the latest reason
  } else {
    s_rep.overflow++;
  }
  portEXIT_CRITICAL(&s_repMux);
}

void report(const char* src, const char* act, const char* why) {
  CNT_INC(watchdog_reports);
  LOGW(TAG, "recovery: %s %s %s", src, act, why ? why : "");
  count(1, src, act, why);
}

// LOGE hook (core/log.cpp): tag + format string only - the values may be private.
static void onError(const char* tag, const char* fmt) { count(2, tag, fmt, ""); }

static size_t jsonEscape(char* out, size_t cap, const char* in) {
  size_t o = 0;
  for (; *in && o + 2 < cap; in++) {
    unsigned char c = (unsigned char)*in;
    if (c == '"' || c == '\\') { out[o++] = '\\'; out[o++] = c; }
    else if (c < 0x20) out[o++] = ' ';
    else out[o++] = c;
  }
  out[o] = 0;
  return o;
}

static void sendReports() {
  if (!s_reportReady) return;
  const uint32_t now = millis();
  for (auto& r : s_rep.slot) {
    ReportSlot copy;
    bool send = false;
    portENTER_CRITICAL(&s_repMux);
    if (r.kind && r.pending && watch::reportDue(now, r.lastMs, r.lastMs == 0)) {
      copy = r;
      r.pending = 0;
      r.lastMs = now ? now : 1;
      send = true;
    }
    portEXIT_CRITICAL(&s_repMux);
    if (!send) continue;
    char a[96], w[72], d[256];
    jsonEscape(a, sizeof a, copy.act);
    jsonEscape(w, sizeof w, copy.why);
    if (copy.kind == 1)
      snprintf(d, sizeof d, "{\"src\":\"%s\",\"act\":\"%s\",\"why\":\"%s\",\"n\":%lu}", copy.src, a, w,
               (unsigned long)copy.pending);
    else
      snprintf(d, sizeof d, "{\"tag\":\"%s\",\"msg\":\"%s\",\"n\":%lu}", copy.src, a, (unsigned long)copy.pending);
    if (!bus::eventDurable(copy.kind == 1 ? "watchdog" : "error", d)) {
      portENTER_CRITICAL(&s_repMux);  // not stored: try again at the next due time
      r.pending += copy.pending;
      portEXIT_CRITICAL(&s_repMux);
    }
  }
  uint32_t lost = 0;
  portENTER_CRITICAL(&s_repMux);
  lost = s_rep.overflow;
  s_rep.overflow = 0;
  portEXIT_CRITICAL(&s_repMux);
  if (lost) {
    char d[96];
    snprintf(d, sizeof d, "{\"tag\":\"SUP\",\"msg\":\"more kinds than report slots\",\"n\":%lu}", (unsigned long)lost);
    bus::eventDurable("error", d);
  }
}

void reportsReady() { s_reportReady = true; }

void printTasks(Print& out) {
  out.printf("%-10s %8s %10s  %s\n", "task", "stackHWM", "lastBeat", "note");
  uint32_t now = millis();
  for (int i = 0; i < s_nTasks; i++) {
    TaskSlot& t = s_tasks[i];
    out.printf("%-10s %8u %8lums  %s\n", t.name, (unsigned)uxTaskGetStackHighWaterMark(t.handle),
               (unsigned long)watch::beatAge(now, t.lastBeat), t.note ? t.note : "");
  }
  out.printf("internal free %u min %u largest %u | psram free %u min %u (of %u)\n", (unsigned)ESP.getFreeHeap(),
             (unsigned)ESP.getMinFreeHeap(), (unsigned)ESP.getMaxAllocHeap(), (unsigned)ESP.getFreePsram(),
             (unsigned)ESP.getMinFreePsram(), (unsigned)ESP.getPsramSize());
}

}  // namespace sup
