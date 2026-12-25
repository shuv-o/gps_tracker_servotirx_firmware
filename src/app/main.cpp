// =============================================================================
//  Fleet Tracker firmware - entry point
//  ESP32-S3 (N16R8) + SIMCom A7672SA-FASE (LTE Cat-1 / 2G / GNSS) + TCAN4550 (CAN)
//
//  Task layout
//    cell    core0 prio5  modem owner: network, MQTT, GNSS, OTA, delivery, remote cmds
//    obd     core1 prio6  TCAN4550 + OBD-II
//    app     core1 prio3  reporting policy, LED
//    console core0 prio2  USB serial command line
//    local   core0 prio3  app local link: BLE / Wi-Fi sessions, live stream (services/local)
//    loop    core1 prio1  supervisor (watchdogs, safe mode, OTA confirm deadline), parked CPU clock
//
//  See docs/ARCHITECTURE.md and docs/MQTT_PROTOCOL.md
// =============================================================================
#include <Arduino.h>
#include <esp_heap_caps.h>
#include <driver/gpio.h>
#include "core/deadline.h"
#include "core/clock.h"
#include "core/runtime.h"
#include "core/config.h"
#include "core/counters.h"
#include "core/log.h"
#include "core/msgbus.h"
#include "core/supervisor.h"
#include "drivers/status_led.h"
#include "fw_version.h"
#include "services/alerts/alerts.h"
#include "services/obd/car.h"
#include "services/phone.h"
#include "services/cellular.h"
#include "services/commands.h"
#include "services/e2ee/e2ee.h"
#include "services/gnss.h"
#include "services/immob/immob.h"
#include "services/local/local_link.h"
#include "services/obd/obd.h"
#include "services/offline_store.h"
#include "services/power.h"
#include "services/reporter.h"
#include "services/uplink/uplink.h"
#include "services/wifiloc.h"
#include "drivers/wifi_radio.h"

Counters g_cnt;

// setup() / loop() run in the Arduino loop task (default 8 KB). Start-up initialises every
// service on this stack; 1.1.7 overflowed it (alert config parse) and boot-looped. 16 KB
// (12 KB) leaves headroom; build_src_flags -Wframe-larger-than flags large frames at compile time.
SET_LOOP_TASK_STACK_SIZE(12 * 1024);  // measured peak ~4 KB after the fix: 8 KB margin

// Memory layout, ESP32-S3-WROOM-1-N16R8: 16 MB QIO flash, 8 MB octal PSRAM (GPIO 35-37
// taken by the PSRAM, never used as board pins), ~320 KB internal SRAM for the heap.
// Internal RAM is what runs out: FreeRTOS objects and task stacks, NimBLE pools, DMA
// buffers and anything touched while the flash cache is off must live there. Everything
// else that is not tiny goes to PSRAM: the prebuilt sdkconfig only moves allocations
// >= 4 KB (CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL); lowered here to 512 B so JSON documents,
// strings and message buffers stop fragmenting internal RAM. Small allocations stay
// internal (fast). Without PSRAM (wrong module / faulty chip) the tracker still runs
// on internal RAM and reports it.
static bool s_noPsram = false;
static void setupMemory() {
  if (psramFound()) heap_caps_malloc_extmem_enable(512);
  else s_noPsram = true;
}

// Last-moments source for the supervisor (called from loop() once a second): what the
// tracker was doing, so the next boot can report it after an unexplained reset.
static void fillMoments(moments::Moments& m) {
  NetInfo n;
  cell::snapshot(n);
  float vb = n.vbat > 0 && n.vbat < 10 ? n.vbat : 0;
  m.vbatCv = (uint16_t)(vb * 100 + 0.5f);
  strlcpy(m.modem, cell::phaseName(n.phase), sizeof m.modem);
  m.modemAsleep = cell::modemAsleep();
  obd::Supply sup = obd::vehicleSupply();
  m.vsup = sup == obd::Supply::Present ? moments::VSUP_PRESENT
         : sup == obd::Supply::Absent  ? moments::VSUP_ABSENT
                                       : moments::VSUP_UNKNOWN;
  m.pwr = power::onBattery() ? moments::PWR_BATTERY : power::parked() ? moments::PWR_PARKED : moments::PWR_ACTIVE;
  m.wifi = wifiloc::scanning() ? moments::WIFI_SCAN : radio::apActive() ? moments::WIFI_AP : uplink::useWifi() ? moments::WIFI_NET : moments::WIFI_OFF;
  uint32_t last = wifiloc::lastScanMs();
  if (last) {
    uint32_t s = (millis() - last) / 1000;
    m.wifiAgoS = s >= moments::NO_AGE ? moments::NO_AGE - 1 : (uint16_t)s;
  }
}

void setup() {
  // USB console: TX does not use HWCDC's ring buffer any more - logx::usbWrite writes the
  // FIFO directly (core/log.cpp, docs/ARCHITECTURE.md). The 4 KB only covers a stray
  // Serial.print from library code; RX (Serial.read) still uses HWCDC.
  Serial.setTxBufferSize(4096);
  Serial.begin(115200);
  sup::startWatchdog();  // first: start-up itself is watched (30 s)
  // GPIO interrupt service, ONCE, here - before any task starts. Arduino's attachInterrupt()
  // installs it on first use with an unlocked "initialised" flag; the cell task (core 0,
  // modem RI) and the OBD task (core 1, CAN nINT) attach at the same moment at boot, and
  // when both raced into the install, one called gpio_isr_handler_add() before the service
  // existed -> crash in esp_intr_get_cpu() (seen on hardware with the -O2 ESP-IDF build).
  // Installing it here also fixes the core GPIO interrupts run on (this one, core 1)
  // instead of whichever task came first. Same flags as Arduino, so its own call then
  // returns ESP_ERR_INVALID_STATE, which it treats as "already installed".
  esp_err_t isrErr = gpio_install_isr_service((int)ARDUINO_ISR_FLAG);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 1500) delay(10);  // don't block if no USB host

  setupMemory();
  logx::begin(32 * 1024);  // ring buffer > threshold: in PSRAM
  config::begin();
  immob::begin();  // relay GPIO to the released level first thing, then the saved state
  logx::setLevel(cfg().log_level);
  LOGI("MAIN", "%s %s %s build (%s %s) hw %s", FW_NAME, FW_VERSION, FW_BUILD, __DATE__, __TIME__, HW_REVISION);
  if (isrErr != ESP_OK && isrErr != ESP_ERR_INVALID_STATE)
    LOGE("MAIN", "GPIO interrupt service failed (%d): CAN and modem ring interrupts unavailable", (int)isrErr);

  sup::begin();
  sup::setMomentsSource(fillMoments);
  runtime::begin(!strcmp(sup::resetReason(), "power_on"));  // totals across restarts
  led::begin();
  offline::begin();
  sup::feed();  // start-up is watched (30 s): mark progress after the slow steps
  bus::begin(48);
  sup::reportsReady();  // recovery / error events (also those counted before a reset)
  if (s_noPsram) sup::report("mcu", "no_psram", "PSRAM not detected - internal RAM only");
  e2ee::begin();  // keys / pins from NVS (first boot: generate), private sink, log privacy
  sup::feed();
  gnss::begin();
  obd::begin();
  if (!sup::safeMode()) car::begin();  // after offline::begin (flash file system)
  // Safe mode (repeated crashes) starts only what connectivity, commands and OTA need, so a
  // crash in an optional feature during start-up cannot keep the tracker in a boot loop.
  if (!sup::safeMode()) alerts::begin();  // after e2ee + obd: NVS "alerts" (docs/ALERTS.md)
  else LOGW("MAIN", "SAFE MODE: on-device alerts not loaded");
  phone::begin();  // SMS control / SMS alert settings (NVS "phone") - also in safe mode: SMS works without internet
  local::begin();   // after e2ee: app local link over BLE / Wi-Fi (E2EE_PROTOCOL §14)

  uplink::begin();  // saved Wi-Fi networks (NVS "wifinet"), before the task that uses them

  cell::start();
  if (!sup::safeMode()) obd::start();
  else LOGW("MAIN", "SAFE MODE: OBD and GNSS disabled; connectivity, commands and OTA only");
  report::start();
  cmd::startConsole();

  // "pre" = last moments of the previous boot, "rtc_kept" = power_on without a real power
  // loss (core/last_moments.h). Both only when the record survived the reset.
  char pre[256];
  bool hasPre = sup::lastMomentsJson(pre, sizeof pre);
  char d[640];
  snprintf(d, sizeof d, "{\"fw\":\"%s\",\"rst\":\"%s\",\"boot\":%lu,\"safe\":%s,\"ota_pending\":%s,\"crash\":\"%s\",\"stall\":\"%s\",\"why\":\"%s\"%s%s%s}",
           FW_VERSION, sup::resetReason(), (unsigned long)sup::bootCount(), sup::safeMode() ? "true" : "false",
           sup::otaPendingVerify() ? "true" : "false", sup::lastCrash(), sup::lastStall(), sup::lastRebootWhy(),
           hasPre ? ",\"pre\":" : "", hasPre ? pre : "", sup::rtcKept() ? ",\"rtc_kept\":true" : "");
  bus::event("boot", d);
}

// Arduino's loop task (priority 1, 12 KB stack, registered with the hardware watchdog in
// setup()): the 1 s supervisor / power / runtime tick. waitPeriod keeps the period
// fixed (no drift by the tick's own run time).
void loop() {
  static TickType_t s_last = xTaskGetTickCount();
  sup::tick();
  power::tick();
  runtime::tick();
  waitPeriod(s_last, pdMS_TO_TICKS(1000));
}
