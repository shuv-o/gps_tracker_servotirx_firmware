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

void setup() {
  // USB console (HWCDC): the core's default TX ring buffer is 256 B and, when the host
  // is momentarily not polling, the driver DROPS bytes instead of waiting - long lines
  // (factory info ~800 B, status, logs) arrived corrupted and the factory station could
  // not parse them (2026-12-14). 4 KB holds any single console answer; set before begin().
  Serial.setTxBufferSize(4096);
  Serial.begin(115200);
  sup::startWatchdog();  // first: start-up itself is watched (30 s)
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 1500) delay(10);  // don't block if no USB host

  setupMemory();
  logx::begin(32 * 1024);  // ring buffer > threshold: in PSRAM
  config::begin();
  immob::begin();  // relay GPIO to the released level first thing, then the saved state
  logx::setLevel(cfg().log_level);
  LOGI("MAIN", "%s %s (%s %s) hw %s", FW_NAME, FW_VERSION, __DATE__, __TIME__, HW_REVISION);

  sup::begin();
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
  // Safe mode (repeated crashes) starts only what connectivity, commands and OTA need, so a
  // crash in an optional feature during start-up cannot keep the tracker in a boot loop.
  if (!sup::safeMode()) alerts::begin();  // after e2ee + obd: NVS "alerts" (docs/ALERTS.md)
  else LOGW("MAIN", "SAFE MODE: on-device alerts not loaded");
  local::begin();   // after e2ee: app local link over BLE / Wi-Fi (E2EE_PROTOCOL §14)

  cell::start();
  if (!sup::safeMode()) obd::start();
  else LOGW("MAIN", "SAFE MODE: OBD and GNSS disabled; connectivity, commands and OTA only");
  report::start();
  cmd::startConsole();

  char d[360];
  snprintf(d, sizeof d, "{\"fw\":\"%s\",\"rst\":\"%s\",\"boot\":%lu,\"safe\":%s,\"ota_pending\":%s,\"crash\":\"%s\",\"stall\":\"%s\",\"why\":\"%s\"}",
           FW_VERSION, sup::resetReason(), (unsigned long)sup::bootCount(), sup::safeMode() ? "true" : "false",
           sup::otaPendingVerify() ? "true" : "false", sup::lastCrash(), sup::lastStall(), sup::lastRebootWhy());
  bus::event("boot", d);
}

void loop() {
  sup::tick();
  power::tick();
  runtime::tick();
  delay(1000);
}
