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
#include "core/clock.h"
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
// leaves headroom; build_src_flags -Wframe-larger-than flags large frames at compile time.
SET_LOOP_TASK_STACK_SIZE(16 * 1024);

void setup() {
  Serial.begin(115200);
  sup::startWatchdog();  // first: start-up itself is watched (30 s)
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 1500) delay(10);  // don't block if no USB host

  logx::begin(32 * 1024);
  config::begin();
  immob::begin();  // relay GPIO to the released level first thing, then the saved state
  logx::setLevel(cfg().log_level);
  LOGI("MAIN", "%s %s (%s %s) hw %s", FW_NAME, FW_VERSION, __DATE__, __TIME__, HW_REVISION);

  sup::begin();
  led::begin();
  offline::begin();
  sup::feed();  // start-up is watched (30 s): mark progress after the slow steps
  bus::begin(48);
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
  delay(1000);
}
