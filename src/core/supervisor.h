#pragma once
// Supervisor: keeps the device alive and diagnosable.
//  - Hardware task watchdog (30 s) + per-task logical heartbeats. Watched from the first
//    line of setup(): startWatchdog() subscribes the Arduino loop task, so a hang during
//    start-up or in the supervisor loop itself panics and reboots (it used to be unwatched)
//  - A task stall reboots through abort(): the core dump (ELF, flash partition "coredump")
//    then holds every task's stack - read it over USB to see where the task was stuck
//  - Reset reason, boot counter, last crash (core dump summary), and WHY the firmware
//    rebooted on purpose (reboot(why) survives the reset; boot event "why")
//  - report(src, act, why): every recovery action becomes an ops event "watchdog"
//    (portal console "Watchdog & recovery"), rate limited per (src, act)
//  - Last moments before a reset (supplies, power mode, modem, Wi-Fi) in RTC RAM, sent
//    in the next boot event as "pre"; "rtc_kept" flags a power_on that was no power loss
//  - Last resort for memory: internal heap low for 30 s -> reboot ("low heap")
//  - Crash-loop detection -> SAFE MODE (only connectivity + OTA + commands run)
//  - OTA rollback: new firmware must call markHealthy() (MQTT connected)
//    within ota_confirm_s or the bootloader rolls back to the previous image. An image a
//    phone brought while there was no server connection (E2EE_PROTOCOL §14.9): 24 h, and an
//    authenticated session with a member's app counts too (services/local).
#include <Arduino.h>
#include "core/last_moments.h"

namespace sup {
void startWatchdog();                             // very first call in setup()
void begin();                                     // after config::begin()
// From inside the task. maxSilenceMs 0 = hardware watchdog only (no heartbeat check).
int  registerTask(const char* name, uint32_t maxSilenceMs, bool hwWatchdog = true);
void beat(int id);                                // task is alive and making progress
void feed();                                      // keep-alive during long blocking waits
void setNote(int id, const char* note);           // breadcrumb, e.g. "mqtt connect"
void tick();                                      // run every ~1 s from the supervisor loop (feeds it)

bool safeMode();
// Safe mode that crashed again: GNSS and alerts are off as well. The first stage (OBD, SMS control
// and known Wi-Fi off) keeps the anti-theft part of the tracker alive. Fixed for the whole run.
bool bareMode();
void clearSafeMode();
void markHealthy();                               // confirms a pending OTA image
bool otaPendingVerify();
void noteOfflineInstall();                        // right before the restart into such an image
bool otaPendingOffline();                         // running it, not confirmed yet

void reboot(const char* why, bool abnormal = false);
void rebootSoon();  // by command: 3 to 10 s later, once its answer was sent (from any task)
// Restarts because the server was not reached ("offline too long") since it last was
// (watch_logic.h offlineLimitMin). Kept in RTC memory, 0 after a power loss.
uint32_t offlineReboots();
void noteOfflineReboot();                         // right before such a restart
void noteServerReached();
const char* resetReason();
bool abnormalBoot();
uint32_t bootCount();
const char* lastCrash();                          // "" if none
const char* lastStall();                          // task that stalled before last reboot
const char* lastRebootWhy();                      // reason of the last deliberate reboot ("" if none)
// "Last moments" (core/last_moments.h): tick() asks `fill` once a second for the app's
// state (modem VBAT, vehicle supply, power mode, modem phase/sleep, Wi-Fi) and keeps it in
// RTC RAM. After the next reset: lastMomentsJson() = that record as JSON (false if none),
// rtcKept() = power-on reset although RTC RAM survived (supply dip / EN pulse).
void setMomentsSource(void (*fill)(moments::Moments&));
bool lastMomentsJson(char* out, size_t len);
bool rtcKept();
// Recovery action -> event "watchdog" {src, act, why, n}. src: mcu | modem | mqtt | can |
// system. At most one event per (src, act) per 10 min; n = occurrences since the last one.
// src / act / why must be string literals (stored by pointer).
void report(const char* src, const char* act, const char* why = "");
// Every LOGE also becomes an event "error" {tag, msg, n} - msg is the format string (no
// values: they may be private), same rate limit. Counted in RTC memory, so occurrences
// not yet sent are reported after a reset. Call once bus + flash queue are up.
void reportsReady();
void printTasks(Print& out);
}  // namespace sup
