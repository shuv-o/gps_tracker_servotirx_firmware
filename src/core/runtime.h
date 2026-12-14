#pragma once
// Runtime totals: how long the tracker has been powered, active, parked, and how long the
// modem was allowed to sleep - kept across restarts in NVS (namespace "rt").
//
// Written every 10 min and before every deliberate reboot (sup::reboot), so a power loss
// or crash loses at most 10 min. Counting starts with firmware 1.1.12 (`since`).
// Privacy (web portal SYSTEM_DESIGN §5): powered time, modem sleep, restarts are device
// health -> plaintext `health.rt`. Active vs parked time is how the vehicle is used ->
// E2EE-class, only inside the sealed `info` envelope (`rt`), decrypted by the owner.
#include <Arduino.h>
#include <ArduinoJson.h>
#include "core/runtime_logic.h"

namespace runtime {
void begin(bool powerOn);       // after sup::begin(); powerOn = reset reason power_on
void tick();                    // from loop(), about once a second
void flush();                   // write the totals now (sup::reboot)
Totals totals();
uint32_t since();               // UTC when counting started (0 = clock not known yet)
uint32_t powerOns();            // power-on starts counted
void healthJson(JsonObject o);  // ops: life_s, msl_s, pwr_on, since
void usageJson(JsonObject o);   // E2EE: + act_s, park_s, up_s, boots (sealed info only)
void print(Print& out);
}  // namespace runtime
