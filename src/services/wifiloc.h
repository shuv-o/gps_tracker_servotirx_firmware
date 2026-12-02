#pragma once
// Wi-Fi location hints from the ESP32-S3's own radio (docs/MQTT_PROTOCOL.md, `loc`).
//
// Why: GNSS does not work in basements / covered car parks, and the modem's cell-tower
// location (AT+CLBS) only gives ~0.5-3 km (and is not available on every operator).
// Nearby Wi-Fi access points give ~20-100 m. The A7672's own Wi-Fi scan (AT+CWSTASCAN)
// shares the LTE antenna and finds nothing in practice, so the ESP32-S3 radio is used.
//
// Flow: gnss::step() calls step(noFixSec) every poll. After cfg().wifi_after_s without a
// fix a PASSIVE scan is started (no probe requests, never associates), the result is
// filtered and kept in RAM, and the radio is switched off again (power, RAM, privacy).
// While the fix stays missing it rescans every cfg().wifi_scan_s. reporter.cpp adds the
// result to the sealed `loc` message; the browser turns it into coordinates. The BSSIDs
// are location data (E2EE class): they are never logged and never sent in plaintext.
#include <Arduino.h>
#include <ArduinoJson.h>
#include "services/wifiloc_core.h"

namespace wifiloc {

void begin();  // once at boot, before any other call (creates the result lock)
// Drive the scanner; noFixSec = seconds without a live GNSS fix (0 = fix present).
// Non-blocking: starts an async scan or collects a finished one. Runs on the cellular task.
void step(uint32_t noFixSec);
// Start a scan now regardless of the schedule (console `gps wifi`). False if busy/disabled.
bool scanNow();
// Add "wifi" + "wifi_age" to a loc message if a recent scan has >= MIN_APS access points.
void addToLoc(JsonObject loc);
// Ops summary (no BSSIDs): number of APs in the last scan, scan age, scans/failures.
void toJson(JsonObject o);
void print(Print& out);

}  // namespace wifiloc
