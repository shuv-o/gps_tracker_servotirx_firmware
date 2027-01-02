#pragma once
// Wi-Fi location hints from the ESP32-S3's own radio (docs/MQTT_PROTOCOL.md, `loc`).
//
// Why: GNSS does not work in basements / covered car parks, and the modem's cell-tower
// location (AT+CLBS) only gives ~0.5-3 km (and is not available on every operator).
// Nearby Wi-Fi access points give ~20-100 m. The A7672's own Wi-Fi scan (AT+CWSTASCAN)
// shares the LTE antenna and finds nothing in practice, so the ESP32-S3 radio is used.
//
// Flow: gnss::step() calls step() every poll. After cfg().wifi_after_s without a fix a
// PASSIVE scan is started (no probe requests, never associates), the result is filtered
// and kept in RAM, and the radio is switched off again (power, RAM, privacy). While the
// fix stays missing it rescans every cfg().wifi_scan_s.
// Learning: WITH a fix, below 20 km/h, a scan runs every cfg().wifi_learn_s; the loc that
// carries both the GNSS position and those APs teaches the browser's private Wi-Fi map
// (web portal SYSTEM_DESIGN §10.1), so later basement visits resolve without any third
// party. reporter.cpp adds the scan to the sealed `loc` when includeInLoc() allows it;
// the browser turns it into coordinates. The BSSIDs are location data (E2EE class): never
// logged, never sent in plaintext.
#include <Arduino.h>
#include <ArduinoJson.h>
#include "services/wifiloc_core.h"

namespace wifiloc {

void begin();  // once at boot, before any other call (creates the result lock)
// Drive the scanner. fix = live GNSS fix now (lat/lon/speed valid), else noFixSec = seconds
// without one. Non-blocking: starts an async scan or collects a finished one. Cellular task.
// parked: OBD reports the ignition off - no-fix rescans back off (wifi_scan_s doubling,
// at most 30 min) because a parked car does not change place.
void step(bool fix, uint32_t noFixSec, double lat, double lon, float speedKmh, bool parked = false,
          bool underWay = false);
// Start a scan now regardless of the schedule (console `gps wifi`). False if busy/disabled.
bool scanNow();
// Add "wifi" + "wifi_age" to a loc message when includeInLoc() allows it (fix = the loc is a
// live GNSS fix at lat/lon).
void addToLoc(JsonObject loc, bool fix, double lat, double lon);
// The last scan's APs (strongest first) if it may describe the place WITHOUT a fix now -
// same rule as a no-fix loc (includeInLoc). Returns the count (0 = none usable). For
// services/netloc (tracker-side geolocation).
uint8_t noFixAps(Ap* out, uint8_t cap);
// Ops summary (no BSSIDs): number of APs in the last scan, scan age, scans/failures.
void toJson(JsonObject o);
// Factory end-of-line test (factory info, since 1.3.2): APs the radio saw in the last scan,
// the strongest signal (dBm) and the scan age - antenna / radio check, never BSSIDs.
void factoryJson(JsonObject o);
void print(Print& out);
// For the supervisor's last-moments record (any task): a scan is running now (radio on),
// and millis() of the last completed scan (0 = none yet).
bool scanning();
uint32_t lastScanMs();

}  // namespace wifiloc
