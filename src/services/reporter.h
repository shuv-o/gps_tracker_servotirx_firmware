#pragma once
// Reporting policy + JSON message builders (app task, core 1).
//
//   loc    : every rpt_move_s while moving / rpt_park_s parked, plus after
//            rpt_dist_m metres or a heading change of rpt_head_deg (corners);
//            every rpt_live_s in live mode (live map open, command "live <s>")
//            and for rpt_start_s from the first movement of a drive (start_logic.h)
//   obd    : every rpt_obd_s while the ignition is on
//   dtc    : whenever the code list changes
//   health : every rpt_health_s (device telemetry for improvement work)
//   info   : retained, on every MQTT connect (+ sealed vehicle part e2e/info)
//   event  : boot, ignition, moving/stopped, net/mqtt/gnss changes, trips, ota ...
// Message formats: docs/MQTT_PROTOCOL.md
#include <Arduino.h>

namespace report {
void start();
const char* fwVersion();
void buildInfo(String& out);     // plaintext info: device, bus state, info.e2ee (no VIN/PIDs)
bool sendVehicleInfo();          // VIN + PIDs, sealed e2e/info (withheld while unpaired)
bool send(const char* what);    // "loc" | "obd" | "dtc" | "health" | "info"
// Live mode (command "live <s>", docs/MQTT_PROTOCOL.md "Live mode"): for `seconds` (max
// LIVE_MAX_S, 0 = stop) send loc every rpt_live_s while connected - not stored offline (a
// late live point is useless). Renewed by the portal while the live map is open.
constexpr uint32_t LIVE_MAX_S = 300;
void live(uint32_t seconds);
uint32_t liveRemainingS();
// Builds a payload WITHOUT publishing it - for the local link (services/local): "loc" (no
// Wi-Fi scan), "obd", "dtc", "vehicle" (VIN + PIDs + immobilizer, the sealed e2e/info part).
bool build(const char* what, String& out);
}  // namespace report
