#pragma once
// Alerts service - device glue for the pure alert engine (alert_engine.h, web portal
// docs/ALERTS.md).
//
//   config   : "alerts set|get|clear" arrive only as E2EE commands (e2ee.cpp routes them
//              here with the decrypted `args`); stored in NVS namespace "alerts".
//   samples  : tick() runs on the app task every second (reporter schedule) and builds one
//              Sample from gnss::snapshot + OBD (ignition, speed, ecu_volt); new DTC reads and
//              harsh-driving events are picked up from the OBD service by sequence number.
//              Nothing is evaluated while the tracker is unpaired.
//   output   : every alert is handed to bus::publishPrivate("alert") -> sealed into an
//              e2e/alert envelope (QoS 1, persisted in the offline store while offline, so
//              it is delivered later with its original ts). Never plaintext.
//   privacy  : config, fences and alert contents are never logged (kinds only).
#include <Arduino.h>

#include <string>

namespace alerts {
void begin();  // after e2ee::begin (needs NVS); before the app task starts
void tick();   // app task, ~1 Hz
// E2EE command executor for "alerts <sub>"; args = compact JSON of the command's args.
bool command(const std::string& line, const std::string& args, std::string& out);
void console(int argc, char** argv, Print& out);  // plaintext / USB: summary only
void eraseAll();                                   // E2EE factory reset (new owner)
}  // namespace alerts
