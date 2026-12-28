#pragma once
// OBD-II service (own task, core 1). Works with every vehicle that speaks
// OBD-II over CAN (ISO 15765-4): all cars sold in the US since 2008 and in the
// EU since ~2008-2010 (Toyota, Honda, BMW, Mercedes, Hyundai, ...).
// NOT supported by this hardware: pre-CAN K-line / KWP2000 / J1850 vehicles.
//
// States: NO_CHIP -> DETECT -> RUNNING <-> IGN_OFF
//  DETECT : passive listen first (never transmit at a wrong bitrate), then
//           probe 01 00 on 500/250 kbit/s, 11/29-bit
//  RUNNING: tiered PID polling, VIN, DTCs every 5 min, trip + driving events,
//           on-demand full diagnosis ("diag read", diag_engine.h)
//  IGN_OFF: listen-only; probe every obd_off_probe_s (battery friendly)
#include <Arduino.h>
#include <ArduinoJson.h>

#include <string>

namespace obd {
enum class State : uint8_t { Disabled, NoChip, Detect, Running, IgnOff };

void begin();                         // always (creates locks/queues)
void start();                         // starts the task (skipped in safe mode)
State state();
const char* stateName();
bool ignitionOn();
// false = this car never answers (obd_logic.h ReplyWatch): "off" would only be a guess, so
// positions carry no `ign` and the ignition alerts are not evaluated.
bool ignitionReadable();
// The parked car has just woken up (door, key): its bus talks again after a silence, for 2 min at
// most. Heard by listening only, so also on cars that never answer.
bool wakingUp();
// Vehicle supply, sensed through the CAN chip (its VSUP comes from the vehicle; without it
// the chip does not answer). Unknown until the chip was probed once after boot.
enum class Supply : uint8_t { Unknown, Present, Absent };
Supply vehicleSupply();
bool engineRunning();
float speedKmh(bool* valid = nullptr);
float rpm(bool* valid = nullptr);     // PID 0x0C if fresh (immobilizer: engine off / idling)

// Report builders (thread safe)
void toJson(JsonObject o);            // live data for the "obd" message
void dtcJson(JsonObject o);           // stored / pending / permanent codes
void infoJson(JsonObject o);          // bus state, protocol, ECUs (plaintext info, ops)
void vehicleJson(JsonObject o);       // VIN + supported PIDs (E2EE-class, sealed "info" envelope)
void healthJson(JsonObject o);        // CAN/OBD diagnostics for telemetry
bool dtcChanged();                    // new codes since last dtc report (clears flag)

// Inputs of the alert engine (services/alerts), polled by sequence number (thread safe)
float ecuVoltage(bool* valid);        // PID 0x42 control-module voltage, if fresh
// Stored codes of the last completed DTC read; returns the read sequence (0 = none yet).
uint32_t storedDtcs(char (*codes)[6], int max, int* n);
// Last harsh_accel / harsh_brake event; returns its sequence (0 = none yet).
uint32_t lastHarsh(bool* accel, float* kmhS, float* kmh);

// Commands (executed asynchronously by the OBD task)
void requestDtcRead();
void requestDtcClear();
void requestRescan();
void setSniff(bool on);
// E2EE command "diag read" (web portal docs/DIAGNOSTICS.md §1), called on the cellular task
// with the command id. Never blocks: answers "diag scheduled" (ok) or "no obd" / "ignition
// off" / "busy" (not ok); the OBD task then reads the bus and publishes ONE sealed e2e/diag.
// "diag units" (since 1.8.0, unit_scan.h): the fault codes of all control units, only while
// the car stands ("moving"); ends with ONE sealed e2e/units.
bool diagCommand(const std::string& id, const std::string& line, std::string& out);
bool sendRaw(uint32_t id, bool ext, const uint8_t* data, uint8_t len);
void print(Print& out);
// console `can sleeptest` (PCB v0.3 evaluation: does RST wake the TCAN4550 from sleep?)
void requestSleepTest(uint32_t holdS = 0);  // hold asleep for holdS seconds (max 900)
const char* sleepTestResult();
void printPids(Print& out);
}  // namespace obd
