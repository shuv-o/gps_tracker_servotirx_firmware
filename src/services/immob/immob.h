#pragma once
// Immobilizer service - device glue for the pure state machine (immob_engine.h, web portal
// docs/DIAGNOSTICS.md §2).
//
//   wiring   : config immob_gpio (-1 = not fitted, the default) and immob_active_high, read
//              once at boot (USB console only: cmd_class.h). A pin the board cannot drive
//              safely (immob::pinAllowed) is treated as not fitted and logged.
//   boot     : begin() runs right after config::begin() - before any task starts - and drives
//              the released level before the saved state (NVS "immob") is applied.
//   commands : "immobilize on|off" (admin class: E2EE signer org, or the USB console; never
//              plaintext MQTT) and "immobilize status" (member) - the command table entry is
//              console() below; the answer is "state off|pending|on".
//   samples  : tick() runs on the app task every second (also in safe mode, where GNSS / OBD
//              are off: a pending request then simply stays pending) with GNSS speed (live
//              fix <= 5 s old) and OBD speed / rpm.
//   output   : every change -> bus::event("immobilizer", {"state":..}) = sealed e2e/event
//              (dataclass.h) + a fresh sealed e2e/info (carries "immob"). Never plaintext.
#include <Arduino.h>
#include <ArduinoJson.h>

#include <string>

namespace immob {
void begin();                                      // setup(): right after config::begin()
void tick();                                       // app task, ~1 Hz
// E2EE executor for "immobilize <sub>" (class already checked); ok + "state <name>".
bool command(const std::string& line, std::string& out);
void console(int argc, char** argv, Print& out);   // command table "immobilize" (USB console)
// 0 off / not fitted, 1 pending, 2 engaged (status LED; E2EE-class - never in plaintext)
uint8_t level();
void infoJson(JsonObject o);                       // {"fitted":true,"state":"off"} (sealed info)
void factoryReset();                               // e2ee factory-reset: release + erase
}  // namespace immob
