#pragma once
// One command table for the USB console and remote MQTT commands.
//   console:  type "help"
//   MQTT:     publish to <root>/<id>/cmd  either plain text "status"
//             or JSON {"id":"42","cmd":"config set rpt_move_s 5"}
//             reply on <root>/<id>/cmd/resp {"id":"42","cmd":"...","ok":true,"out":"..."}
// Add a command: write a handler + one line in the table in commands.cpp and give it a
// class in services/cmd_class.h.
//
// E2EE (web portal docs/E2EE_PROTOCOL.md §8):
//   * plaintext MQTT "keyupdate <GroupBundle JSON>" / "osrotate <json>" go to the E2EE
//     service (bundles are public and signed; the tracker verifies them);
//   * plaintext MQTT is the ops channel: while paired, member/admin-class commands
//     (gnss, pids, dtc, at, can ...) are refused - they would reveal E2EE-class data in
//     plaintext - and outputs of the rest are redacted (core/privacy.h);
//   * the console-only "e2ee" command (keys, pairing code, factory reset) never runs
//     over MQTT;
//   * E2EE commands (e2e/cmd) are authenticated by the E2EE engine, class-checked there
//     and executed through runCaptured(); their output goes back sealed (cmdresp).
#include <Arduino.h>

namespace cmd {
bool runLine(const char* line, Print& out);   // returns false for unknown command
bool runCaptured(const char* line, String& out);  // E2EE command executor (output captured)
void handleRemote(const char* payload);       // from MQTT (cellular task)
void startConsole();                          // USB serial console task
}  // namespace cmd
