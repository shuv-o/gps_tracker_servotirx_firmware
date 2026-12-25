#pragma once
// Data classification (web portal docs/SYSTEM_DESIGN.md §5) - which outgoing
// messages are E2EE-class and therefore must never leave the device in plaintext.
//
//   E2EE  : loc, obd, dtc, the vehicle part of info (VIN, PIDs), driving events
//           (ignition, trip, harsh driving, moving/stopped), command contents and
//           responses of E2EE commands, alert config + alerts (services/alerts, always
//           sent with publishPrivate("alert")), the full diagnosis report (publishPrivate
//           "diag"), the fault codes of all control units ("units"), the immobilizer state (event "immobilizer", info.immob) and the
//           SIM inbox: SMS and calls (publishPrivate "sms" / "call", services/phone)
//   Ops   : status, health, info without VIN, all other events (boot, net, mqtt,
//           ota, gnss fix/lost, dtc_clear, reboot), plaintext cmd/resp of ops commands
//
// The message bus consults this table for every publish; E2EE-class payloads are
// handed to the E2EE service (sealed into e2e/<type> envelopes when the tracker is
// paired, withheld otherwise - there is no plaintext fallback). Keep this list in
// sync with OPS_EVENTS in the portal ingest (apps/telemetry/ingest.py).
#include <string.h>

namespace dataclass {

// Top-level message suffixes that are E2EE-class.
inline bool isPrivateSuffix(const char* suffix) {
  return !strcmp(suffix, "loc") || !strcmp(suffix, "obd") || !strcmp(suffix, "dtc");
}

// Events that reveal driving behaviour, position or vehicle identity.
inline bool isPrivateEvent(const char* ev) {
  static const char* const PRIVATE[] = {"ignition_on", "ignition_off", "trip_end", "harsh_accel",
                                        "harsh_brake", "moving",       "stopped",  "immobilizer"};
  for (const char* p : PRIVATE)
    if (!strcmp(ev, p)) return true;
  return false;
}

}  // namespace dataclass
