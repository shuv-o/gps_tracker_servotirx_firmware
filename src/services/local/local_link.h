#pragma once
// Local link service - the app talks to the tracker directly over BLE or Wi-Fi
// (web portal docs/E2EE_PROTOCOL.md §14). Device glue around local_proto.h.
//
// Flow (own FreeRTOS task "local", core 0):
//   transport up (BLE connect / TCP accept) -> Session in its slot (0 BLE, 1 TCP)
//   bytes in -> Session::feed: handshake (10 s limit) -> Ready (member / admin role)
//   Ready     -> "ready" + snapshot (info, vehicle info, loc, obd, dtc)
//             -> every message the tracker publishes (bus tap, plaintext before sealing)
//                is forwarded as {"t":"data","type","p"} - local only, nothing extra goes
//                to the cloud
//             -> "live" stream at the session's rates (obd >= 250 ms, loc >= 1 s)
//             -> "cmd": class check with the session role exactly like e2e/cmd
//                (cmdclass::allowedE2e; LOCAL class never), executed by
//                e2ee::execCommand (immobilizer safety rules apply unchanged)
//             -> "wifi" on/off (wifi_link.h), "ping" -> "pong"
//   idle 60 s or any protocol error -> session closed, transport dropped.
// Failed handshakes back off (2 s doubling to 60 s, reset on success): new handshakes in
// the window get {"t":"err","e":"rate"}.
#include <Arduino.h>
#include <stddef.h>
#include <stdint.h>

namespace local {
enum class Transport : uint8_t { Ble = 0, Tcp = 1 };

void begin();   // setup(): after e2ee::begin(); starts BLE (ble_en) and the task
// Transport events (any task; queued for the local task).
void transportUp(Transport t);
void transportDown(Transport t);
void rx(Transport t, const uint8_t* p, size_t n);
bool inUse();            // a phone is connected, or the access point for one is on (any task)
void print(Print& out);  // console "local"
}  // namespace local
