#pragma once
// Bluetooth LE transport of the local link (web portal docs/E2EE_PROTOCOL.md §14.4).
//
//   GATT    service 949c0001-…, rx 949c0002-… (app writes), tx 949c0003-… (tracker
//           notifies). Both carry the local link byte stream (frames cut into chunks of
//           ATT_MTU-3, no regard to frame boundaries). One central at a time; no BLE
//           pairing/bonding - the application handshake (local_proto.h) authenticates.
//   adverts paired: service UUID; scan response = manufacturer data 0xFFFF ‖ 0x01 ‖
//           8-byte tag (local::advTag of the current 15-min slot). No name, random static
//           address renewed every slot while not connected, so the car cannot be followed
//           by its radio.
//           unpaired (since 1.4.0, §14.7): 0xFFFF ‖ 0x02 ‖ claim tag (local::claimTag from
//           the label's pairing key) - only the label holder's app recognises it; the app
//           then sends one {"t":"pair"} request (no handshake).
//   power   interval ble_adv_ms (doubled while parked); ble_en=0 keeps the radio off.
//
// Data path: NimBLE host task -> onWrite -> local::rx(); local task -> send() with flow
// control (waits for free NimBLE buffers instead of dropping chunks).
#include <Arduino.h>
#include <stddef.h>
#include <stdint.h>

namespace blelink {
bool begin();                              // NimBLE stack + GATT (no advertising yet)
void tick();                               // local task, ~1 Hz: advertising, tag/address rotation
bool send(const uint8_t* p, size_t n);     // local task; false = link broken
void disconnect();
bool connected();
void print(Print& out);
}  // namespace blelink
