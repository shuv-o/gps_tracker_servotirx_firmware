#pragma once
// Pure part of the Wi-Fi location scanner (services/wifiloc.h): filtering and ranking of
// scan results. No Arduino / ESP-IDF - also compiled into test/wifiloc_host.
#include <stddef.h>
#include <stdint.h>

namespace wifiloc {

constexpr uint8_t MAX_APS = 8;       // strongest N kept (enough for a good position, small payload)
constexpr uint8_t MIN_APS = 2;       // geolocation databases answer only for >= 2 APs
constexpr uint32_t MAX_AGE_S = 600;  // older scans are not reported (the car may have moved)

struct Ap {
  uint8_t mac[6];
  int8_t rssi;
  uint8_t ch;
};

// Keep an AP for location? Drops broadcast/zero BSSIDs, locally administered BSSIDs
// (phone hotspots and other virtual APs - they move with their owner and would pull
// the position along) and SSIDs ending in "_nomap" (the owner's opt-out from location
// databases, honoured by Google/Apple/Mozilla).
bool usable(const uint8_t mac[6], const char* ssid);

// Insert into `list` kept sorted by RSSI (strongest first), at most `cap` entries; a
// BSSID already present keeps its stronger reading. Returns the new count.
uint8_t insertStrongest(Ap* list, uint8_t count, uint8_t cap, const Ap& ap);

// "aa:bb:cc:dd:ee:ff" (lower case, the format geolocation APIs expect). out >= 18 bytes.
void macStr(const uint8_t mac[6], char* out, size_t outLen);

}  // namespace wifiloc
