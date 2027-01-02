#pragma once
// Pure part of the Wi-Fi location scanner (services/wifiloc.h): filtering and ranking of
// scan results. No Arduino / ESP-IDF - also compiled into test/wifiloc_host.
#include <stddef.h>
#include <stdint.h>

namespace wifiloc {

constexpr uint8_t MAX_APS = 8;       // strongest N kept (enough for a good position, small payload)
constexpr uint8_t MIN_APS = 2;       // geolocation databases answer only for >= 2 APs
constexpr uint32_t MAX_AGE_S = 600;  // older scans are not reported (the car may have moved)
constexpr uint32_t DRIVE_SCAN_S = 45;   // rescan under way without a fix; before the next question to the service
constexpr uint32_t FRESH_S = 60;     // a learning scan may answer a no-fix query only this fresh
constexpr double LEARN_MAX_M = 50;   // learning scan reported only while within 50 m of where it ran
constexpr float LEARN_MAX_KMH = 20;  // learning scans only below this speed (scan takes ~2 s)

// The last completed scan, as needed to decide whether it may go into a loc message.
struct ScanMeta {
  uint8_t count;      // usable APs
  uint32_t ageS;      // since the scan completed
  bool withFix;       // scanned while GNSS had a fix (a "learning" scan)
  double lat, lon;    // position at scan start (valid when withFix)
};

// Include the scan in a loc message?
//  * no fix now (basement): any scan up to MAX_AGE_S, but a learning scan (taken with a fix,
//    i.e. before the car drove in) only while FRESH_S - older it describes another place;
//  * fix now: only a learning scan, and only while the car is within LEARN_MAX_M of where it
//    ran - the pair (position, APs) teaches the browser's Wi-Fi map (SYSTEM_DESIGN §10.1).
bool includeInLoc(const ScanMeta& s, bool gnssFixNow, double lat, double lon);

// Great-circle distance in metres.
double distanceM(double lat1, double lon1, double lat2, double lon2);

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
