#pragma once
// Location service (runs on the cellular task, uses the A7672 GNSS engine).
//
// Fallback chain, best available source is reported in "src":
//   gnss  : live fix with acceptable HDOP
//   agnss : no fix for agnss_after_s -> assistance data downloaded, still "gnss" when it fixes
//   net   : no fix for geo_after_s  -> position from cell + Wi-Fi, asked by the tracker
//           itself over HTTPS (services/netloc.h, default BeaconDB; ~20 m - few km, "acc")
//   lbs   : no fix for lbs_after_s  -> modem cell-tower location (if firmware supports it)
//   last  : last known good position from flash, flagged stale
// Every location message also carries the serving cell (MCC/MNC/TAC/CID) so the
// server can geolocate by cell tower even when everything else fails.
//
// Health: engine restarted after repeated errors; cold start (ephemeris purge)
// if no fix for a long time.
#include <Arduino.h>
#include <ArduinoJson.h>
#include "drivers/at_channel.h"

enum class LocSrc : uint8_t { None, Gnss, Lbs, Last, Net };

struct LocInfo {
  bool     valid;
  LocSrc   src;
  double   lat, lon;
  float    alt, speedKmh, course, hdop, accuracyM;
  uint8_t  sats, fixMode;     // fixMode 2 = 2D, 3 = 3D
  uint32_t fixEpoch;          // UTC of the fix (0 unknown)
  uint32_t ageMs;             // since last update of this position
  uint32_t noFixSec;          // seconds without a live GNSS fix
  uint32_t ttffMs;            // time to first fix since engine start
  bool     moving;             // speedKmh and moving: confirmed (MoveCheck), 0 / false while it only jitters
  bool     held;               // stands: lat / lon are its averaged place (PlaceHold), not the newest fix
  float    rawKmh;             // what the receiver says: for safety decisions (immobilizer, restart)
  double   odometerKm;        // GNSS-integrated distance
  bool     engineOn;
  bool     assisted;          // AGNSS data was injected
  bool     stands;            // src Last: it has not moved since that satellite position (KeepPlace)
  bool     lastFromNet;       // src Last holds a network position whose place changed (not GNSS)
};

namespace gnss {
void begin();                       // load last known position
void step(AtChannel& at, bool netOnline);
void powerOff(AtChannel& at);
void modemReset();                  // modem restarted: engine is off, re-init on next step
void snapshot(LocInfo& out);
const char* srcName(LocSrc s);
// commands
bool restart(AtChannel& at, const char* how);   // "cold" | "warm" | "hot" | "power"
bool requestAgnss(AtChannel& at);
// Cell-tower location now (SIMCom LBS, AT+CLBS=1). Returns the LBS result code
// (0 = success, see A76XX LBS Application Note §2.2.1), -1 = no answer / unsupported.
int requestLbs(AtChannel& at);
// Sky view: satellites in view and their C/N0 from a 2 s GSV-only NMEA window
// (services/gnss_sky.h). Called by step() every 30 s without fix / 5 min with fix;
// console `gps sky` takes one now. onNmea: the cell task's URC handler feeds "$..GSV" lines.
bool sampleSky(AtChannel& at);
void onNmea(const char* line);
// Satellites received in the last sample and when that was (0 = never): a parked car that leaves
// its garage is noticed by it (obd::LeaveHint).
uint8_t skySignal(uint32_t* atMs);
// Network position now (console `gps net`): asks geo_url regardless of the schedule.
// Returns 0 = position updated, 1 = not found, -1 = failed / off / no hints.
int requestNet(AtChannel& at);
void toJson(JsonObject o);
void print(Print& out);
}  // namespace gnss
