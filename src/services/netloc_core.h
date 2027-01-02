#pragma once
// Pure part of the tracker-side network geolocation (services/netloc.h): request body,
// response parsing, "same place?" test and query schedule. No Arduino / modem - also
// compiled into test/netloc_host (ArduinoJson is header only).
//
// Protocol: the MLS / Ichnaea geolocate API, as served by BeaconDB
// (https://api.beacondb.net/v1/geolocate) and other compatible services:
//   POST {"considerIp":false,"fallbacks":{"ipf":false,"lacf":true},
//         "cellTowers":[{"radioType":"lte","mobileCountryCode":470,"mobileNetworkCode":2,
//                        "locationAreaCode":<tac>,"cellId":<cid>,"signalStrength":-95}],
//         "wifiAccessPoints":[{"macAddress":"aa:bb:..","signalStrength":-70,"channel":6}]}
//   200 {"location":{"lat":..,"lng":..},"accuracy":<m>}
//   404 {"error":{"code":404,"message":"Not found"}}  (nothing known for these hints)
// considerIp/ipf off: an IP-based guess would place every tracker at the operator's
// gateway (hundreds of km off) and look like a real answer.
#include <stddef.h>
#include <stdint.h>
#include "services/wifiloc_core.h"

namespace netloc {

constexpr size_t BODY_MAX = 1024;       // request: 1 cell + 8 APs ~ 650 bytes
constexpr size_t RESP_MAX = 512;        // response is ~80 bytes; anything larger is not ours
constexpr uint32_t BACKOFF_MAX_S = 3600;
constexpr uint32_t DRIVE_BACKOFF_MAX_S = 300;  // under way without satellites (1.8.12): a dead spot is soon behind
constexpr float ACC_MIN_M = 10;         // answers claiming better than this are clamped
constexpr float ACC_MAX_M = 50000;      // coarser than this is useless for a vehicle -> rejected

struct Cell {
  bool valid;
  char radio[6];     // "lte" | "gsm" | "wcdma"
  uint16_t mcc, mnc;
  uint32_t lac, cid; // TAC for LTE
  int16_t signal;    // dBm (RSRP on LTE), 0 = unknown
};

// What the tracker can see right now (no GNSS fix): serving cell + Wi-Fi scan.
struct Env {
  Cell cell;
  wifiloc::Ap aps[wifiloc::MAX_APS];
  uint8_t nAps;
};

// Serving cell from the modem's text fields (AT+CPSI: rat "LTE", "470-02", tac "0x1A2B"
// or decimal, cid). False when anything is missing (no service, unknown RAT).
bool cellFrom(const char* rat, const char* mccmnc, const char* tac, uint32_t cid, int rsrp, Cell& out);

// Enough to ask: a valid cell or >= wifiloc::MIN_APS access points.
bool hasHints(const Env& e);

// Same place? Same serving cell (or both without one) and, when both have Wi-Fi, at least
// half of the smaller AP set in common (scans fluctuate: weak APs come and go). Signal
// levels are ignored. Used to avoid asking again while the car stands still.
bool sameEnvironment(const Env& a, const Env& b);

// JSON request body into out (NUL terminated). Returns its length, 0 if no hints or cap too small.
size_t buildRequest(const Env& e, char* out, size_t cap);

struct Result {
  double lat, lon;
  float acc;  // metres
};
enum class Parse : uint8_t { Ok, NotFound, Bad };
// Body of an HTTP response. status 404 (or an "error" object) = NotFound.
Parse parseResponse(int status, const char* body, size_t len, Result& out);

// Query schedule, in seconds of uptime. One query per place: while the environment stays
// the same the previous answer stands (a parked car costs one request).
//  * answered: ask again only when the environment changes, at most every everyS;
//  * not found (the service knows none of these hints): same place again after
//    BACKOFF_MAX_S (its database grows), another place after everyS;
//  * failed (no data, TLS, HTTP 5xx, garbage): retry with exponential backoff
//    everyS * 2^(fails-1), capped at BACKOFF_MAX_S - whatever the place, so a dead
//    service never costs more than one request per backoff period.
enum class Outcome : uint8_t { Answered, NotFound, Failed };
struct Schedule {
  bool asked;        // a query was made (the fields below are valid)
  Outcome last;
  Env lastEnv;
  uint32_t lastS;    // uptime s of the last query
  uint8_t fails;     // consecutive Failed outcomes
};
bool due(const Schedule& s, const Env& now, uint32_t nowS, uint32_t everyS, uint32_t maxBackoffS = BACKOFF_MAX_S);
uint32_t backoffS(uint8_t fails, uint32_t everyS, uint32_t maxS = BACKOFF_MAX_S);
void record(Schedule& s, const Env& env, uint32_t nowS, Outcome o);

}  // namespace netloc
