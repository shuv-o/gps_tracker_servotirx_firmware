#pragma once
// Tracker-side network geolocation (docs/MQTT_PROTOCOL.md `loc`, src "net").
//
// Why: without a satellite fix (basement, covered parking, no antenna) the portal and the
// apps need a POSITION, not a list of cell towers and Wi-Fi access points to resolve
// themselves. Browsers cannot ask BeaconDB (no CORS), and the Servotrix server must not
// see the hints (E2EE invariant), so the tracker asks the geolocation service itself over
// the modem's HTTPS and seals only the answer (plus the hints, for the browser's own
// learned Wi-Fi map) into e2e/loc.
//
// Flow: gnss::step() calls step() every poll while there is no fix. After cfg().geo_after_s
// without a fix (the Wi-Fi scan, wifi_after_s, has run by then) it POSTs the serving cell
// and the Wi-Fi scan to cfg().geo_url (default BeaconDB, MLS/Ichnaea geolocate API).
// One request per place (netloc_core.h schedule): a parked car costs one request; a new
// place is asked at most every cfg().geo_every_s; failures back off up to 1 h.
// The answer is kept for that place, so returning to it (GNSS lost again in the same
// garage) reuses it without a new request.
//
// Privacy: the geolocation service sees the cell id / BSSIDs and the modem's IP (as with
// AT+CLBS, the operator's LBS server sees the cell). It does not get the IMEI or any
// Servotrix identifier: the User-Agent is "Servotrix-Tracker/<fw version>". geo_url ""
// switches it off. Coordinates and BSSIDs are never logged (privacy log sanitizer).
#include <Arduino.h>
#include <ArduinoJson.h>
#include "drivers/at_channel.h"
#include "services/netloc_core.h"

namespace netloc {

// Cellular task, no GNSS fix for noFixSec. Queries when due (blocking HTTPS, ~2-10 s on
// LTE, up to ~2 min on 2G). Returns true and fills out when a position for the current
// place is known (fresh answer, or the cached answer for the same place).
bool step(AtChannel& at, bool netOnline, uint32_t noFixSec, bool underWay, Result& out);
// Console `gps net`: query now regardless of the schedule. Returns the outcome; on
// Answered, out holds the position.
Outcome queryNow(AtChannel& at, Result& out);
// Ops summary (no hints, no coordinates): enabled, last outcome / HTTP status, age.
void toJson(JsonObject o);
void print(Print& out);

}  // namespace netloc
