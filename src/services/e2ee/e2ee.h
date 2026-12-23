#pragma once
// E2EE service - device glue around the tracker engine (e2ee_engine.h has the rules).
//
//   storage   NVS namespace "e2ee" (identity, pins, replay ring, DEKs, pairing attempts).
//             Production devices must enable NVS + flash encryption (E2EE_PROTOCOL §10).
//   outbound  bus::publish (offline-buffered like all data); the engine is the bus'
//             PrivateSink, so every E2EE-class message is sealed into e2e/<type> - or
//             withheld while unpaired.
//   inbound   <root>/<id>/pair and <root>/<id>/e2e/cmd (mqtt_client) and the plaintext
//             commands "keyupdate <bundle>" / "osrotate <json>" (commands.cpp), all on the
//             cellular task.
//   console   "e2ee info | pairing-code | factory-reset confirm" - USB only, never MQTT.
//   privacy   core/privacy.h follows the pairing state (log / output sanitizer).
#include <Arduino.h>
#include <ArduinoJson.h>

#include <string>

#include "services/local/local_proto.h"

namespace e2ee {
bool begin();                                    // setup(): after offline::begin() + bus::begin()
void tick();                                     // cellular task loop (self-throttled)
bool paired();
std::string pinnedOrg();                       // "" when unpaired (services/phone settings owner)
void infoJson(JsonObject o);                     // info.e2ee (public keys only)
void onPair(const char* json, size_t len);       // <root>/<id>/pair
void onCmd(const char* json, size_t len);        // <root>/<id>/e2e/cmd
bool keyUpdate(const char* bundleJson, String& out);
bool osRotate(const char* json, String& out);
void console(int argc, char** argv, Print& out);
// "release <org-id>" (plaintext from the server, since 1.3.0): forget the owner, keep the
// identity / pairing code. byGroup = "release grp <group-id>" (since 1.4.2).
// out = "released" or "error: unpaired|org|grp|args".
bool release(const char* id, String& out, bool byGroup = false);
// Runs an authenticated, class-checked command (E2EE command or local link session).
bool execCommand(const std::string& id, const std::string& line, const std::string& args, std::string& out);
// Local link (services/local, E2EE_PROTOCOL §14)
bool localPins(local::Pins& out);
bool signDs(const uint8_t* msg, size_t len, uint8_t sig[64]);
// §14.7 (since 1.4.0): PairRequest received over the local link; nullptr = paired + resp set.
const char* pairLocal(const char* json, size_t len, std::string& resp);
// §14.7: tag an unpaired tracker advertises over BLE; false when paired / IMEI unknown.
bool claimTag(uint8_t tag[8]);
}  // namespace e2ee
