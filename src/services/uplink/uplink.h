#pragma once
// Known Wi-Fi: when mobile data does not reach the server, the tracker uses a Wi-Fi network
// its owner saved (home, garage, phone hotspot; 2.4 GHz, WPA2/WPA3). Since 1.7.0.
// Spec: docs/MQTT_PROTOCOL.md "Known Wi-Fi"; rules: uplink_logic.h; server side: wifi_net.h.
//
// Who does what: this file drives the radio and holds the settings (NVS "wifinet");
// mqtt_client.cpp keeps the one server connection and asks useWifi() which way it goes;
// cellular.cpp keeps repairing mobile data meanwhile and tries it again (trial*).
//
// Network names and passwords belong to the owner: set and read by E2EE commands only, never
// logged, passwords never returned, all erased with the owner (release, factory reset).
#include <Arduino.h>
#include <ArduinoJson.h>

#include <string>

namespace uplink {

void begin();                // setup(), after e2ee
// Cellular task, often. mayBlock = false from inside an AT wait: radio steps only.
void step(bool mayBlock);

bool useWifi();              // the server connection goes over the Wi-Fi now
void serverUp();             // result of connecting over it
void serverFailed();

bool trialDue(bool lte);     // time to try mobile data again
void trialStart();
void trialFailed();
bool trial();                // running
bool trialExpired();

// "wifi scan|seen|try|set|get|test|clear" (class already checked).
bool command(const std::string& line, const std::string& args, std::string& out);
void eraseAll();
bool configured();           // networks are saved
void toJson(JsonObject o);   // ops: signal only, no names
void console(int argc, char** argv, Print& out);

}  // namespace uplink
