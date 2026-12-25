#pragma once
// Wi-Fi radio arbiter - the ESP32-S3 Wi-Fi is shared by three users:
//   * wifiloc (services/wifiloc): short passive STA scans for basement positions;
//   * the local link access point (services/local/wifi_link): the app joins it on request;
//   * the known-Wi-Fi way to the server (services/uplink): scans for and joins a saved network.
// Each user only says what it needs; the arbiter sets the combined mode (OFF / STA / AP /
// AP_STA) so one user switching off never cuts the other. While the access point is up,
// wifiloc does not start scans (a scan hops channels and would stall the app's link; the
// phone being next to the car makes the scan pointless anyway). Thread safe.
#include <Arduino.h>

namespace radio {
void begin();
bool staOn();                 // scanning wanted (wifiloc)
void staOff();
// Access point with WPA2 (psk 8..63 chars), max one station. False on driver failure.
bool apOn(const char* ssid, const char* psk, uint8_t channel = 6);
void apOff();
bool apActive();
// Known Wi-Fi (services/uplink): the station stays on for scan + connection until linkOff(),
// which also forgets the network. busy = scanning or joining now: nobody else may scan (a
// scan in the middle of a join makes it fail). Joined, short scans by wifiloc are fine.
bool linkOn();
void linkOff();
void linkBusy(bool busy);
bool linkIsBusy();
}  // namespace radio
