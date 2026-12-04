#pragma once
// Wi-Fi transport of the local link (web portal docs/E2EE_PROTOCOL.md §14.5).
//
// Off by default. An authenticated session asks for it ({"t":"wifi","op":"on"}); the
// tracker then starts a WPA2 access point with a FRESH SSID "SVX-<4 hex>" and a fresh
// 20-character passphrase (sent back sealed), one station max, and a TCP server on
// 192.168.4.1:7300. The app joins, connects and runs a new full handshake over TCP.
// Off again after wifi_ap_ttl_s without an open TCP session, on {"op":"off"}, or reboot.
// The radio is shared with wifiloc through drivers/wifi_radio.h.
//
// All functions run on the local task (local_link.cpp), which polls the server.
#include <Arduino.h>

namespace wifilink {
constexpr uint16_t PORT = 7300;
struct Info {
  bool on;
  char ssid[16];
  char psk[24];
  char ip[16];
  uint16_t port;
  uint32_t ttl;
};
bool on(Info& out);           // start (or keep) the access point; fills ssid/psk
void off();
bool active();
void poll();                  // accept / read / expire; feeds local::rx(Transport::Tcp)
bool send(const uint8_t* p, size_t n);
void dropClient();
void print(Print& out);
}  // namespace wifilink
