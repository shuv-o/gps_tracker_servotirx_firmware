#pragma once
// The server over the ESP32's own Wi-Fi: MQTT (ESP-IDF esp-mqtt), HTTPS ranges for updates
// and a check that a network reaches the server. TLS always, certificate checked against
// server_ca.h. Everything here is called by the cellular task (it owns the server
// connection, mqtt_client.cpp); esp-mqtt runs its own task for receiving and keep-alive.
#include <Arduino.h>

namespace uplink {

struct Session {
  const char *host, *clientId, *user, *pass, *willTopic, *will;
  int port, keepaliveS;
};

// Connect and subscribe (QoS 1). Blocks up to ~30 s, feeds the watchdog. false + reason.
bool mqttOpen(const Session& s, const char* const* topics, size_t n, char* why, size_t whyLen);
// true once the server has it (QoS 1: acknowledged).
bool mqttPublish(const char* topic, const char* payload, size_t len, int qos, bool retain);
// clean = say goodbye, so the server does not announce the last will.
void mqttClose(bool clean);

// TLS connection to the server and nothing more (`wifi test`). Blocks up to ~10 s.
bool serverReachable(const char* host, int port);

// Bytes [from, to] of url into buf (cap bytes). HTTP status or < 0; got, total = file size.
int httpRange(const char* url, size_t from, size_t to, uint8_t* buf, size_t cap, size_t* got, long* total);

}  // namespace uplink
