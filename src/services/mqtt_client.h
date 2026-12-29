#pragma once
// The one server connection. Runs on the cellular task, over one of two links:
//   Modem  mobile data, the A76xx built-in client (AT+CMQTT*) - the normal way
//   Wifi   a saved Wi-Fi network over the ESP32 (services/uplink, since 1.7.0), while mobile
//          data does not reach the server
// Same client id, login, topics and session numbers: to the server it is the same tracker,
// and never two connections at once.
//
// Topics: <root>/<id>/<suffix>
//   status (retained, LWT "offline")  info (retained)  loc  obd  dtc  health  event  log
//   cmd  <- commands in        cmd/resp -> command results out
//   E2EE (docs/MQTT_PROTOCOL.md "End-to-end encryption"):
//   pair <- PairRequest        pair/resp -> PairResponse
//   e2e/cmd <- CmdEnvelope     e2e/<type> -> envelopes   keyx -> key announcement (retained)
//
// Failover: backoff with jitter (3 s .. 1 min, 3 min after 10 failures; net_logic.h), from
// the start again on every new network; after 3 failed
// connects switch to the fallback broker (mqtt_host2); repeated failures are
// reported to the network layer which escalates its recovery ladder.
#include <Arduino.h>
#include <ArduinoJson.h>
#include "drivers/at_channel.h"

namespace mqtt {
void init();
void onUrc(const char* line);                       // fed by the cellular URC handler
void onRx(const char* topic, const char* payload, size_t len);
void step(AtChannel& at, bool mayConnect);          // mobile data: call when the network is online
void networkReady();                                // new data session: connect now
void networkLost();                                 // mobile network went down
bool connected();
const char* lastError();   // of the last failed connect or publish, "" if none (cell task only)                                   // over either link
bool viaModem();                                    // connected over mobile data
bool viaWifi();                                     // connected over the Wi-Fi
void poll(AtChannel& at);                           // every loop, also without mobile network
void wifiLost();                                    // the Wi-Fi client dropped (its own task)
// Failed CONNECT attempts in a row since the last successful one (status LED).
uint32_t failStreak();
uint32_t netFails();                                // of these, on the current network
// Session number of the current/last CONNECT: boot count * 1000 + connects this boot.
// Monotonic across reconnects and reboots; carried in the online status and the last will
// so the portal can ignore a stale will of an older session (it may arrive late).
uint32_t session();
bool publish(AtChannel& at, const char* suffix, const char* payload, size_t len, uint8_t qos, bool retain);
void disconnect(AtChannel& at);                     // the modem link
void reconnectNow();
// Remote password change (docs/MQTT_PROTOCOL.md "Remote password change"): keeps the
// password of the current (connected = proven) session as mqtt_pass_old and stores `pw`
// as mqtt_pass. The next connects use the new one; after 3 CONNECT failures in a row the
// old one is tried; whichever is accepted first wins for good (event mqtt_cred).
// Refuses (err set, nothing changed) when not connected or `pw` is not 8-63 chars of
// A-Z a-z 0-9 - _ . ~ (it is quoted inside AT+CMQTTCONNECT).
bool setNewPassword(const char* pw, String& err);
// Incoming messages on the subscribed topics (exact match), heap copies.
enum class InKind : uint8_t { Cmd, Pair, E2eCmd };
struct Inbound {
  InKind kind;
  size_t len;
  char* data;  // null terminated; free with release()
};
bool popInbound(Inbound& in);
void release(Inbound& in);
void topic(char* out, size_t n, const char* suffix);
void toJson(JsonObject o);
void print(Print& out);
typedef void (*ConnectedHook)(AtChannel& at);
void setConnectedHook(ConnectedHook h);             // publishes status/info on connect
}  // namespace mqtt
