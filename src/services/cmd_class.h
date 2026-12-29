#pragma once
// Command classes (web portal docs/E2EE_PROTOCOL.md §8.2) - who may run which command
// over which channel. Pure C++ (no Arduino), used by commands.cpp (plaintext gate) and
// by the E2EE engine (signer check), and tested on the host.
//
//   class      examples                                   plaintext cmd        e2e/cmd signer
//   OPS_READ   status, net, obd, counters, logs, report   yes (output redacted  group or org
//                                                         while paired)
//   OPS_ADMIN  reboot, ota, config set, log,              yes                  org
//              release <org> | release grp <group> (forget the owner, since 1.3.0 / 1.4.2)
//   MEMBER     gnss, gps, pids, dtc (read), alerts,        only while unpaired  group or org
//              diag, car, immobilize status, phone get, wifi get
//   ADMIN      dtc clear, can sniff/rescan, at,            only while unpaired  org
//              immobilize on|off, geofence (future),
//              ussd, phone set|clear, wifi set|test|clear
//              config set geo_url (since 1.4.1; e2eOnly), config set mqtt_host|
//              mqtt_port|mqtt_tls|mqtt_user|topic_root, queue clear (since 1.8.6)
//   LOCAL      e2ee (keys, pairing code, factory reset),   never                never (USB only)
//              config set immob_* (relay wiring), can send|sleeptest (since 1.8.6)
//
// "Ops commands MUST NOT be able to read E2EE data" (§8.2): MEMBER / ADMIN commands read
// or change the vehicle and are therefore refused in plaintext once the tracker is paired.
//
// E2EE-only lines (e2eOnly): "immobilize on|off" (web portal docs/DIAGNOSTICS.md §2 - signer
// org only) and "diag" (its result is a sealed e2e/diag report) are refused on plaintext MQTT
// even while unpaired: the ops server alone must never be able to cut a car's engine.
// "ussd" (dials codes: credit, mobile money) and "phone set|get|clear" (who may locate the
// car by SMS) are E2EE-only for the same reason.
// The relay wiring (immob_gpio / immob_active_high) is set on the USB console by the
// installer only: a wrong level or pin applied by a remote "config set" + "reboot" could
// energize the relay of a moving car.
#include <ctype.h>
#include <stdio.h>
#include <string.h>

namespace cmdclass {

enum Cls : unsigned char { OPS_READ, OPS_ADMIN, MEMBER, ADMIN, LOCAL };

inline const char* name(Cls c) {
  switch (c) {
    case OPS_READ: return "ops";
    case OPS_ADMIN: return "ops-admin";
    case MEMBER: return "member";
    case ADMIN: return "admin";
    default: return "local";
  }
}

// First three words of a command line, lower-cased (case-insensitive like runLine).
inline void words3(const char* line, char (&w0)[16], char (&w1)[16], char (&w2)[16]) {
  char* ws[3] = {w0, w1, w2};
  const char* p = line ? line : "";
  for (int k = 0; k < 3; k++) {
    char* w = ws[k];
    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;  // exactly like runLine's strtok
    size_t n = 0;
    while (*p && *p != ' ' && *p != '\t' && *p != '\r' && *p != '\n') {
      if (n < 15) w[n++] = (char)tolower((unsigned char)*p);
      p++;
    }
    w[n] = 0;
  }
}

// A remote command is one line. Control characters inside it have no honest use, and a parser
// that sees them differently from this one opens a way around the classes: until 1.8.5 a
// leading line feed made every command an "ops read" (found in the review of 2026-12-29).
inline bool cleanLine(const char* line) {
  if (!line) return true;
  size_t n = strlen(line);
  while (n && (line[n - 1] == '\r' || line[n - 1] == '\n')) n--;  // a line end is fine
  for (size_t i = 0; i < n; i++) {
    const unsigned char c = (unsigned char)line[i];
    if ((c < 0x20 && c != '\t') || c == 0x7F) return false;
  }
  return true;
}

inline Cls classify(const char* line) {
  if (!cleanLine(line)) return LOCAL;  // never remote
  char w0[16] = "", w1[16] = "", w2[16] = "";
  words3(line, w0, w1, w2);
  bool arg = w1[0] != 0;
  auto is = [&](const char* s) { return !strcmp(w0, s); };
  if (is("e2ee") || is("factory")) return LOCAL;  // factory: station over USB only
  if (is("gnss") || is("pids") || is("alerts") || is("diag") || is("car")) return MEMBER;
  if (is("immobilize")) return !strcmp(w1, "status") ? MEMBER : ADMIN;
  // `led` shows the immobilizer state (E2EE-class) -> member; `led test` is a harmless lamp test
  if (is("led")) return arg ? OPS_ADMIN : MEMBER;
  // live map: "live <s>" only raises the loc rate (sealed loc stays E2EE) - the portal sends it
  if (is("live")) return arg ? OPS_ADMIN : OPS_READ;
  if (is("gps")) return arg ? OPS_ADMIN : MEMBER;
  if (is("dtc")) return !strcmp(w1, "clear") ? ADMIN : MEMBER;
  if (is("at") || is("mobilize") || is("geofence")) return ADMIN;
  // SIM: "ussd" dials codes (can spend credit / reach mobile money) and "phone set|clear"
  // decides who may locate the car by SMS -> admin; "phone get" lists those numbers -> member;
  // bare "phone" = counters
  if (is("ussd")) return ADMIN;
  if (is("phone")) return !arg ? OPS_READ : !strcmp(w1, "get") ? MEMBER : ADMIN;
  // saved Wi-Fi networks (services/uplink): names tell where the owner lives -> like phone
  if (is("wifi")) return !arg ? OPS_READ : !strcmp(w1, "get") ? MEMBER : ADMIN;
  // raw frames on the car's bus and the chip test: service work next to the car, never remote
  if (is("can") && (!strcmp(w1, "send") || !strcmp(w1, "sleeptest"))) return LOCAL;
  if (is("can")) return arg ? ADMIN : OPS_READ;
  if (is("ota") || is("reboot") || is("keyupdate") || is("osrotate")) return OPS_ADMIN;
  // staff release (E2EE_PROTOCOL.md §4 step 4b): forgets the owner, reads nothing and keeps
  // the immobilizer as it is - availability risk only, accepted by the user 2026-12-19
  if (is("release")) return OPS_ADMIN;
  if (is("config") && !strcmp(w1, "set") && !strncmp(w2, "immob", 5)) return LOCAL;
  // geo_url decides WHERE the tracker sends its cell ids + Wi-Fi scan without a fix -
  // location-equivalent data. Plaintext (ops server) must never redirect it (security
  // audit 2026-12-23, since 1.4.1): owner/admin as an E2EE command, or the USB console.
  if (is("config") && !strcmp(w1, "set") && !strcmp(w2, "geo_url")) return ADMIN;
  // Which server the tracker belongs to: once it is paired only its owner may change that. A
  // plaintext "config set mqtt_host" would take a car away from its owner for good (1.8.6).
  if (is("config") && !strcmp(w1, "set") &&
      (!strcmp(w2, "mqtt_host") || !strcmp(w2, "mqtt_host2") || !strcmp(w2, "mqtt_port") || !strcmp(w2, "mqtt_port2") ||
       !strcmp(w2, "mqtt_tls") || !strcmp(w2, "mqtt_user") || !strcmp(w2, "topic_root")))
    return ADMIN;
  if (is("config")) return (!arg || !strcmp(w1, "list") || !strcmp(w1, "get")) ? OPS_READ : OPS_ADMIN;
  if (is("mqtt") || is("modem") || is("rat") || is("log") || is("safemode")) return arg ? OPS_ADMIN : OPS_READ;
  if (is("queue")) return !strcmp(w1, "clear") ? ADMIN : OPS_READ;  // the owner's unsent history
  return OPS_READ;  // status, net, obd, tasks, counters, logs, report, ver, help, unknown
}

// Lines that only run as E2EE commands (or on the USB console), never from plaintext MQTT.
inline bool e2eOnly(const char* line) {
  char w0[16] = "", w1[16] = "", w2[16] = "";
  words3(line, w0, w1, w2);
  if (!strcmp(w0, "diag")) return true;
  if (!strcmp(w0, "car") && w1[0]) return true;  // the profile tells which car this is
  if (!strcmp(w0, "ussd") || (!strcmp(w0, "phone") && w1[0])) return true;  // services/phone
  if (!strcmp(w0, "wifi") && w1[0]) return true;  // passwords; which network carries the data
  // also while unpaired: a URL planted before the customer pairs would outlive the pairing
  if (!strcmp(w0, "config") && !strcmp(w1, "set") && !strcmp(w2, "geo_url")) return true;
  return !strcmp(w0, "immobilize") && strcmp(w1, "status") != 0;
}

// Secret-bearing lines are never echoed (cmd/resp) or logged: "mqtt newpass <pw>" and
// "config set <key> <value>" for password / PIN keys (apn_pass, sim_pin, mqtt_pass,
// mqtt_pass_old, ...). Writes the safe form ("mqtt newpass ***") to `out` and returns
// true; returns false (out untouched) for every other line.
inline bool redact(const char* line, char* out, size_t n) {
  char w0[16] = "", w1[16] = "", w2[16] = "";
  words3(line, w0, w1, w2);
  if (!strcmp(w0, "mqtt") && !strcmp(w1, "newpass")) {
    snprintf(out, n, "mqtt newpass ***");
    return true;
  }
  if (!strcmp(w0, "config") && !strcmp(w1, "set") && w2[0]) {
    size_t k = strlen(w2);
    bool secret = strstr(w2, "pass") != nullptr || (k >= 4 && !strcmp(w2 + k - 4, "_pin"));
    if (secret) {
      snprintf(out, n, "config set %s ***", w2);
      return true;
    }
  }
  return false;
}

// Plaintext MQTT command (<root>/<id>/cmd).
inline bool allowedPlain(Cls c, bool paired) {
  if (c == LOCAL) return false;
  if (c == MEMBER || c == ADMIN) return !paired;
  return true;
}

// E2EE command (<root>/<id>/e2e/cmd), already authenticated.
inline bool allowedE2e(Cls c, bool orgSigner) {
  if (c == LOCAL) return false;
  if (c == OPS_ADMIN || c == ADMIN) return orgSigner;
  return true;
}

}  // namespace cmdclass
