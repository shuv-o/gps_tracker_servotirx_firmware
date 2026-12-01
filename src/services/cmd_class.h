#pragma once
// Command classes (web portal docs/E2EE_PROTOCOL.md §8.2) - who may run which command
// over which channel. Pure C++ (no Arduino), used by commands.cpp (plaintext gate) and
// by the E2EE engine (signer check), and tested on the host.
//
//   class      examples                                   plaintext cmd        e2e/cmd signer
//   OPS_READ   status, net, obd, counters, logs, report   yes (output redacted  group or org
//                                                         while paired)
//   OPS_ADMIN  reboot, ota, config set, queue clear, log  yes                  org
//   MEMBER     gnss, gps, pids, dtc (read), alerts         only while unpaired  group or org
//   ADMIN      dtc clear, can send/sniff/rescan, at,       only while unpaired  org
//              immobilize / geofence (future)
//   LOCAL      e2ee (keys, pairing code, factory reset)    never                never (USB only)
//
// "Ops commands MUST NOT be able to read E2EE data" (§8.2): MEMBER / ADMIN commands read
// or change the vehicle and are therefore refused in plaintext once the tracker is paired.
#include <ctype.h>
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

// First two words of a command line, lower-cased (case-insensitive like runLine).
inline Cls classify(const char* line) {
  char w0[16] = "", w1[16] = "";
  const char* p = line ? line : "";
  for (int k = 0; k < 2; k++) {
    char* w = k ? w1 : w0;
    while (*p == ' ' || *p == '\t') p++;
    size_t n = 0;
    while (*p && *p != ' ' && *p != '\t' && *p != '\r' && *p != '\n') {
      if (n < 15) w[n++] = (char)tolower((unsigned char)*p);
      p++;
    }
    w[n] = 0;
  }
  bool arg = w1[0] != 0;
  auto is = [&](const char* s) { return !strcmp(w0, s); };
  if (is("e2ee")) return LOCAL;
  if (is("gnss") || is("pids") || is("alerts")) return MEMBER;
  if (is("gps")) return arg ? OPS_ADMIN : MEMBER;
  if (is("dtc")) return !strcmp(w1, "clear") ? ADMIN : MEMBER;
  if (is("at") || is("immobilize") || is("mobilize") || is("geofence")) return ADMIN;
  if (is("can")) return arg ? ADMIN : OPS_READ;
  if (is("ota") || is("reboot") || is("keyupdate") || is("osrotate")) return OPS_ADMIN;
  if (is("config")) return (!arg || !strcmp(w1, "list") || !strcmp(w1, "get")) ? OPS_READ : OPS_ADMIN;
  if (is("mqtt") || is("modem") || is("rat") || is("log") || is("safemode")) return arg ? OPS_ADMIN : OPS_READ;
  if (is("queue")) return !strcmp(w1, "clear") ? OPS_ADMIN : OPS_READ;
  return OPS_READ;  // status, net, obd, tasks, counters, logs, report, ver, help, unknown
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
