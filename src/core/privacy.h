#pragma once
// Log / output sanitizer for E2EE (web portal docs/E2EE_PROTOCOL.md §8.2, SYSTEM_DESIGN §5).
//
// Once the tracker is paired with an organization, position, VIN and cell ids are
// E2EE-class: they may only leave the device sealed in an envelope. Two leak paths
// exist besides the data messages and are closed here:
//
//   * the log ring buffer - readable over plaintext MQTT with the ops command "logs".
//     While active(), log points that would print coordinates / VIN / cell ids print
//     "<e2ee>" instead, AT trace lines carrying such data are replaced
//     (sensitiveAtLine) and the ring is purged at the moment of pairing.
//   * plaintext command output ("status", "net", "obd" ... over <root>/<id>/cmd).
//     cmd::handleRemote runs plaintext commands inside a PlainRemoteScope; the print
//     functions consult redactOutput(). Outputs of E2EE commands (sealed into a cmdresp
//     envelope) and of the local USB console are not redacted.
//
// Pure C++ (no Arduino): also compiled into the host test.
#include <string.h>

namespace privacy {

// Set by the E2EE service at boot and on pairing / factory reset.
void setPaired(bool paired);
// True while paired: logs must not contain position, VIN or cell ids.
bool active();
// True while a plaintext MQTT command runs on a paired tracker.
bool redactOutput();

struct PlainRemoteScope {
  PlainRemoteScope();
  ~PlainRemoteScope();
};

constexpr const char* REDACTED = "<e2ee>";

// Modem lines that carry a position or serving-cell identity (AT trace / URC logs).
inline bool sensitiveAtLine(const char* line) {
  static const char* const P[] = {"+CGNSSINFO", "+CGPSINFO", "+CGNSINF", "+CLBS",  "+CPSI",   "+CREG:",
                                  "+CEREG:",    "+CGREG:",   "+CENG",    "+CNETCI", "+CCINFO", "$GP",
                                  "$GN",        "$GA",       "$GB",      "$GL"};
  if (!line) return false;
  // skip a trace prefix such as "<< " / ">> "
  while (*line == '<' || *line == '>' || *line == ' ') line++;
  for (const char* p : P)
    if (!strncmp(line, p, strlen(p))) return true;
  // AT+CLBS / AT+CGNSSINFO commands themselves are harmless, their answers are not
  return false;
}
// Modem lines that carry someone's phone number or SMS text (SIM inbox, services/phone):
// personal data, redacted whether paired or not. Covers the SMS / caller-id answers and
// URCs and the PDU line itself (a long run of hex digits).
inline bool personalAtLine(const char* line) {
  // AT+CUSD / +CUSD: USSD codes, menus and replies (a reply can be a mobile-money PIN)
  static const char* const P[] = {"+CMGR", "+CMGL", "+CMT:", "+CLIP", "+CLCC", "+CCWA", "+CDS:", "+CUSD", "AT+CUSD",
                                  "AT+CMQTTCONNECT", "AT+CGAUTH", "AT+CPIN="};  // passwords, SIM PIN
  if (!line) return false;
  while (*line == '<' || *line == '>' || *line == ' ') line++;
  for (const char* p : P)
    if (!strncmp(line, p, strlen(p))) return true;
  size_t n = 0;
  for (const char* s = line; *s; s++, n++) {
    char c = *s;
    if (!((c >= '0' && c <= '9') || (c >= 'A' && c <= 'F') || (c >= 'a' && c <= 'f'))) return false;
  }
  return n >= 20;  // PDU (an SMS PDU has at least ~26 hex digits)
}

}  // namespace privacy
