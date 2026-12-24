#pragma once
// Pure line rules of the AT channel (no Arduino: also compiled into test/sms_host).
//
// A USSD answer in the IRA character set is quoted text that may hold line breaks
// ("+CUSD: 1,"1. Balance\r\n2. Packs",15"), so one answer spans several UART lines. The
// reader joins them until the closing quote; the caller bounds the wait and the size.
#include <ctype.h>
#include <string.h>

namespace atlines {

// True while `line` is a "+CUSD:" answer whose quoted text has not ended yet. It has ended
// when only [,<dcs>] follows the last quote (the text itself may contain quotes).
inline bool cusdOpen(const char* line) {
  if (!line || strncmp(line, "+CUSD:", 6)) return false;
  const char* first = strchr(line, '"');
  if (!first) return false;
  // the text starts right after "<m>,": a quote anywhere else is not an opening one
  for (const char* p = line + 6; p < first; p++)
    if (*p != ' ' && *p != ',' && !isdigit((unsigned char)*p)) return false;
  const char* p = strrchr(line, '"');
  if (p == first) return true;
  p++;
  while (*p == ' ') p++;
  if (!*p) return false;
  if (*p != ',') return true;
  for (p++; *p; p++)
    if (*p != ' ' && !isdigit((unsigned char)*p)) return true;
  return false;
}

}  // namespace atlines
