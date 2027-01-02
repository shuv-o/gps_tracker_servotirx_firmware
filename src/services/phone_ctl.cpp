// SMS control, SMS alerts and USSD parsing - see phone_ctl.h.
#include "services/phone_ctl.h"

#include <ArduinoJson.h>
#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include <vector>

#include "services/sms_pdu.h"

namespace phonectl {

const char* const ALERT_KINDS[N_ALERT_KINDS] = {
    "geofence_enter", "geofence_exit", "overspeed",   "idle",       "ignition_on",
    "ignition_off",   "low_voltage",   "dtc_new",     "harsh_accel", "harsh_brake",
    "tow",            "guard_ignition", "guard_move", "power_cut",  "power_restored"};

namespace {

int kindIndex(const char* k) {
  for (size_t i = 0; i < N_ALERT_KINDS; i++)
    if (!strcmp(ALERT_KINDS[i], k)) return (int)i;
  return -1;
}

// "+" optional, 6..15 digits (E.164). Stored as given (digits and the leading '+').
bool validNumber(const char* s) {
  if (!s) return false;
  const char* d = *s == '+' ? s + 1 : s;
  size_t n = strlen(d);
  if (n < 6 || n > 15) return false;
  for (size_t i = 0; i < n; i++)
    if (!isdigit((unsigned char)d[i])) return false;
  return true;
}

// UTF-8 text without control characters, at most cap-1 bytes.
bool validName(const char* s, size_t cap) {
  size_t n = strlen(s);
  if (n >= cap) return false;
  for (size_t i = 0; i < n; i++)
    if ((unsigned char)s[i] < 0x20 || s[i] == 0x7F) return false;
  return true;
}

size_t digitsOf(const char* s, char* out, size_t cap) {
  size_t k = 0;
  for (; s && *s && k + 1 < cap; s++)
    if (isdigit((unsigned char)*s)) out[k++] = *s;
  out[k] = 0;
  return k;
}

bool readNumbers(JsonVariantConst v, char (*dst)[NUM_CAP], size_t cap, uint8_t& n, const char* what,
                 std::string& err) {
  n = 0;
  if (v.isNull()) return true;
  if (!v.is<JsonArrayConst>()) { err = std::string(what) + " must be a list"; return false; }
  for (JsonVariantConst e : v.as<JsonArrayConst>()) {
    const char* s = e.as<const char*>();
    if (!e.is<const char*>() || !validNumber(s)) { err = std::string(what) + ": invalid phone number"; return false; }
    if (n >= cap) { err = std::string(what) + ": at most " + std::to_string(cap) + " numbers"; return false; }
    for (uint8_t i = 0; i < n; i++)
      if (sameNumber(dst[i], s)) { err = std::string(what) + ": duplicate number"; return false; }
    strncpy(dst[n], s, NUM_CAP - 1);
    dst[n][NUM_CAP - 1] = 0;
    n++;
  }
  return true;
}

void jsonStr(std::string& o, const char* s) {
  o += '"';
  for (; *s; s++) {
    unsigned char c = (unsigned char)*s;
    if (c == '"' || c == '\\') { o += '\\'; o += (char)c; }
    else if (c < 0x20) { char b[8]; snprintf(b, sizeof b, "\\u%04x", c); o += b; }
    else o += (char)c;
  }
  o += '"';
}

// "17 Dec 14:05" in the configured time zone ("" if the time is unknown).
std::string when(const Config& c, uint32_t utc) {
  if (!utc) return "";
  static const char* const MON[] = {"Jan", "Feb", "Mar", "Apr", "May", "Jun",
                                    "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"};
  int64_t t = (int64_t)utc + (int64_t)c.tzMin * 60;
  int64_t days = t / 86400, sod = t % 86400;
  // civil from days (H. Hinnant)
  days += 719468;
  int64_t era = (days >= 0 ? days : days - 146096) / 146097;
  unsigned doe = (unsigned)(days - era * 146097);
  unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
  unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
  unsigned mp = (5 * doy + 2) / 153;
  unsigned d = doy - (153 * mp + 2) / 5 + 1;
  unsigned m = mp < 10 ? mp + 3 : mp - 9;
  char b[24];
  snprintf(b, sizeof b, "%u %s %02u:%02u", d, MON[m - 1], (unsigned)(sod / 3600), (unsigned)(sod % 3600 / 60));
  return b;
}

std::string dur(uint32_t s) {
  char b[24];
  if (s < 90) snprintf(b, sizeof b, "%lu s", (unsigned long)s);
  else if (s < 5400) snprintf(b, sizeof b, "%lu min", (unsigned long)(s / 60));
  else if (s < 172800) snprintf(b, sizeof b, "%lu h", (unsigned long)(s / 3600));
  else snprintf(b, sizeof b, "%lu days", (unsigned long)(s / 86400));
  return b;
}

std::string ago(uint32_t s) { return dur(s) + " ago"; }

std::string mapLink(double lat, double lon) {
  char b[80];
  snprintf(b, sizeof b, "https://maps.google.com/?q=%.5f,%.5f", lat, lon);
  return b;
}

std::string head(const Config& c) { return c.name[0] ? std::string(c.name) : std::string("Tracker"); }

}  // namespace

bool weakPin(const char* p) {
  size_t n = strlen(p);
  if (n < 2) return true;
  bool same = true, up = true, down = true;
  for (size_t i = 1; i < n; i++) {
    same &= p[i] == p[0];
    up &= p[i] == p[i - 1] + 1;
    down &= p[i] == p[i - 1] - 1;
  }
  return same || up || down;
}

bool parseConfig(const char* json, size_t len, const Config& prev, const char* org, Config& out, std::string& err) {
  out = Config();
  JsonDocument d;
  if (!json || deserializeJson(d, json, len, DeserializationOption::NestingLimit(3)) || !d.is<JsonObjectConst>()) {
    err = "settings must be a JSON object";
    return false;
  }
  static const char* const KEYS[] = {"v", "name", "tz", "pin", "cmd", "auth", "notify", "to",
                                     "kinds", "when", "loc", "max_day"};
  for (JsonPairConst kv : d.as<JsonObjectConst>()) {
    bool known = false;
    for (const char* k : KEYS) known |= !strcmp(kv.key().c_str(), k);
    if (!known) { err = std::string("unknown setting ") + kv.key().c_str(); return false; }
  }
  if (!d["v"].isNull() && d["v"].as<int>() != 1) { err = "unsupported settings version"; return false; }
  const char* name = d["name"] | "";
  if (!d["name"].isNull() && !d["name"].is<const char*>()) { err = "name must be text"; return false; }
  if (!validName(name, sizeof out.name)) { err = "name too long or has control characters"; return false; }
  strcpy(out.name, name);
  if (!d["tz"].isNull()) {
    if (!d["tz"].is<int>() || d["tz"].as<int>() < -720 || d["tz"].as<int>() > 840) { err = "tz must be minutes (-720..840)"; return false; }
    out.tzMin = (int16_t)d["tz"].as<int>();
  }
  if (!d["max_day"].isNull()) {
    int m = d["max_day"].is<int>() ? d["max_day"].as<int>() : -1;
    if (m < 1 || m > (int)MAX_DAY_LIMIT) { err = "max_day must be 1..100"; return false; }
    out.maxDay = (uint8_t)m;
  }
  out.cmd = d["cmd"] | false;
  out.notify = d["notify"] | false;
  out.loc = d["loc"] | false;
  const char* w = d["when"] | "always";
  if (!strcmp(w, "offline")) out.offlineOnly = true;
  else if (strcmp(w, "always")) { err = "when must be always or offline"; return false; }

  if (!d["pin"].isNull()) {
    const char* p = d["pin"].is<const char*>() ? d["pin"].as<const char*>() : "";
    size_t n = strlen(p);
    bool digits = n >= 4 && n <= 8;
    for (size_t i = 0; i < n && digits; i++) digits = isdigit((unsigned char)p[i]);
    if (!digits) { err = "PIN must be 4 to 8 digits"; return false; }
    if (weakPin(p)) { err = "PIN too easy to guess (avoid 1111, 1234, 9876...)"; return false; }
    strcpy(out.pin, p);
  } else {
    strcpy(out.pin, prev.pin);
  }
  if (!readNumbers(d["auth"], out.auth, MAX_AUTH, out.nAuth, "auth", err)) return false;
  if (!readNumbers(d["to"], out.to, MAX_TO, out.nTo, "to", err)) return false;
  JsonVariantConst ks = d["kinds"];
  if (!ks.isNull()) {
    if (!ks.is<JsonArrayConst>()) { err = "kinds must be a list"; return false; }
    for (JsonVariantConst k : ks.as<JsonArrayConst>()) {
      int i = k.is<const char*>() ? kindIndex(k.as<const char*>()) : -1;
      if (i < 0) { err = "unknown alert kind"; return false; }
      out.kinds |= 1u << i;
    }
  }
  if (out.cmd && (!out.pin[0] || !out.nAuth)) { err = "SMS commands need a PIN and at least one number"; return false; }
  if (out.notify && (!out.nTo || !out.kinds)) { err = "SMS alerts need a number and at least one alert"; return false; }
  strncpy(out.org, org ? org : "", sizeof out.org - 1);
  out.set = true;
  return true;
}

void configJson(const Config& c, bool withPin, std::string& o) {
  char b[48];
  o = "{\"v\":1,\"name\":";
  jsonStr(o, c.name);
  snprintf(b, sizeof b, ",\"tz\":%d,\"cmd\":%s", c.tzMin, c.cmd ? "true" : "false");
  o += b;
  if (withPin) { o += ",\"pin\":"; jsonStr(o, c.pin); }
  else o += c.pin[0] ? ",\"pin_set\":true" : ",\"pin_set\":false";
  o += ",\"auth\":[";
  for (uint8_t i = 0; i < c.nAuth; i++) { if (i) o += ','; jsonStr(o, c.auth[i]); }
  o += "],\"notify\":";
  o += c.notify ? "true" : "false";
  o += ",\"to\":[";
  for (uint8_t i = 0; i < c.nTo; i++) { if (i) o += ','; jsonStr(o, c.to[i]); }
  o += "],\"kinds\":[";
  bool first = true;
  for (size_t i = 0; i < N_ALERT_KINDS; i++)
    if (c.kinds & (1u << i)) { if (!first) o += ','; first = false; jsonStr(o, ALERT_KINDS[i]); }
  snprintf(b, sizeof b, "],\"when\":\"%s\",\"loc\":%s,\"max_day\":%u", c.offlineOnly ? "offline" : "always",
           c.loc ? "true" : "false", c.maxDay);
  o += b;
  o += '}';
}

bool sameNumber(const char* a, const char* b) {
  char da[24], db[24];
  size_t na = digitsOf(a, da, sizeof da), nb = digitsOf(b, db, sizeof db);
  if (!na || !nb) return false;
  if (na < 10 || nb < 10) return na == nb && !strcmp(da, db);
  return !strcmp(da + na - 10, db + nb - 10);
}

bool isAuthorized(const Config& c, const char* from) {
  if (!c.set || !c.cmd || !from || !*from) return false;
  for (uint8_t i = 0; i < c.nAuth; i++)
    if (sameNumber(c.auth[i], from)) return true;
  return false;
}

Cmd parseCommand(const char* text, char* pin, size_t cap) {
  if (cap) pin[0] = 0;
  if (!text) return Cmd::None;
  char w[2][16] = {{0}};
  int nw = 0;
  const char* p = text;
  for (;;) {
    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
    if (!*p) break;
    if (nw == 2) return Cmd::None;  // a third word: ordinary text
    size_t k = 0;
    while (*p && *p != ' ' && *p != '\t' && *p != '\r' && *p != '\n') {
      if (k >= 15) return Cmd::None;
      w[nw][k++] = (char)toupper((unsigned char)*p++);
    }
    nw++;
  }
  if (nw != 2) return Cmd::None;
  Cmd c = !strcmp(w[0], "LOC") || !strcmp(w[0], "WHERE") ? Cmd::Loc
          : !strcmp(w[0], "STATUS")                     ? Cmd::Status
          : !strcmp(w[0], "HELP")                       ? Cmd::Help
                                                        : Cmd::None;
  if (c != Cmd::None && cap) {
    strncpy(pin, w[1], cap - 1);
    pin[cap - 1] = 0;
  }
  return c;
}

const char* cmdName(Cmd c) {
  switch (c) {
    case Cmd::Loc: return "loc";
    case Cmd::Status: return "status";
    case Cmd::Help: return "help";
    default: return "";
  }
}

bool pinMatches(const Config& c, const char* pin) {
  size_t a = strlen(c.pin), b = strlen(pin);
  if (!a) return false;
  unsigned diff = (unsigned)(a ^ b);
  for (size_t i = 0; i < sizeof c.pin; i++) {
    char x = i < a ? c.pin[i] : 0, y = i < b ? pin[i] : 0;
    diff |= (unsigned)(x ^ y);
  }
  return diff == 0 && b < sizeof c.pin;
}

// ---------------------------------------------------------------- PinGuard
bool PinGuard::locked(const char* from, uint32_t now) const {
  if (_gLocked && (int32_t)(now - _gLockUntil) < 0) return true;
  for (const Slot& s : _s)
    if (s.used && s.lockedNow && sameNumber(s.num, from) && (int32_t)(now - s.lockUntil) < 0) return true;
  return false;
}

void PinGuard::fail(const char* from, uint32_t now) {
  if (!_global || now - _gFirst > WINDOW_MS) { _global = 0; _gFirst = now; }
  if (++_global >= GLOBAL) { _gLocked = true; _gLockUntil = now + LOCK_MS; _global = 0; }
  Slot* slot = nullptr;
  for (Slot& s : _s)
    if (s.used && sameNumber(s.num, from)) slot = &s;
  if (!slot) {  // a free slot, else the oldest one that is not locked right now
    for (Slot& s : _s)
      if (!s.used) { slot = &s; break; }
    for (Slot& s : _s) {
      if (slot) break;
      if (s.lockedNow && (int32_t)(now - s.lockUntil) < 0) continue;
      slot = &s;
    }
    if (!slot) slot = &_s[0];
    for (Slot& s : _s)
      if (slot->used && s.used && !(s.lockedNow && (int32_t)(now - s.lockUntil) < 0) &&
          (int32_t)(s.first - slot->first) < 0)
        slot = &s;
    *slot = Slot();
    slot->used = true;
    strncpy(slot->num, from, NUM_CAP - 1);
    slot->first = now;
  }
  if (now - slot->first > WINDOW_MS && !(slot->lockedNow && (int32_t)(now - slot->lockUntil) < 0)) {
    slot->fails = 0;
    slot->first = now;
    slot->lockedNow = false;
  }
  if (++slot->fails >= PER_NUMBER) { slot->lockedNow = true; slot->lockUntil = now + LOCK_MS; }
}

void PinGuard::ok(const char* from) {
  for (Slot& s : _s)
    if (s.used && sameNumber(s.num, from) && !s.lockedNow) s = Slot();
}

void PinGuard::reset() { *this = PinGuard(); }

// ---------------------------------------------------------------- Budget
unsigned Budget::count(uint32_t now, uint32_t window) const {
  unsigned n = 0;
  for (size_t i = 0; i < _n; i++)
    if (now - _t[i] < window) n++;
  return n;
}

unsigned Budget::lastDay(uint32_t now) const { return count(now, 86400000UL); }

bool Budget::take(uint32_t now, unsigned maxDay) {
  if (maxDay > MAX_DAY_LIMIT) maxDay = MAX_DAY_LIMIT;
  if (count(now, 3600000UL) >= MAX_HOUR || count(now, 86400000UL) >= maxDay) return false;
  _t[_head] = now;
  _head = (_head + 1) % MAX_DAY_LIMIT;
  if (_n < MAX_DAY_LIMIT) _n++;
  return true;
}

// ---------------------------------------------------------------- texts
void formatLoc(const Config& c, const Snapshot& s, std::string& o) {
  o = head(c);
  if (!s.locValid) {
    o += ": location unknown - no GPS fix yet";
    if (s.noFixS) o += " (" + dur(s.noFixS) + " without fix)";
    o += ".";
    return;
  }
  std::string t = when(c, s.fixUtc ? s.fixUtc : s.utc);
  char b[64];
  switch (s.src) {
    case 'g': snprintf(b, sizeof b, "GPS, %u satellites", s.sats); break;
    case 'n': snprintf(b, sizeof b, "network, about %.0f m", s.accM > 0 ? s.accM : 500.0f); break;
    case 'c': snprintf(b, sizeof b, "cell tower, rough"); break;
    default: snprintf(b, sizeof b, "last known, %s", ago(s.ageS).c_str()); break;
  }
  o += " at ";
  if (!t.empty()) o += t + " ";
  o += "(" + std::string(b) + ")\n" + mapLink(s.lat, s.lon);
  if (s.kmhValid) { snprintf(b, sizeof b, "\nSpeed %.0f km/h", s.kmh); o += b; }
  if (s.ign >= 0) o += s.ign ? ", ignition on" : ", ignition off";
}

void formatStatus(const Config& c, const Snapshot& s, std::string& o) {
  char b[96];
  o = head(c) + " status";
  std::string t = when(c, s.utc);
  if (!t.empty()) o += " " + t;
  o += "\nPower: ";
  if (s.vpow == 0 || s.onBattery) o += "UNPLUGGED, on tracker battery";
  else if (s.vpow == 1) o += "vehicle";
  else o += "unknown";
  if (s.voltValid) { snprintf(b, sizeof b, " (%.1f V)", s.volt); o += b; }
  o += "\nIgnition: ";
  o += s.ign < 0 ? "unknown" : s.ign ? "on" : "off";
  if (s.engine == 1) o += ", engine running";
  if (s.kmhValid) { snprintf(b, sizeof b, ", %.0f km/h", s.kmh); o += b; }
  o += "\nGPS: ";
  if (s.locValid && s.src == 'g' && s.ageS < 120) { snprintf(b, sizeof b, "fix, %u satellites", s.sats); o += b; }
  else if (s.noFixS) o += "no fix for " + dur(s.noFixS);
  else o += "no fix";
  o += "\nNetwork: ";
  o += s.op[0] ? s.op : "none";
  if (s.rat[0]) { o += " "; o += s.rat; }
  if (s.csq >= 0 && s.csq <= 31) { snprintf(b, sizeof b, ", signal %d/31", s.csq); o += b; }
  o += s.online ? ", internet ok" : ", NO internet";
  if (s.locValid) o += "\n" + mapLink(s.lat, s.lon);
}

void formatHelp(const Config& c, std::string& o) {
  o = head(c) + " SMS commands (add your PIN):\nLOC <PIN> - location\nSTATUS <PIN> - power, ignition, GPS, network";
}

bool formatAlert(const Config& c, const char* alertJson, bool online, std::string& o) {
  o.clear();
  if (!c.set || !c.notify || !c.nTo || (c.offlineOnly && online) || !alertJson) return false;
  JsonDocument d;
  if (deserializeJson(d, alertJson, DeserializationOption::NestingLimit(3)) || !d.is<JsonObjectConst>()) return false;
  const char* kind = d["kind"] | "";
  int k = kindIndex(kind);
  if (k < 0 || !(c.kinds & (1u << k))) return false;
  JsonVariantConst det = d["d"];
  char b[96];
  const char* what = kind;
  std::string extra;
  if (!strcmp(kind, "geofence_enter")) what = "Entered a geofence";
  else if (!strcmp(kind, "geofence_exit")) what = "Left a geofence";
  else if (!strcmp(kind, "overspeed")) {
    what = "Overspeed";
    snprintf(b, sizeof b, ": %.0f km/h (limit %.0f)", det["kmh"] | 0.0, det["limit"] | 0.0);
    extra = b;
  } else if (!strcmp(kind, "idle")) what = "Engine idling too long";
  else if (!strcmp(kind, "ignition_on")) what = "Ignition turned on";
  else if (!strcmp(kind, "ignition_off")) what = "Ignition turned off";
  else if (!strcmp(kind, "low_voltage")) {
    what = "Low vehicle battery";
    snprintf(b, sizeof b, ": %.1f V", det["v"] | 0.0);
    extra = b;
  } else if (!strcmp(kind, "dtc_new")) what = "New engine fault code";
  else if (!strcmp(kind, "harsh_accel")) what = "Harsh acceleration";
  else if (!strcmp(kind, "harsh_brake")) what = "Harsh braking";
  else if (!strcmp(kind, "tow")) what = "Vehicle moved with ignition off (tow?)";
  else if (!strcmp(kind, "guard_ignition")) what = "ALERT: ignition turned on while parked";
  else if (!strcmp(kind, "guard_move")) what = "ALERT: vehicle moved while parked";
  else if (!strcmp(kind, "power_cut")) what = "Tracker unplugged from vehicle power";
  else if (!strcmp(kind, "power_restored")) what = "Vehicle power restored";
  o = head(c) + ": " + what + extra;
  uint32_t ts = d["ts"] | 0u;
  std::string t = when(c, ts);
  if (!t.empty()) o += " (" + t + ")";
  if (c.loc && d["lat"].is<double>() && d["lon"].is<double>()) {
    double lat = d["lat"].as<double>(), lon = d["lon"].as<double>();
    if (isfinite(lat) && isfinite(lon) && fabs(lat) <= 90 && fabs(lon) <= 180) o += "\n" + mapLink(lat, lon);
  }
  return true;
}

void maskCommand(const char* text, std::string& o) {
  char pin[16];
  Cmd c = parseCommand(text, pin, sizeof pin);
  o = c == Cmd::Loc ? "LOC" : c == Cmd::Status ? "STATUS" : c == Cmd::Help ? "HELP" : "";
  o += " ****";
}

// ---------------------------------------------------------------- USSD
bool parseCusd(const char* line, int& m, std::string& str, int& dcs) {
  str.clear();
  dcs = -1;
  if (!line || strncmp(line, "+CUSD:", 6)) return false;
  const char* p = line + 6;
  while (*p == ' ') p++;
  if (!isdigit((unsigned char)*p)) return false;
  m = *p - '0';
  if (m > 5 || isdigit((unsigned char)p[1])) return false;
  p++;
  while (*p == ' ') p++;
  if (*p != ',') return *p == 0;
  p++;
  while (*p == ' ') p++;
  if (*p == '"') {
    const char* e = strrchr(p + 1, '"');
    if (!e) return false;
    str.assign(p + 1, (size_t)(e - p - 1));
    p = e + 1;
  } else {
    const char* e = strchr(p, ',');
    str.assign(p, e ? (size_t)(e - p) : strlen(p));
    p = e ? e : p + strlen(p);
  }
  while (*p == ' ') p++;
  if (*p == ',') dcs = atoi(p + 1);
  return true;
}

void cusdText(const std::string& raw, int dcs, bool hexMode, std::string& out) {
  out.clear();
  // 3GPP 23.038 CBS coding: 0x11 = UCS2 with language, 01xx10xx = general coding, UCS2
  bool ucs2 = dcs == 0x11 || (dcs >= 0x40 && dcs <= 0x7F && (dcs & 0x0C) == 0x08);
  if ((hexMode || ucs2) && !raw.empty()) {
    std::vector<char> buf(raw.size() + 4);  // 4 hex digits -> at most 3 bytes of UTF-8
    if (sms::ucs2HexToUtf8(raw.c_str(), buf.data(), buf.size())) { out = buf.data(); return; }
  }
  for (char c : raw) out += (unsigned char)c < 0x80 ? c : '?';
}

bool validUssdCode(const char* s) {
  size_t n = s ? strlen(s) : 0;
  if (n < 2 || n > 32 || s[n - 1] != '#') return false;
  for (size_t i = 0; i < n; i++)
    if (!isdigit((unsigned char)s[i]) && s[i] != '*' && s[i] != '#' && s[i] != '+') return false;
  return true;
}

const char* ussdRefusal(bool registered, const char* lastFailure) {
  if (registered) return nullptr;
  if (!lastFailure) lastFailure = "";
  if (strstr(lastFailure, "SIM")) return "SIM card not ready";
  if (strstr(lastFailure, "denied")) return "SIM refused by the operator";
  return "no mobile network";
}

bool validUssdReply(const char* s) {
  size_t n = s ? strlen(s) : 0;
  if (n < 1 || n > 64) return false;
  for (size_t i = 0; i < n; i++)
    if (s[i] < 0x20 || s[i] > 0x7E || s[i] == '"') return false;
  return true;
}

}  // namespace phonectl
