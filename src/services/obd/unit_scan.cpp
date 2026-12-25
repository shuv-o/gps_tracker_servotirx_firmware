// Fault codes of all control units - see unit_scan.h for the rules (DIAGNOSTICS.md §1b).
#include "services/obd/unit_scan.h"

#include <ArduinoJson.h>
#include <stdio.h>
#include <string.h>

#include "services/obd/diag_engine.h"

namespace unitscan {

bool decodeCodes(const uint8_t* r, int n, std::vector<Code>& out, size_t max, bool* more) {
  if (n < 3 || r[0] != 0x59 || r[1] != 0x02) return false;
  int i = 3;
  for (; i + 4 <= n; i += 4) {
    if (!(r[i + 3] & WANTED)) continue;  // some units ignore the mask and list everything
    if (!r[i] && !r[i + 1] && !r[i + 2]) continue;  // padding
    if (out.size() >= max) {
      if (more) *more = true;
      break;
    }
    Code c;
    char five[6];
    diag::dtcCode(r[i], r[i + 1], five);
    snprintf(c.c, sizeof c.c, "%s-%02X", five, r[i + 2]);
    c.status = r[i + 3];
    out.push_back(c);
  }
  return true;
}

std::string decodeName(const uint8_t* r, int n) {
  std::string s;
  if (n < 4 || r[0] != 0x62) return s;
  for (int i = 3; i < n && s.size() < MAX_NAME; i++) {
    if (r[i] == 0x00 || r[i] == 0xFF) continue;  // padding
    if (r[i] < 0x20 || r[i] > 0x7E) return "";   // a number, not a text
    s += (char)r[i];
  }
  while (!s.empty() && s.back() == ' ') s.pop_back();
  size_t lead = s.find_first_not_of(' ');
  return lead == std::string::npos ? "" : s.substr(lead);
}

namespace {

// The unit's own name, else its part number, else its software: the first it tells.
std::string nameOf(const Hooks& h, uint32_t tx, uint32_t rx, uint8_t* buf, size_t cap) {
  static const uint8_t IDS[3] = {0x97, 0x87, 0x81};
  for (uint8_t id : IDS) {
    if (h.stop()) return "";
    const uint8_t q[3] = {0x22, 0xF1, id};
    uint32_t from = 0;
    uint8_t nrc = 0;
    int k = h.ask(tx, rx, q, 3, buf, cap, 200, &from, &nrc);
    if (k == R_NEGATIVE && nrc == 0x11) return "";  // it does not know the service at all
    if (k < 0) continue;
    std::string s = decodeName(buf, k);
    if (!s.empty()) return s;
  }
  return "";
}

}  // namespace

void run(bool ext, uint16_t kbps, const Heard& heard, const Hooks& h, Report& r) {
  char p[16];
  snprintf(p, sizeof p, "CAN%s/%u", ext ? "29" : "11", (unsigned)kbps);
  r.proto = p;
  r.ext = ext;
  const uint32_t t0 = h.nowMs();
  uint8_t buf[256];
  int nCodes = 0, txFails = 0;
  Heard answers;  // ids that answered us: never used as an address to ask
  const int first = ext ? 0x00 : 0x700, last = ext ? 0xFF : 0x7F7;
  for (int a = first; a <= last; a++) {
    uint32_t tx, rx;
    if (ext) {
      if (a == 0xF1) continue;  // that is us
      tx = 0x18DA00F1u | ((uint32_t)a << 8);
      rx = 0x18DAF100u | (uint32_t)a;
    } else {
      if ((a & 8) || heard.has(a) || answers.has(a)) continue;  // answers, 7DF (broadcast), in use
      tx = (uint32_t)a;
      rx = 0;
    }
    if (const char* why = h.stop()) {
      r.error = why;
      return;
    }
    if (h.nowMs() - t0 > BUDGET_MS) {
      r.error = "timeout: report incomplete";
      return;
    }
    if ((int)r.units.size() >= MAX_UNITS) {
      r.error = "too many units";
      return;
    }
    const uint8_t q[3] = {0x19, 0x02, WANTED};
    uint32_t from = 0;
    uint8_t nrc = 0;
    int k = h.ask(tx, rx, q, 3, buf, sizeof buf, WAIT_MS, &from, &nrc);
    r.asked++;
    if (k == R_TX_FAIL) {
      if (++txFails >= 3) {
        r.error = "bus fault";
        return;
      }
      continue;
    }
    txFails = 0;
    if (k <= 0 && k != R_NEGATIVE) continue;  // nobody there
    if (!from || heard.has(from)) continue;   // the car's own message looked like an answer
    bool known = false;
    for (auto& u : r.units) known |= u.addr == from;
    if (known) continue;  // one unit behind two addresses, or a late answer
    if (!ext) answers.add(from);
    Unit u;
    u.addr = from;
    u.nrc = nrc;
    if (k > 0) {
      size_t room = (size_t)(MAX_CODES_ALL - nCodes);
      u.read = decodeCodes(buf, k, u.codes, room < (size_t)MAX_CODES ? room : (size_t)MAX_CODES, &u.more);
      if (!u.read) continue;
      if (k >= (int)sizeof buf) u.more = true;  // longer than our buffer
      nCodes += (int)u.codes.size();
    }
    u.name = nameOf(h, tx, from, buf, sizeof buf);
    r.units.push_back(std::move(u));
  }
  r.done = true;
}

std::string toJson(const Report& r) {
  JsonDocument d;
  d["ts"] = r.ts;
  d["req"] = r.req;
  if (!r.proto.empty()) d["proto"] = r.proto;
  d["asked"] = r.asked;
  d["done"] = r.done;
  JsonArray us = d["units"].to<JsonArray>();
  for (auto& u : r.units) {
    JsonObject o = us.add<JsonObject>();
    o["addr"] = diag::ecuName(r.ext, u.addr);
    if (!u.name.empty()) o["name"] = u.name;
    o["st"] = u.read ? "ok" : "refused";
    if (!u.read) {
      char h[8];
      snprintf(h, sizeof h, "0x%02X", u.nrc);
      o["nrc"] = std::string(h);
      continue;
    }
    JsonArray cs = o["codes"].to<JsonArray>();
    for (auto& c : u.codes) {
      JsonObject x = cs.add<JsonObject>();
      x["c"] = std::string(c.c);
      x["s"] = c.status;
    }
    if (u.more) o["more"] = true;
  }
  JsonArray er = d["errors"].to<JsonArray>();
  if (!r.error.empty()) er.add(r.error);
  std::string out;
  serializeJson(d, out);
  return out;
}

}  // namespace unitscan
