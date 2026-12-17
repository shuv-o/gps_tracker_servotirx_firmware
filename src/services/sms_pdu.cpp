// SMS PDU decoder (3GPP TS 23.040 / 23.038) - see sms_pdu.h.
#include "services/sms_pdu.h"

#include <stdio.h>
#include <string.h>

#include <vector>

namespace sms {
namespace {

constexpr size_t MAX_PDU = 200;  // SMSC (≤12) + TPDU (≤176) octets

// GSM 7-bit default alphabet -> Unicode (TS 23.038 §6.2.1). 0x1B = escape to the
// extension table (handled separately).
const uint16_t GSM7[128] = {
    '@',    0x00A3, '$',    0x00A5, 0x00E8, 0x00E9, 0x00F9, 0x00EC, 0x00F2, 0x00C7, '\n',   0x00D8, 0x00F8, '\r',   0x00C5, 0x00E5,
    0x0394, '_',    0x03A6, 0x0393, 0x039B, 0x03A9, 0x03A0, 0x03A8, 0x03A3, 0x0398, 0x039E, 0x00A0, 0x00C6, 0x00E6, 0x00DF, 0x00C9,
    ' ',    '!',    '"',    '#',    0x00A4, '%',    '&',    '\'',   '(',    ')',    '*',    '+',    ',',    '-',    '.',    '/',
    '0',    '1',    '2',    '3',    '4',    '5',    '6',    '7',    '8',    '9',    ':',    ';',    '<',    '=',    '>',    '?',
    0x00A1, 'A',    'B',    'C',    'D',    'E',    'F',    'G',    'H',    'I',    'J',    'K',    'L',    'M',    'N',    'O',
    'P',    'Q',    'R',    'S',    'T',    'U',    'V',    'W',    'X',    'Y',    'Z',    0x00C4, 0x00D6, 0x00D1, 0x00DC, 0x00A7,
    0x00BF, 'a',    'b',    'c',    'd',    'e',    'f',    'g',    'h',    'i',    'j',    'k',    'l',    'm',    'n',    'o',
    'p',    'q',    'r',    's',    't',    'u',    'v',    'w',    'x',    'y',    'z',    0x00E4, 0x00F6, 0x00F1, 0x00FC, 0x00E0,
};

uint16_t gsm7Ext(uint8_t c) {
  switch (c) {
    case 0x0A: return '\f';
    case 0x14: return '^';
    case 0x28: return '{';
    case 0x29: return '}';
    case 0x2F: return '\\';
    case 0x3C: return '[';
    case 0x3D: return '~';
    case 0x3E: return ']';
    case 0x40: return '|';
    case 0x65: return 0x20AC;  // €
    default: return ' ';       // unknown extension: TS 23.038 says show as space
  }
}

int hexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

// UTF-8 writer with a hard capacity (always NUL terminated, never splits a code point).
struct Utf8 {
  char* p;
  size_t cap, n = 0;
  bool full = false;
  Utf8(char* buf, size_t c) : p(buf), cap(c) { p[0] = 0; }
  void put(uint32_t cp) {
    char b[4];
    size_t k;
    if (cp < 0x80) { b[0] = (char)cp; k = 1; }
    else if (cp < 0x800) { b[0] = (char)(0xC0 | (cp >> 6)); b[1] = (char)(0x80 | (cp & 0x3F)); k = 2; }
    else if (cp < 0x10000) {
      b[0] = (char)(0xE0 | (cp >> 12)); b[1] = (char)(0x80 | ((cp >> 6) & 0x3F)); b[2] = (char)(0x80 | (cp & 0x3F)); k = 3;
    } else {
      b[0] = (char)(0xF0 | (cp >> 18)); b[1] = (char)(0x80 | ((cp >> 12) & 0x3F));
      b[2] = (char)(0x80 | ((cp >> 6) & 0x3F)); b[3] = (char)(0x80 | (cp & 0x3F)); k = 4;
    }
    if (n + k >= cap) { full = true; return; }
    memcpy(p + n, b, k);
    n += k;
    p[n] = 0;
  }
};

// Unpack `count` 7-bit septets starting at bit 0 of `d` (length len octets).
// Returns false if the data is shorter than the septets claimed.
bool unpack7(const uint8_t* d, size_t len, size_t count, uint8_t* out) {
  if ((count * 7 + 7) / 8 > len) return false;
  for (size_t i = 0; i < count; i++) {
    size_t bit = i * 7, byte = bit / 8, sh = bit % 8;
    unsigned v = d[byte] >> sh;
    if (sh > 1) v |= (unsigned)d[byte + 1] << (8 - sh);
    out[i] = (uint8_t)(v & 0x7F);
  }
  return true;
}

void gsm7ToUtf8(const uint8_t* s, size_t n, Utf8& w) {
  for (size_t i = 0; i < n; i++) {
    if (s[i] == 0x1B) {
      if (i + 1 < n) w.put(gsm7Ext(s[++i]));
    } else {
      w.put(GSM7[s[i] & 0x7F]);
    }
  }
}

// Days since 1970-01-01 of a civil date (H. Hinnant's algorithm).
int64_t daysFromCivil(int y, unsigned m, unsigned d) {
  y -= m <= 2;
  const int era = (y >= 0 ? y : y - 399) / 400;
  const unsigned yoe = (unsigned)(y - era * 400);
  const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return (int64_t)era * 146097 + (int64_t)doe - 719468;
}

int bcd(uint8_t o) { return (o & 0x0F) * 10 + (o >> 4); }  // semi-octets are swapped

// TP-SCTS (7 octets) -> Unix UTC, 0 if a field is out of range.
uint32_t scts(const uint8_t* t) {
  for (int i = 0; i < 6; i++)
    if ((t[i] & 0x0F) > 9 || (t[i] >> 4) > 9) return 0;
  int yy = bcd(t[0]), mo = bcd(t[1]), dd = bcd(t[2]), hh = bcd(t[3]), mi = bcd(t[4]), ss = bcd(t[5]);
  if (mo < 1 || mo > 12 || dd < 1 || dd > 31 || hh > 23 || mi > 59 || ss > 59) return 0;
  // time zone: quarter hours, BCD with swapped nibbles, sign in bit 3 of the first nibble
  int tz = (t[6] & 0x07) * 10 + (t[6] >> 4);
  if (t[6] & 0x08) tz = -tz;
  int64_t local = daysFromCivil(2000 + yy, (unsigned)mo, (unsigned)dd) * 86400 + hh * 3600 + mi * 60 + ss;
  int64_t utc = local - (int64_t)tz * 15 * 60;
  return utc > 0 && utc < 0xFFFFFFFFLL ? (uint32_t)utc : 0;
}

void jsonStr(std::string& o, const char* s) {
  o += '"';
  for (const unsigned char* p = (const unsigned char*)s; *p; p++) {
    if (*p == '"' || *p == '\\') { o += '\\'; o += (char)*p; }
    else if (*p == '\n') o += "\\n";
    else if (*p == '\r') o += "\\r";
    else if (*p == '\t') o += "\\t";
    else if (*p < 0x20) { char b[8]; snprintf(b, sizeof b, "\\u%04x", *p); o += b; }
    else o += (char)*p;  // UTF-8 bytes pass through
  }
  o += '"';
}

}  // namespace

Result decode(const char* hex, Message& m) {
  m = Message();
  uint8_t d[MAX_PDU];
  size_t hl = hex ? strlen(hex) : 0;
  if (hl < 2 || hl % 2 || hl / 2 > sizeof d) { m.err = "bad hex length"; return Result::Bad; }
  size_t n = hl / 2;
  for (size_t i = 0; i < n; i++) {
    int a = hexVal(hex[2 * i]), b = hexVal(hex[2 * i + 1]);
    if (a < 0 || b < 0) { m.err = "not hex"; return Result::Bad; }
    d[i] = (uint8_t)(a << 4 | b);
  }
  size_t p = 1 + d[0];  // skip SMSC information
  if (p >= n) { m.err = "truncated (smsc)"; return Result::Bad; }
  uint8_t fo = d[p++];
  if ((fo & 0x03) != 0) return Result::NotDeliver;  // MTI: 00 = SMS-DELIVER
  bool udhi = fo & 0x40;

  // originating address
  if (p + 2 > n) { m.err = "truncated (oa)"; return Result::Bad; }
  uint8_t digits = d[p++], toa = d[p++];
  size_t oaLen = (digits + 1) / 2;
  if (digits > 20 || p + oaLen > n) { m.err = "bad address"; return Result::Bad; }
  if ((toa & 0x70) == 0x50) {  // alphanumeric, GSM 7-bit packed
    uint8_t sept[24];
    size_t cnt = digits * 4 / 7;
    if (!unpack7(d + p, oaLen, cnt, sept)) { m.err = "bad address"; return Result::Bad; }
    Utf8 w(m.from, sizeof m.from);
    gsm7ToUtf8(sept, cnt, w);
  } else {
    static const char DIG[] = "0123456789*#abc";
    size_t k = 0;
    if ((toa & 0x70) == 0x10) m.from[k++] = '+';
    for (size_t i = 0; i < digits; i++) {
      uint8_t v = i % 2 ? d[p + i / 2] >> 4 : d[p + i / 2] & 0x0F;
      if (v == 0x0F) break;  // filler
      m.from[k++] = DIG[v];
    }
    m.from[k] = 0;
  }
  p += oaLen;

  if (p + 2 + 7 + 1 > n) { m.err = "truncated (header)"; return Result::Bad; }
  p++;  // TP-PID
  uint8_t dcs = d[p++];
  m.sent = scts(d + p);
  p += 7;
  uint8_t udl = d[p++];
  const uint8_t* ud = d + p;
  size_t udBytes = n - p;

  // alphabet (TS 23.038 §4)
  enum { G7, B8, U16 } alpha = G7;
  uint8_t grp = dcs >> 4;
  if (grp <= 0x07) {  // general data coding (0x0-) and automatic deletion (0x4-)
    if (dcs & 0x20) { m.err = "compressed text"; return Result::Bad; }
    uint8_t a = (dcs >> 2) & 0x03;
    alpha = a == 1 ? B8 : a == 2 ? U16 : G7;
  } else if (grp == 0x0E) {
    alpha = U16;  // message waiting, store, UCS-2
  } else if (grp == 0x0F) {
    alpha = (dcs & 0x04) ? B8 : G7;
  }  // 0xC / 0xD: message waiting with GSM 7-bit; 0x8-0xB reserved: treat as GSM 7-bit

  // user data header (concatenation)
  size_t hdrOctets = 0;
  if (udhi) {
    if (udBytes < 1) { m.err = "truncated (udh)"; return Result::Bad; }
    uint8_t udhl = ud[0];
    hdrOctets = (size_t)udhl + 1;
    if (hdrOctets > udBytes) { m.err = "bad udh"; return Result::Bad; }
    for (size_t i = 1; i + 1 < hdrOctets;) {
      uint8_t iei = ud[i], iel = ud[i + 1];
      if (i + 2 + iel > hdrOctets) { m.err = "bad udh"; return Result::Bad; }
      const uint8_t* v = ud + i + 2;
      if (iei == 0x00 && iel == 3) { m.hasPart = true; m.ref = v[0]; m.parts = v[1]; m.seq = v[2]; }
      else if (iei == 0x08 && iel == 4) { m.hasPart = true; m.ref = (uint16_t)(v[0] << 8 | v[1]); m.parts = v[2]; m.seq = v[3]; }
      i += 2 + iel;
    }
    if (m.hasPart && (m.parts == 0 || m.seq == 0 || m.seq > m.parts)) m.hasPart = false;  // invalid IE: ignore
  }

  Utf8 w(m.text, sizeof m.text);
  if (alpha == G7) {
    if (udl > 160) { m.err = "bad length"; return Result::Bad; }
    uint8_t sept[160];
    if (!unpack7(ud, udBytes, udl, sept)) { m.err = "truncated (text)"; return Result::Bad; }
    size_t skip = (hdrOctets * 8 + 6) / 7;  // header + fill bits, in septets
    if (skip > udl) { m.err = "bad udh"; return Result::Bad; }
    gsm7ToUtf8(sept + skip, udl - skip, w);
  } else {
    if (udl > udBytes || udl < hdrOctets) { m.err = "truncated (text)"; return Result::Bad; }
    const uint8_t* t = ud + hdrOctets;
    size_t tl = udl - hdrOctets;
    if (alpha == B8) {
      m.bin = true;
      static const char HX[] = "0123456789ABCDEF";
      size_t k = 0;
      for (size_t i = 0; i < tl && k + 2 < sizeof m.text; i++) { m.text[k++] = HX[t[i] >> 4]; m.text[k++] = HX[t[i] & 0x0F]; }
      m.text[k] = 0;
    } else {
      for (size_t i = 0; i + 1 < tl; i += 2) {
        uint32_t u = (uint32_t)t[i] << 8 | t[i + 1];
        if (u >= 0xD800 && u <= 0xDBFF && i + 3 < tl) {
          uint32_t lo = (uint32_t)t[i + 2] << 8 | t[i + 3];
          if (lo >= 0xDC00 && lo <= 0xDFFF) { w.put(0x10000 + ((u - 0xD800) << 10) + (lo - 0xDC00)); i += 2; continue; }
        }
        w.put(u >= 0xD800 && u <= 0xDFFF ? 0xFFFD : u);  // lone surrogate
      }
    }
  }
  return Result::Ok;
}

void toJson(const Message& m, uint32_t ts, std::string& o) {
  char num[64];
  o.clear();
  snprintf(num, sizeof num, "{\"ts\":%lu,\"sent\":%lu,\"from\":", (unsigned long)ts, (unsigned long)m.sent);
  o += num;
  jsonStr(o, m.from);
  o += ",\"text\":";
  jsonStr(o, m.text);
  if (m.bin) o += ",\"bin\":true";
  if (m.hasPart) {
    snprintf(num, sizeof num, ",\"part\":{\"ref\":%u,\"n\":%u,\"i\":%u}", m.ref, m.parts, m.seq);
    o += num;
  }
  o += '}';
}

void badJson(const char* rawPdu, const char* err, uint32_t ts, std::string& o) {
  char num[32];
  o.clear();
  snprintf(num, sizeof num, "{\"ts\":%lu,\"pdu\":", (unsigned long)ts);
  o += num;
  jsonStr(o, rawPdu ? rawPdu : "");
  o += ",\"err\":";
  jsonStr(o, err ? err : "");
  o += '}';
}

bool parseClip(const char* line, char* out, size_t cap) {
  if (!line || strncmp(line, "+CLIP:", 6) || cap == 0) return false;
  out[0] = 0;
  const char* q = strchr(line, '"');
  if (!q) return true;  // no quoted number: unknown
  const char* e = strchr(q + 1, '"');
  if (!e) return true;
  size_t k = 0;
  // While a USSD session runs the character set is UCS2 (phone.cpp) and the modem prints
  // the number as UCS-2 hex ("002B0038..."): decode it when every unit is 00xx.
  size_t len = (size_t)(e - q - 1);
  bool ucs2 = len >= 8 && len % 4 == 0;
  for (const char* s = q + 1; ucs2 && s < e; s += 4)
    ucs2 = s[0] == '0' && s[1] == '0' && hexVal(s[2]) >= 0 && hexVal(s[3]) >= 0;
  if (ucs2) {
    for (const char* s = q + 1; s < e && k + 1 < cap; s += 4) {
      char c = (char)(hexVal(s[2]) * 16 + hexVal(s[3]));
      if ((c >= '0' && c <= '9') || c == '+' || c == '*' || c == '#') out[k++] = c;
    }
    out[k] = 0;
    return true;
  }
  for (const char* s = q + 1; s < e && k + 1 < cap; s++)
    if ((*s >= '0' && *s <= '9') || *s == '+' || *s == '*' || *s == '#') out[k++] = *s;  // digits only
  out[k] = 0;
  return true;
}

size_t parseIndexList(const char* line, uint16_t* idx, size_t cap) {
  const char* s = line ? strchr(line, '(') : nullptr;
  if (!s) return 0;
  const char* e = strchr(s, ')');
  if (!e) return 0;
  size_t n = 0;
  s++;
  while (s < e && n < cap) {
    while (s < e && (*s == ' ' || *s == ',')) s++;
    if (s >= e || *s < '0' || *s > '9') break;
    unsigned a = 0;
    while (s < e && *s >= '0' && *s <= '9') a = a * 10 + (unsigned)(*s++ - '0');
    unsigned b = a;
    if (s < e && *s == '-') {
      s++;
      b = 0;
      while (s < e && *s >= '0' && *s <= '9') b = b * 10 + (unsigned)(*s++ - '0');
    }
    if (a > 0xFFFF || b > 0xFFFF || b < a || b - a > 255) return n;  // malformed / absurd range
    for (unsigned v = a; v <= b && n < cap; v++) idx[n++] = (uint16_t)v;
  }
  return n;
}

void CallTracker::onRing(uint32_t now) {
  if (!_pending) { _ringAt = now; _haveNumber = false; _number[0] = 0; }
  _pending = true;
}

void CallTracker::onClip(const char* number, uint32_t now) {
  if (!_pending) { _ringAt = now; }
  _pending = true;
  size_t k = 0;
  for (const char* s = number ? number : ""; *s && k + 1 < sizeof _number; s++) _number[k++] = *s;
  _number[k] = 0;
  _haveNumber = true;
}

bool CallTracker::hangupDue(uint32_t now) const {
  return _pending && (_haveNumber || now - _ringAt >= CLIP_WAIT_MS);
}

bool CallTracker::finish(uint32_t now, char* number, size_t cap) {
  bool isNew = !_haveLast || now - _lastEnd > MERGE_MS;
  if (cap) {
    size_t k = 0;
    for (; _number[k] && k + 1 < cap; k++) number[k] = _number[k];
    number[k] = 0;
  }
  _pending = false;
  _haveNumber = false;
  _number[0] = 0;
  _haveLast = true;
  _lastEnd = now;
  return isNew;
}

// ---------------------------------------------------------------- outgoing (SMS-SUBMIT)
namespace {

// UTF-8 -> code points (invalid sequences become U+FFFD). Returns the count (<= cap).
size_t utf8Decode(const char* s, uint32_t* cp, size_t cap) {
  size_t n = 0;
  const unsigned char* p = (const unsigned char*)s;
  while (*p && n < cap) {
    uint32_t c = *p;
    int extra = c < 0x80 ? 0 : (c & 0xE0) == 0xC0 ? 1 : (c & 0xF0) == 0xE0 ? 2 : (c & 0xF8) == 0xF0 ? 3 : -1;
    if (extra < 0) { cp[n++] = 0xFFFD; p++; continue; }
    if (extra) c &= (0x3F >> extra);
    p++;
    bool ok = true;
    for (int i = 0; i < extra; i++) {
      if ((*p & 0xC0) != 0x80) { ok = false; break; }
      c = (c << 6) | (*p++ & 0x3F);
    }
    if (!ok || c > 0x10FFFF || (c >= 0xD800 && c <= 0xDFFF)) c = 0xFFFD;
    cp[n++] = c;
  }
  return n;
}

// Code point -> GSM 7-bit septets (1, or 2 with the 0x1B escape). 0 = not in the alphabet.
int toGsm7(uint32_t c, uint8_t* out) {
  if (c == '\f') { out[0] = 0x1B; out[1] = 0x0A; return 2; }
  for (int i = 0; i < 128; i++)
    if (GSM7[i] == c && i != 0x1B) { out[0] = (uint8_t)i; return 1; }
  static const uint8_t EXT[] = {0x14, 0x28, 0x29, 0x2F, 0x3C, 0x3D, 0x3E, 0x40, 0x65};
  for (uint8_t e : EXT)
    if (gsm7Ext(e) == c) { out[0] = 0x1B; out[1] = e; return 2; }
  return 0;
}

void hexByte(std::string& o, uint8_t b) {
  static const char H[] = "0123456789ABCDEF";
  o += H[b >> 4];
  o += H[b & 15];
}

// Pack septets into octets, the first septet starting at bit `fill` (UDH alignment).
void pack7(const uint8_t* s, size_t n, unsigned fill, std::string& o) {
  uint32_t acc = 0;
  unsigned bits = fill;
  for (size_t i = 0; i < n; i++) {
    acc |= (uint32_t)(s[i] & 0x7F) << bits;
    bits += 7;
    while (bits >= 8) { hexByte(o, (uint8_t)acc); acc >>= 8; bits -= 8; }
  }
  if (bits) hexByte(o, (uint8_t)acc);
}

}  // namespace

size_t encodeSubmit(const char* number, const char* text, uint8_t ref, Submit* out, size_t maxParts,
                    const char** err) {
  const char* dummy;
  if (!err) err = &dummy;
  *err = "";
  if (!number || !text || !out || maxParts == 0) { *err = "bad args"; return 0; }
  // destination: optional '+', 3..20 digits
  const char* d = number[0] == '+' ? number + 1 : number;
  size_t nd = strlen(d);
  if (nd < 3 || nd > 20) { *err = "bad number"; return 0; }
  for (size_t i = 0; i < nd; i++)
    if (d[i] < '0' || d[i] > '9') { *err = "bad number"; return 0; }

  // heap, bounded (the cellular task stack cannot hold ~6 KB of scratch)
  static constexpr size_t MAXCP = 640;
  std::vector<uint32_t> cpv(MAXCP);
  uint32_t* cp = cpv.data();
  size_t ncp = utf8Decode(text, cp, MAXCP);
  if (ncp == 0) { *err = "empty text"; return 0; }
  if (text[0] && ncp == MAXCP) { *err = "text too long"; return 0; }

  // GSM 7-bit if every character fits, else UCS-2.
  std::vector<uint8_t> septv(MAXCP * 2);
  uint8_t* sept = septv.data();
  size_t ns = 0;
  bool gsm = true;
  for (size_t i = 0; i < ncp && gsm; i++) {
    uint8_t b[2];
    int k = toGsm7(cp[i], b);
    if (!k) gsm = false;
    for (int j = 0; j < k; j++) sept[ns++] = b[j];
  }
  std::vector<uint16_t> unitsv(gsm ? 0 : MAXCP * 2);
  uint16_t* units = unitsv.data();
  size_t nu = 0;
  if (!gsm)
    for (size_t i = 0; i < ncp; i++) {
      uint32_t c = cp[i];
      if (c >= 0x10000) {
        c -= 0x10000;
        units[nu++] = (uint16_t)(0xD800 | (c >> 10));
        units[nu++] = (uint16_t)(0xDC00 | (c & 0x3FF));
      } else {
        units[nu++] = (uint16_t)c;
      }
    }

  // Split into parts: single 160 septets / 70 units, concatenated 153 / 67 per part, never
  // splitting an escape pair or a surrogate pair.
  size_t start[8], len[8], parts = 0;
  size_t total = gsm ? ns : nu, single = gsm ? 160 : 70, per = gsm ? 153 : 67;
  if (total <= single) {
    start[0] = 0; len[0] = total; parts = 1;
  } else {
    size_t pos = 0;
    while (pos < total) {
      if (parts >= maxParts || parts >= 8) { *err = "text too long"; return 0; }
      size_t l = total - pos < per ? total - pos : per;
      if (pos + l < total) {
        if (gsm && sept[pos + l - 1] == 0x1B) l--;
        if (!gsm && (units[pos + l - 1] & 0xFC00) == 0xD800) l--;
      }
      start[parts] = pos; len[parts] = l; parts++;
      pos += l;
    }
  }
  if (parts > maxParts) { *err = "text too long"; return 0; }

  for (size_t p = 0; p < parts; p++) {
    std::string& o = out[p].hex;
    o = "00";  // SMSC: use the one stored on the SIM
    std::string t;
    bool udh = parts > 1;
    hexByte(t, (uint8_t)(0x01 | (udh ? 0x40 : 0)));  // SMS-SUBMIT, no validity period
    hexByte(t, 0x00);                                // TP-MR (the modem assigns it)
    hexByte(t, (uint8_t)nd);
    hexByte(t, number[0] == '+' ? 0x91 : 0x81);
    for (size_t i = 0; i < nd; i += 2) {
      uint8_t lo = (uint8_t)(d[i] - '0'), hi = i + 1 < nd ? (uint8_t)(d[i + 1] - '0') : 0x0F;
      hexByte(t, (uint8_t)(hi << 4 | lo));
    }
    hexByte(t, 0x00);              // TP-PID
    hexByte(t, gsm ? 0x00 : 0x08);  // TP-DCS
    std::string ud;
    if (udh) {
      hexByte(ud, 0x05); hexByte(ud, 0x00); hexByte(ud, 0x03);
      hexByte(ud, ref); hexByte(ud, (uint8_t)parts); hexByte(ud, (uint8_t)(p + 1));
    }
    if (gsm) {
      // 6 header octets = 48 bits -> 1 fill bit, the text starts at septet 7
      hexByte(t, (uint8_t)(len[p] + (udh ? 7 : 0)));
      std::string packed;
      pack7(sept + start[p], len[p], udh ? 1 : 0, packed);  // after the header: 1 fill bit
      t += ud;
      t += packed;
    } else {
      hexByte(t, (uint8_t)(len[p] * 2 + (udh ? 6 : 0)));
      t += ud;
      for (size_t i = 0; i < len[p]; i++) { hexByte(t, (uint8_t)(units[start[p] + i] >> 8)); hexByte(t, (uint8_t)units[start[p] + i]); }
    }
    out[p].tpduLen = (unsigned)(t.size() / 2);
    o += t;
  }
  return parts;
}

bool ucs2HexToUtf8(const char* hex, char* out, size_t cap) {
  if (!hex || !out || cap == 0) return false;
  Utf8 w(out, cap);
  size_t n = strlen(hex);
  if (n % 4) return false;
  for (size_t i = 0; i < n; i++)
    if (hexVal(hex[i]) < 0) return false;
  for (size_t i = 0; i < n; i += 4) {
    uint32_t u = (uint32_t)(hexVal(hex[i]) << 12 | hexVal(hex[i + 1]) << 8 | hexVal(hex[i + 2]) << 4 | hexVal(hex[i + 3]));
    if ((u & 0xFC00) == 0xD800 && i + 8 <= n) {
      uint32_t l = (uint32_t)(hexVal(hex[i + 4]) << 12 | hexVal(hex[i + 5]) << 8 | hexVal(hex[i + 6]) << 4 | hexVal(hex[i + 7]));
      if ((l & 0xFC00) == 0xDC00) { w.put(0x10000 + ((u - 0xD800) << 10) + (l - 0xDC00)); i += 4; continue; }
    }
    if ((u & 0xF800) == 0xD800) u = 0xFFFD;  // lone surrogate
    if (u == '\r') continue;                 // menus use CR LF: keep LF only
    w.put(u);
  }
  return !w.full;
}

bool utf8ToUcs2Hex(const char* text, std::string& out) {
  out.clear();
  uint32_t cp[200];
  size_t n = utf8Decode(text ? text : "", cp, 200);
  if (text && strlen(text) && n == 200) return false;
  for (size_t i = 0; i < n; i++) {
    uint32_t c = cp[i];
    if (c >= 0x10000) {
      c -= 0x10000;
      uint16_t hi = (uint16_t)(0xD800 | (c >> 10)), lo = (uint16_t)(0xDC00 | (c & 0x3FF));
      hexByte(out, (uint8_t)(hi >> 8)); hexByte(out, (uint8_t)hi); hexByte(out, (uint8_t)(lo >> 8)); hexByte(out, (uint8_t)lo);
    } else {
      hexByte(out, (uint8_t)(c >> 8)); hexByte(out, (uint8_t)c);
    }
  }
  return true;
}

}  // namespace sms
