#pragma once
// GNSS sky view from NMEA GSV sentences (pure: host test test/sky_host).
//
// Why: AT+CGNSSINFO only reports satellites USED in a fix - with no fix it says nothing.
// GSV lists every satellite in view with its signal strength (C/N0, dB-Hz), which tells
// apart "no sky" (nothing in view), "weak sky" (in view, C/N0 < ~25: indoors, window,
// metal roof, bad antenna placement) and "good sky but no fix yet" (C/N0 >= 30: wait /
// AGNSS). gnss.cpp opens a short NMEA window (GSV only - never a position) and feeds the
// lines here. Only counts and signal levels leave the tracker (health "gnss"), no
// satellite ids, azimuths or elevations.
//
// GSV: $<TT>GSV,<msgs>,<msg>,<in view>,{<prn>,<elev>,<az>,<snr>}x(1..4)[,<signal id>]*<cs>
// TT = GP (GPS), GL (GLONASS), GA (Galileo), GB / BD (BeiDou), GQ (QZSS); snr empty = not
// tracked. The in-view count is per constellation (and per signal band on some receivers).
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

namespace sky {

struct Summary {
  uint8_t inView = 0;      // satellites in view (all constellations)
  uint8_t withSignal = 0;  // of those, tracked with a C/N0 > 0
  uint8_t cn0Max = 0;      // strongest C/N0, dB-Hz
  uint8_t cn0Top4 = 0;     // average of the 4 strongest (the usual reception metric)
  uint8_t gps = 0, glonass = 0, galileo = 0, beidou = 0;  // in view per constellation
  bool valid = false;      // at least one GSV sentence seen
};

enum Sys : uint8_t { GPS, GLO, GAL, BDS, QZS, NSYS };

class Collector {
 public:
  void reset() { *this = Collector(); }

  // One NMEA line (with or without CR/LF). Returns true if it was a valid GSV sentence.
  bool add(const char* line) {
    if (!line || line[0] != '$' || strlen(line) < 10 || strncmp(line + 3, "GSV,", 4) != 0) return false;
    if (!checksumOk(line)) return false;
    int sys = sysOf(line[1], line[2]);
    if (sys < 0) return false;
    char buf[100];
    size_t n = strcspn(line, "*\r\n");
    if (n >= sizeof buf) return false;
    memcpy(buf, line, n);
    buf[n] = 0;
    char* f[24];
    int nf = split(buf, f, 24);
    if (nf < 4) return false;
    int inView = atoi(f[3]);
    if (inView < 0 || inView > 64) return false;
    if (inView > _inView[sys]) _inView[sys] = (uint8_t)inView;  // max over bands / messages
    for (int i = 4; i + 3 < nf; i += 4) {
      if (!*f[i]) continue;
      int prn = atoi(f[i]);
      int snr = *f[i + 3] ? atoi(f[i + 3]) : 0;
      if (prn <= 0 || prn > 400 || snr < 0 || snr > 99) continue;
      remember(sys, prn, (uint8_t)snr);
    }
    _seen = true;
    return true;
  }

  Summary summary() const {
    Summary s;
    s.valid = _seen;
    unsigned total = 0;
    for (int i = 0; i < NSYS; i++) total += _inView[i];
    s.inView = total > 255 ? 255 : (uint8_t)total;
    s.gps = _inView[GPS];
    s.glonass = _inView[GLO];
    s.galileo = _inView[GAL];
    s.beidou = _inView[BDS];
    uint8_t top[4] = {0, 0, 0, 0};
    for (int i = 0; i < _n; i++) {
      uint8_t v = _sat[i].snr;
      if (!v) continue;
      s.withSignal++;
      if (v > s.cn0Max) s.cn0Max = v;
      for (int k = 0; k < 4; k++)
        if (v > top[k]) { for (int j = 3; j > k; j--) top[j] = top[j - 1]; top[k] = v; break; }
    }
    int used = s.withSignal < 4 ? s.withSignal : 4;
    if (used) {
      unsigned sum = 0;
      for (int k = 0; k < used; k++) sum += top[k];
      s.cn0Top4 = (uint8_t)(sum / used);
    }
    return s;
  }

 private:
  struct Sat { uint8_t sys; uint16_t prn; uint8_t snr; };
  Sat _sat[64];
  int _n = 0;
  uint8_t _inView[NSYS] = {0};
  bool _seen = false;

  void remember(int sys, int prn, uint8_t snr) {
    for (int i = 0; i < _n; i++)
      if (_sat[i].sys == sys && _sat[i].prn == prn) {
        if (snr > _sat[i].snr) _sat[i].snr = snr;  // same satellite on another band: best
        return;
      }
    if (_n < 64) _sat[_n++] = {(uint8_t)sys, (uint16_t)prn, snr};
  }

  static int sysOf(char a, char b) {
    if (a == 'G' && b == 'P') return GPS;
    if (a == 'G' && b == 'L') return GLO;
    if (a == 'G' && b == 'A') return GAL;
    if ((a == 'G' && b == 'B') || (a == 'B' && b == 'D')) return BDS;
    if (a == 'G' && b == 'Q') return QZS;
    return -1;  // GN (combined) GSV is not used by receivers; ignore unknown talkers
  }

  static int hexv(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
  }

  static bool checksumOk(const char* line) {
    const char* star = strchr(line, '*');
    if (!star || hexv(star[1]) < 0 || hexv(star[2]) < 0) return false;
    uint8_t cs = 0;
    for (const char* p = line + 1; p < star; p++) cs ^= (uint8_t)*p;
    return cs == (uint8_t)(hexv(star[1]) * 16 + hexv(star[2]));
  }

  static int split(char* s, char** f, int max) {
    int n = 0;
    f[n++] = s;
    for (char* p = s; *p && n < max; p++)
      if (*p == ',') { *p = 0; f[n++] = p + 1; }
    return n;
  }
};

}  // namespace sky
