#include "services/gnss.h"
#include <Preferences.h>
#include <math.h>
#include <freertos/semphr.h>
#include "core/clock.h"
#include "core/config.h"
#include "core/counters.h"
#include "services/gnss_aid.h"
#include "services/gnss_filter.h"
#include "services/gnss_fresh.h"
#include "core/deadline.h"
#include "core/log.h"
#include "core/privacy.h"
#include "core/supervisor.h"
#include "core/msgbus.h"
#include "services/gnss_sky.h"
#include "services/netloc.h"
#include "services/obd/obd.h"
#include "services/power.h"
#include "services/wifiloc.h"

namespace gnss {

static const char* TAG = "GNSS";
static SemaphoreHandle_t s_mtx;
static LocInfo s_loc{};
static uint32_t s_locMs = 0;          // millis of the reported position
static uint32_t s_lastFixMs = 0;      // millis of the last live GNSS fix
static uint32_t s_engineStartMs = 0;
static bool s_engineOn = false;
static FixHold s_hold;                // has a fix; one bad record is not a loss (gnss_fresh.h)
static uint8_t s_errStreak = 0;
static uint32_t s_nextPollMs = 0;
static uint32_t s_lastLbsMs = 0;
static Aid s_aid;                     // when to download assistance data / cold start (gnss_aid.h)
static MoveCheck s_move;              // speed of a standing vehicle is jitter (gnss_filter.h)
static KeepPlace s_keep;              // the last satellite position against estimates (gnss_aid.h)
static PlaceHold s_place;            // one place while it stands (gnss_filter.h)
static FixFilter s_filter;            // jumps and weak fixes wait (gnss_filter.h)
static AntennaWatch s_antenna;        // a long drive without one satellite
static volatile bool s_antFault = false;
static bool s_lbsUnsupported = false;
static bool s_lastFromNet = false;    // src Last holds a dropped network position, not a GNSS point
static double s_prevLat = 0, s_prevLon = 0;
static bool s_havePrev = false;
static double s_odoSaved = 0;
static uint32_t s_lastPersistMs = 0;

// Time without a fix and the last cold start, kept over a restart of the tracker: the receiver in
// the modem runs on, and a stuck one must not get its waiting time again (1.8.9, gnss_aid.h).
struct KeptAid { uint32_t magic; Aid::Kept k; uint32_t check; };
RTC_NOINIT_ATTR static KeptAid s_kept;
static const uint32_t KEPT_MAGIC = 0x6A1D0189;
static uint32_t keptCheck(const Aid::Kept& k) { return KEPT_MAGIC ^ k.noFixS ^ (k.droveMs * 31) ^ (k.coldAgoS * 131); }
// The last satellite position and the way since then, over a restart (the nightly one): a parked car
// in a garage must not lose its place. Gone without power.
struct KeptPlace { uint32_t magic; double lat, lon; uint32_t epoch; KeepPlace::Kept k; uint32_t check; };
RTC_NOINIT_ATTR static KeptPlace s_keptPlace;
static const uint32_t KEPT_PLACE_MAGIC = 0x6A1D0191;
static uint32_t placeCheck(const KeptPlace& p) {
  uint32_t h = KEPT_PLACE_MAGIC;
  const auto add = [&h](const void* d, size_t n) {
    for (const uint8_t* b = (const uint8_t*)d; n--; b++) h = (h ^ *b) * 16777619u;
  };
  add(&p.lat, sizeof p.lat);
  add(&p.lon, sizeof p.lon);
  add(&p.epoch, sizeof p.epoch);
  add(&p.k.acc, sizeof p.k.acc);
  add(&p.k.way, sizeof p.k.way);
  const uint8_t flags = (p.k.have ? 1 : 0) | (uint8_t)(p.k.knows << 1);
  add(&flags, 1);
  return h;
}
static uint32_t s_carryS = 0;         // seconds without a fix before this start

// Why there is no position (health "why", 1.8.9): the receiver has none, it is too inaccurate
// (HDOP), or its time stands still.
static const char* volatile s_why = nullptr;
static volatile float s_whyHdop = 0;

static uint32_t noFixS(uint32_t now) {
  return s_lastFixMs ? (now - s_lastFixMs) / 1000 : (now - s_engineStartMs) / 1000 + s_carryS;
}

struct Lock {
  Lock() { xSemaphoreTake(s_mtx, portMAX_DELAY); }
  ~Lock() { xSemaphoreGive(s_mtx); }
};

const char* srcName(LocSrc s) {
  switch (s) {
    case LocSrc::Gnss: return "gnss";
    case LocSrc::Lbs:  return "lbs";
    case LocSrc::Last: return "last";
    case LocSrc::Net:  return "net";
    default:           return "none";
  }
}

static double haversineKm(double la1, double lo1, double la2, double lo2) {
  const double R = 6371.0088, d2r = M_PI / 180.0;
  double dla = (la2 - la1) * d2r, dlo = (lo2 - lo1) * d2r;
  double a = sin(dla / 2) * sin(dla / 2) + cos(la1 * d2r) * cos(la2 * d2r) * sin(dlo / 2) * sin(dlo / 2);
  return 2 * R * atan2(sqrt(a), sqrt(1 - a));
}

static void persist(bool force) {
  if (!force && millis() - s_lastPersistMs < 300000UL) return;  // flash wear: max every 5 min
  if (!s_loc.valid || s_loc.src != LocSrc::Gnss) return;
  s_lastPersistMs = millis();
  Preferences nv;
  nv.begin("loc", false);
  nv.putDouble("lat", s_loc.lat);
  nv.putDouble("lon", s_loc.lon);
  nv.putFloat("alt", s_loc.alt);
  nv.putUInt("ts", s_loc.fixEpoch);
  nv.putDouble("odo", s_loc.odometerKm);
  nv.end();
  s_odoSaved = s_loc.odometerKm;
}

void begin() {
  s_mtx = xSemaphoreCreateMutex();
  wifiloc::begin();
  Preferences nv;
  nv.begin("loc", true);
  if (nv.isKey("lat")) {
    s_loc.lat = nv.getDouble("lat", 0);
    s_loc.lon = nv.getDouble("lon", 0);
    s_loc.alt = nv.getFloat("alt", 0);
    s_loc.fixEpoch = nv.getUInt("ts", 0);
    s_loc.valid = true;
    s_loc.src = LocSrc::Last;
  }
  s_loc.odometerKm = s_odoSaved = nv.getDouble("odo", 0);
  // first the flags: after a power loss this memory holds anything
  if (s_loc.valid && s_keptPlace.magic == KEPT_PLACE_MAGIC && s_keptPlace.check == placeCheck(s_keptPlace) && s_keptPlace.k.have) {
    s_loc.lat = s_keptPlace.lat;  // newer than the flash, which is written every 5 min
    s_loc.lon = s_keptPlace.lon;
    s_loc.fixEpoch = s_keptPlace.epoch;
    s_keep.restore(s_keptPlace.k);
  }
  s_keptPlace.magic = 0;
  nv.end();
  s_locMs = millis();
  if (s_loc.valid && privacy::active()) LOGI(TAG, "last known position restored %s", privacy::REDACTED);
  else if (s_loc.valid) LOGI(TAG, "last known position %.6f,%.6f", s_loc.lat, s_loc.lon);
}

static double nmeaToDeg(double v, double limit) {
  if (fabs(v) > limit) {  // ddmm.mmmm format
    int deg = (int)(v / 100);
    return deg + (v - deg * 100.0) / 60.0;
  }
  return v;
}

// +CGNSSINFO: <mode>,<SVs...>,<lat>,<N/S>,<lon>,<E/W>,<date ddmmyy>,<utc hhmmss.s>,<alt>,<speed kn>,<course>,<PDOP>,<HDOP>,<VDOP>
static bool parseInfo(const char* v, LocInfo& f) {
  char tmp[200];
  strlcpy(tmp, v, sizeof tmp);
  char* tok[28];
  int n = 0;
  for (char* p = tmp; n < 28;) {
    tok[n++] = p;
    char* c = strchr(p, ',');
    if (!c) break;
    *c = 0;
    p = c + 1;
  }
  int ns = -1;
  for (int i = 2; i < n; i++)
    if (!strcmp(tok[i], "N") || !strcmp(tok[i], "S")) { ns = i; break; }
  if (ns < 2 || !*tok[ns - 1] || ns + 10 >= n) return false;
  f.fixMode = atoi(tok[0]);
  int sv = 0;
  for (int i = 1; i < ns - 1; i++) sv += atoi(tok[i]);
  f.sats = sv;
  f.lat = nmeaToDeg(atof(tok[ns - 1]), 90.0) * (tok[ns][0] == 'S' ? -1 : 1);
  f.lon = nmeaToDeg(atof(tok[ns + 1]), 180.0) * (tok[ns + 2][0] == 'W' ? -1 : 1);
  const char* date = tok[ns + 3];
  const char* utc = tok[ns + 4];
  f.alt = atof(tok[ns + 5]);
  f.speedKmh = atof(tok[ns + 6]) * 1.852f;
  f.course = atof(tok[ns + 7]);
  f.hdop = atof(tok[ns + 9]);
  f.fixEpoch = 0;
  if (strlen(date) >= 6 && strlen(utc) >= 6) {
    auto two = [](const char* s) { return (s[0] - '0') * 10 + (s[1] - '0'); };
    f.fixEpoch = clockx::fromYmdHms(2000 + two(date + 4), two(date + 2), two(date), two(utc), two(utc + 2), two(utc + 4));
  }
  return f.lat != 0 || f.lon != 0;
}

// Active antennas need DC on the RF line. Boards of 2026-12 feed RF2 through a bias-T from their
// own 3.3 V regulator, switched by GNSS_PWRCTL: on with the engine, VAUX is not connected there.
// The commands stay for a board that uses VAUX; "ant" says what is configured, not that the
// antenna works - see AntennaWatch.
static bool s_antBias = false;
static void applyAntenna(AtChannel& at) {
  const Config& c = cfg();
  if (c.gnss_ant_active) {
    at.cmd(3000, nullptr, "AT+CVAUXV=%ld", (long)c.gnss_ant_mv);
    s_antBias = at.cmd(3000, nullptr, "AT+CVAUXS=1") == At::OK;
    LOGI(TAG, "active antenna: VAUX %ld mV %s", (long)c.gnss_ant_mv, s_antBias ? "on" : "FAILED");
  } else {
    at.cmd(3000, nullptr, "AT+CVAUXS=0");
    s_antBias = false;
  }
}

// ---- sky view (satellites in view + C/N0, services/gnss_sky.h) ------------------------
static sky::Collector s_skyCol;
static volatile bool s_skyCollecting = false;
static sky::Summary s_sky;      // last sample (under s_mtx)
static uint32_t s_skyMs = 0;    // when it was taken (0 = never)
// A7672: NMEA starts ~4-5 s after AT+CGNSSTST=1 (measured), then 1 Hz. Wait for the first
// GSV, then 1.2 s more for the rest of that cycle (all constellations / messages).
static const uint32_t SKY_START_MAX_MS = 8000;
static const uint32_t SKY_AFTER_FIRST_MS = 1200;
static const uint32_t SKY_NOFIX_MS = 30000;   // no fix: every 30 s (the interesting case)
static const uint32_t SKY_DRIVE_MS = 60000;   // no fix while driving: it holds up the search result ~6 s
static const uint32_t SKY_FIX_MS = 300000;    // with a fix: every 5 min

void onNmea(const char* line) {
  if (s_skyCollecting) s_skyCol.add(line);  // GSV only; anything else is ignored
}

// NMEA to the AT port, GSV sentences only: the window below must never carry a position
// (GGA / RMC / GLL stay off). Output only flows while AT+CGNSSTST=1.
static void configureNmea(AtChannel& at) {
  at.cmd(3000, nullptr, "AT+CGNSSPORTSWITCH=0,1");
  at.cmd(3000, nullptr, "AT+CGNSSNMEA=0,0,0,1,0,0,0,0");
}

bool sampleSky(AtChannel& at) {
  if (!s_engineOn) return false;
  static bool nmeaSet = false;  // engine found already on (ESP32 reboot): ensureEngine skipped it
  if (!nmeaSet) { configureNmea(at); nmeaSet = true; }
  s_skyCol.reset();
  s_skyCollecting = true;
  bool ok = at.cmd(3000, nullptr, "AT+CGNSSTST=1") == At::OK;
  if (ok) {
    // waitLine for a line that never comes pumps the NMEA URCs into onNmea in 100 ms steps
    const uint32_t t0 = millis();
    uint32_t firstMs = 0;
    while (millis() - t0 < SKY_START_MAX_MS + SKY_AFTER_FIRST_MS) {
      at.waitLine("\x01", 100);
      sup::feed();
      if (!firstMs && s_skyCol.summary().valid) firstMs = millis();
      if (firstMs && millis() - firstMs >= SKY_AFTER_FIRST_MS) break;
      if (!firstMs && millis() - t0 >= SKY_START_MAX_MS) break;
    }
  }
  s_skyCollecting = false;
  at.cmd(3000, nullptr, "AT+CGNSSTST=0");
  if (!ok) return false;
  sky::Summary s = s_skyCol.summary();
  {
    Lock l;
    s_sky = s;
    s_skyMs = millis();
  }
  LOGD(TAG, "sky: %u in view, %u with signal, C/N0 max %u top-4 %u", s.inView, s.withSignal, s.cn0Max, s.cn0Top4);
  return s.valid;
}

static bool ensureEngine(AtChannel& at) {
  if (s_engineOn) return true;
  static bool booted = false;
  const bool first = !booted;
  booted = true;
  AtResp r;
  char v[16];
  if (at.cmd(3000, &r, "AT+CGNSSPWR?") == At::OK && r.get("+CGNSSPWR:", v, sizeof v) && atoi(v) == 1) {
    s_engineOn = true;
    if (first && s_kept.magic == KEPT_MAGIC && s_kept.check == keptCheck(s_kept.k)) {
      s_aid.restore(millis(), s_kept.k);
      s_carryS = s_kept.k.noFixS;  // it ran on while the tracker restarted
    }
  } else {
    char urc[48];
    At res = at.cmdUrc(20000, "+CGNSSPWR: READY", urc, sizeof urc, nullptr, "AT+CGNSSPWR=1");
    s_engineOn = res == At::OK || (res == At::TIMEOUT && at.cmd(3000, &r, "AT+CGNSSPWR?") == At::OK &&
                                   r.get("+CGNSSPWR:", v, sizeof v) && atoi(v) == 1);
  }
  if (s_engineOn) {
    s_engineStartMs = millis();
    s_hold.reset();
    applyAntenna(at);
    configureNmea(at);
    if (cfg().gnss_mode > 0) at.cmd(3000, nullptr, "AT+CGNSSMODE=%ld", (long)cfg().gnss_mode);
    LOGI(TAG, "engine on");
  } else {
    LOGW(TAG, "engine power-on failed: %s", at.lastError());
  }
  return s_engineOn;
}

static FixTime s_fixTime;                 // is the record live? (gnss_fresh.h)
static uint32_t s_lastStaleRestartMs = 0;  // last restart because the record was frozen

bool restart(AtChannel& at, const char* how) {
  CNT_INC(gnss_restarts);
  bool ok;
  if (!strcmp(how, "cold")) { ok = at.cmd(5000, nullptr, "AT+CGPSCOLD") == At::OK; if (ok) s_aid.coldStarted(millis()); }
  else if (!strcmp(how, "warm")) ok = at.cmd(5000, nullptr, "AT+CGPSWARM") == At::OK;
  else if (!strcmp(how, "hot")) ok = at.cmd(5000, nullptr, "AT+CGPSHOT") == At::OK;
  else {
    at.cmd(5000, nullptr, "AT+CGNSSPWR=0");
    s_engineOn = false;
    ok = ensureEngine(at);
  }
  s_engineStartMs = millis();
  s_carryS = 0;
  s_hold.reset();
  LOGI(TAG, "%s start -> %s", how, ok ? "ok" : at.lastError());
  return ok;
}

// AGPS: download assistance data (ephemeris/almanac) over the data connection so the next
// fix takes seconds instead of minutes. A76XX AT Command Manual §24.2.15: "AT+CAGPS" ->
// OK, then URC "+AGPS: success." or "+AGPS: <error code>." (101..107). Requires the GNSS
// engine on and mobile data. It does NOT give a position by itself - without sky view
// (basement) only LBS helps. Legacy configs that still hold "AT+CAGNSS" (wrong command for
// A76XX) are mapped to AT+CAGPS.
bool requestAgnss(AtChannel& at) {
  const char* cmd = cfg().agnss_cmd;
  if (strcmp(cmd, "AT+CAGPS")) cmd = "AT+CAGPS";  // nothing else: a setting must not run AT commands
  char urc[64] = "";
  At res = at.cmdUrc(30000, "+AGPS:", urc, sizeof urc, nullptr, "%s", cmd);
  bool ok = res == At::OK && strstr(urc, "success");
  if (ok) { CNT_INC(agnss_ok); Lock l; s_loc.assisted = true; }
  else CNT_INC(agnss_fail);
  s_aid.downloaded(millis(), ok);
  LOGI(TAG, "AGPS %s %s", ok ? "ok" : "failed", ok ? "" : (urc[0] ? urc : at.lastError()));
  return ok;
}

// Cell-tower location (SIMCom LBS, A76XX LBS Application Note V1.03 §2.2.1):
// AT+CLBS=1 -> OK, then URC "+CLBS: <ret>[,<lat>,<lon>,<acc>]" within ~9 s; ret 0 = success,
// others = server/network errors (logged as a number - never the position, it is E2EE-class).
// Uses the modem's own data connection; the LBS server sees the cell IDs (unavoidable),
// the position itself is sealed into e2e/loc like a GNSS fix.
// Best-position rule: a GNSS fix younger than LBS_KEEP_GNSS_S (e.g. taken just before the
// car drove into a basement) is more accurate than a cell estimate - keep it ("last").
// Not while the car drives and is out of the estimate's circle (Aid::keepLast, 1.8.1).
static bool driving() {
  bool ok;
  const float kmh = obd::speedKmh(&ok);
  return ok && kmh >= cfg().move_kmh;
}

// Does the last position stay although there is an estimate? Caller holds the lock, src = Last.
static bool keepLast(uint32_t gnssAgeS, double distM, double accM) {
  return !s_lastFromNet && s_keep.kept().have ? s_keep.keep(millis(), KeepPlace::Tower, distM, accM, gnssAgeS)
                                              : Aid::keepLast(gnssAgeS, driving(), distM, accM);
}

int requestLbs(AtChannel& at) {
  s_lastLbsMs = millis();
  if (s_lbsUnsupported) return -1;
  char urc[96] = "";
  At res = at.cmdUrc(15000, "+CLBS:", urc, sizeof urc, nullptr, "AT+CLBS=1");
  int code = -1;
  double lat = 0, lon = 0;
  int acc = 0;
  int n = sscanf(urc, "+CLBS: %d , %lf , %lf , %d", &code, &lat, &lon, &acc);
  if (res == At::OK && n >= 3 && code == 0 && (lat != 0 || lon != 0)) {
    CNT_INC(lbs_ok);
    Lock l;
    uint32_t gnssAgeS = s_lastFixMs ? (millis() - s_lastFixMs) / 1000 : UINT32_MAX;
    bool keepGnss = s_loc.valid && (s_loc.src == LocSrc::Gnss || s_loc.src == LocSrc::Net ||
                                    (s_loc.src == LocSrc::Last && keepLast(gnssAgeS, haversineKm(s_loc.lat, s_loc.lon, lat, lon) * 1000.0, acc)));
    if (!keepGnss) {
      s_loc.valid = true;
      s_loc.src = LocSrc::Lbs;
      s_loc.lat = lat;
      s_loc.lon = lon;
      s_loc.accuracyM = acc;
      s_loc.speedKmh = 0;
      s_loc.fixEpoch = clockx::now();
      s_locMs = millis();
    }
    if (privacy::active()) LOGI(TAG, "cell location %s +-%dm%s", privacy::REDACTED, acc, keepGnss ? " (better position kept)" : "");
    else LOGI(TAG, "cell location %.5f,%.5f +-%dm%s", lat, lon, acc, keepGnss ? " (better position kept)" : "");
    return 0;
  }
  CNT_INC(lbs_fail);
  if (res == At::ERROR) {
    s_lbsUnsupported = true;  // modem firmware without LBS: only cell IDs in the report
    LOGW(TAG, "AT+CLBS not supported - cell IDs only");
    return -1;
  }
  LOGW(TAG, "cell location failed: LBS code %d%s", code, n < 1 ? " (no +CLBS answer)" : "");
  return code;
}

static bool tryLbs(AtChannel& at) { return requestLbs(at) == 0; }

// Network position (services/netloc.h). Best-position rule, as in the browser
// (lib/fleet/position.ts): when the estimate's accuracy circle contains the last GNSS point,
// the car has most likely not moved since it lost the sky - that point is far more precise,
// keep it ("last"). Otherwise the estimate replaces it ("net", with "acc").
// Caller holds no lock.
static void applyNet(const netloc::Result& r) {
  Lock l;
  if (s_loc.valid && s_loc.src == LocSrc::Gnss) return;
  if (s_loc.valid && s_loc.src == LocSrc::Net && s_loc.lat == r.lat && s_loc.lon == r.lon) return;  // unchanged
  if (s_loc.valid && s_loc.src == LocSrc::Last && !s_lastFromNet) {
    const double d = haversineKm(s_loc.lat, s_loc.lon, r.lat, r.lon) * 1000.0;
    if (s_keep.kept().have ? s_keep.keep(millis(), KeepPlace::Net, d, r.acc, noFixS(millis())) : d <= r.acc) return;
  }
  s_loc.valid = true;
  s_loc.src = LocSrc::Net;
  s_loc.lat = r.lat;
  s_loc.lon = r.lon;
  s_loc.accuracyM = r.acc;
  s_loc.speedKmh = 0;
  s_loc.moving = false;
  s_loc.fixEpoch = clockx::now();
  s_locMs = millis();
}

// The place changed and no answer for the new one (yet): the network position no longer
// describes where the car is. Keep the coordinates as "last" (the browser then resolves
// the loc's own hints - lib/fleet/position.ts isStaleLast).
static void dropNet() {
  Lock l;
  if (s_loc.src != LocSrc::Net) return;
  s_loc.src = LocSrc::Last;
  s_lastFromNet = true;
}

int requestNet(AtChannel& at) {
  netloc::Result r{};
  netloc::Outcome o = netloc::queryNow(at, r);
  if (o == netloc::Outcome::Answered) { applyNet(r); return 0; }
  return o == netloc::Outcome::NotFound ? 1 : -1;
}

// Only while the last satellite position is the one in use.
static void keepOverRestart() {
  const KeepPlace::Kept k = s_keep.kept();
  if (!k.have || !s_loc.valid || (s_loc.src != LocSrc::Gnss && s_loc.src != LocSrc::Last) || s_lastFromNet) {
    s_keptPlace.magic = 0;
    return;
  }
  s_keptPlace.magic = 0;  // a restart in between leaves nothing half written
  s_keptPlace.lat = s_loc.lat;
  s_keptPlace.lon = s_loc.lon;
  s_keptPlace.epoch = s_loc.fixEpoch;
  s_keptPlace.k = k;
  s_keptPlace.check = placeCheck(s_keptPlace);
  s_keptPlace.magic = KEPT_PLACE_MAGIC;
}

void step(AtChannel& at, bool netOnline) {
  {
    // the car starts: do not wait for the end of a slow parked interval
    static bool wasParked = false;
    const bool parked = power::parked();
    if (wasParked && !parked) s_nextPollMs = millis();
    wasParked = parked;
    bool ok;
    const float kmh = obd::speedKmh(&ok);
    if (kmh > 0 && ok) s_place.release();  // also without a position (garage)
    s_keep.drive(millis(), ok, kmh, obd::ignitionOn());
    keepOverRestart();
  }
  if (!due(s_nextPollMs)) return;
  {
    // parked: each poll wakes the modem from sleep - poll slowly (towing still seen)
    int32_t every = cfg().gnss_poll_s;
    if (power::parked() && cfg().gnss_park_s > every) every = cfg().gnss_park_s;
    if (power::fastGnss()) every = 1;  // live map watched or a drive begins
    s_nextPollMs = after(every * 1000UL);
  }
  if (!ensureEngine(at)) { s_nextPollMs = after(30000); return; }

  AtResp r;
  char v[200];
  if (at.cmd(3000, &r, "AT+CGNSSINFO") != At::OK || !r.get("+CGNSSINFO:", v, sizeof v)) {
    if (++s_errStreak >= 5) {
      LOGW(TAG, "engine not answering -> power cycle engine");
      restart(at, "power");
      s_errStreak = 0;
    }
    return;
  }
  s_errStreak = 0;

  LocInfo f{};
  const bool hadFix = s_hold.held();
  const bool placed = parseInfo(v, f);
  const bool parsed = placed && f.hdop * 10 <= cfg().gnss_max_hdop10;
  uint32_t now = millis();
  // A record counts as a fix only if its UTC advances with real time (gnss_fresh.h): a
  // frozen engine repeats its last fix - old position, old time - and must not be shown
  // as live nor set the clock.
  bool fix = parsed && s_fixTime.observe(f.fixEpoch, now);
  s_whyHdop = placed ? f.hdop : 0;
  s_why = fix ? nullptr : !placed ? "none" : !parsed ? "hdop" : "stale";
  if (parsed && !fix && s_fixTime.frozenMs(now) > 120000 &&
      (!s_lastStaleRestartMs || now - s_lastStaleRestartMs > 600000UL)) {
    s_lastStaleRestartMs = now | 1;
    CNT_INC(gnss_stale);
    LOGW(TAG, "GNSS record frozen for %lu s (same fix time) -> restart engine",
         (unsigned long)(s_fixTime.frozenMs(now) / 1000));
    restart(at, "power");
    s_fixTime.reset();
    return;
  }
  // first record after start (or after a jump): look again in 2 s instead of a full
  // (parked: 30 s) poll interval, so the freshness check costs ~2 s of TTFF only
  if (parsed && !fix && !s_fixTime.frozenMs(now)) s_nextPollMs = after(2000);
  const uint32_t sinceFixMs = now - s_lastFixMs;
  const bool lost = !fix && s_hold.miss(sinceFixMs);
  if (!fix && s_hold.recheck()) {
    // One bad record: look again soon. Nothing else reacts yet - no sky sample, no AGPS /
    // Wi-Fi / cell fallback, the position stays.
    if (cfg().gnss_poll_s * 1000UL > FixHold::RECHECK_MS || power::parked()) s_nextPollMs = after(FixHold::RECHECK_MS);
    if (power::fastGnss()) s_nextPollMs = after(1000);
    return;
  }

  // sky view: why there is no fix (no satellites / weak signal / good signal, wait). Not
  // in live mode - the 2 s window would delay the 1 s positions someone is watching. Without a fix
  // for a minute there are none to delay, and a stuck receiver is recognised by this (1.8.9: the
  // first minutes of every drive are "fast", and so is a drive someone watches).
  if ((!power::fastGnss() || (!fix && noFixS(now) >= 60)) && (!s_skyMs || now - s_skyMs >= (fix ? SKY_FIX_MS : driving() ? SKY_DRIVE_MS : SKY_NOFIX_MS))) {
    const bool sampled = sampleSky(at);
    if (sampled && !fix) s_aid.sky(millis(), s_sky);  // s_sky: written by this task only
    if (sampled) s_antenna.sample(millis(), true, s_sky.withSignal, driving());
    if (s_antenna.fault() && !s_antFault) LOGW(TAG, "driving for minutes and no satellite received: check the antenna");
    s_antFault = s_antenna.fault();
    now = millis();
  }

  if (fix) {
    bool obdOk;
    const float kmh = obd::speedKmh(&obdOk);
    s_antenna.received();
    s_antFault = false;
    const bool weak = FixFilter::weak(f.fixMode, f.hdop);
    const bool wasJumping = s_filter.jumping();
    if (!s_filter.feed(now, f.lat, f.lon, obdOk ? kmh : f.speedKmh, weak, FixFilter::jitterFor(f.hdop))) {
      // the position before stays for a few seconds; look again soon, nothing else reacts
      if (s_filter.jumping() && !wasJumping) CNT_INC(gnss_jumps);
      clockx::set(f.fixEpoch, clockx::GNSS);
      s_hold.live();
      s_nextPollMs = after(power::fastGnss() ? 1000 : FixHold::RECHECK_MS);
      return;
    }
    clockx::set(f.fixEpoch, clockx::GNSS);  // live record (time advancing): a good time source
    Lock l;
    s_hold.live();
    s_aid.gotFix();
    if (!hadFix) {
      s_loc.ttffMs = now - s_engineStartMs;
      CNT_INC(gnss_fixes);
      LOGI(TAG, "fix acquired, TTFF %lu s, %u sats, HDOP %.1f", (unsigned long)(s_loc.ttffMs / 1000), f.sats, f.hdop);
    }
    const float rawKmh = f.speedKmh;
    bool moving = s_move.feed(now, f.lat, f.lon, rawKmh, f.hdop, cfg().move_kmh, obd::ignitionOn());
    if (!moving && rawKmh >= cfg().move_kmh) f.speedKmh = 0;  // jitter of a standing vehicle
    if (s_move.hurry() && !power::fastGnss()) s_nextPollMs = after(2000);
    // odometer: integrate only while moving, reject jumps (> 250 km/h implied)
    if (s_havePrev && moving) {
      double d = haversineKm(s_prevLat, s_prevLon, f.lat, f.lon);
      double dtH = (now - s_lastFixMs) / 3600000.0;
      if (dtH > 0 && d / dtH < 250.0) s_loc.odometerKm += d;
    }
    s_prevLat = f.lat;
    s_prevLon = f.lon;
    s_havePrev = true;
    // stands: one place instead of the wandering fix. Distance, filters and safety decisions
    // (rawKmh) keep working with what the receiver says.
    const bool wasAway = s_place.away();
    const auto wheels = !obdOk ? PlaceHold::Wheels::Unknown : kmh > 0 ? PlaceHold::Wheels::Turning : PlaceHold::Wheels::Still;
    s_loc.held = s_place.feed(now, f.lat, f.lon, f.hdop, rawKmh, cfg().move_kmh, wheels, obd::ignitionReadable() && !obd::ignitionOn());
    if (s_loc.held) {
      moving = false;
      f.speedKmh = 0;
    }
    if (s_place.away() && !wasAway) CNT_INC(gnss_held);
    const bool tells = !s_place.wheelsLie() && (obdOk || (obd::ignitionReadable() && (s_loc.held || !obd::ignitionOn())));
    s_keep.fix(f.hdop * 5.0f, tells ? KeepPlace::Knows::Way : s_loc.held ? KeepPlace::Knows::Stood : KeepPlace::Knows::No);
    if (const uint32_t ms = s_place.lookAgainMs(now); ms && !power::fastGnss() && (int32_t)(s_nextPollMs - after(ms)) > 0)
      s_nextPollMs = after(ms);
    s_loc.valid = true;
    s_loc.src = LocSrc::Gnss;
    s_lastFromNet = false;
    s_loc.lat = f.lat;
    s_loc.lon = f.lon;
    s_loc.alt = f.alt;
    s_loc.speedKmh = f.speedKmh;
    s_loc.rawKmh = rawKmh;
    s_loc.course = f.course;
    s_loc.hdop = f.hdop;
    s_loc.accuracyM = f.hdop * (f.fixMode < 3 ? 10.0f : 5.0f);  // rough CEP estimate, 2D is worse
    s_loc.sats = f.sats;
    s_loc.fixMode = f.fixMode;
    s_loc.fixEpoch = f.fixEpoch ? f.fixEpoch : clockx::now();
    s_loc.moving = moving;
    s_lastFixMs = now;
    s_locMs = now;
  } else {
    Lock l;
    if (lost) {
      s_engineStartMs = now;
      CNT_INC(gnss_fix_lost);
      LOGW(TAG, "fix lost");
    }
    if (s_loc.src == LocSrc::Gnss && now - s_lastFixMs > 30000) {
      s_loc.src = LocSrc::Last;  // keep coordinates, mark stale
      s_loc.held = false;
      s_loc.moving = false;
      s_loc.speedKmh = s_loc.rawKmh = 0;
    }
  }
  persist(false);

  // ---- fallbacks while there is no fix
  const uint32_t noFix = fix ? 0 : noFixS(now);
  const Config& c = cfg();
  static UnderWay s_way;
  const bool way = s_way.feed(now, driving());
  if (!fix) s_aid.drive(now, driving(), noFix, obd::ignitionOn());
  // before the download below: a cold start erases what it brought
  if (!fix && s_aid.wantCold(now, netOnline)) restart(at, "cold");  // engine stuck (gnss_aid.h)
  s_kept.k = s_aid.kept(now, noFix);
  s_kept.check = keptCheck(s_kept.k);
  s_kept.magic = KEPT_MAGIC;
  if (s_aid.wantAgps(now, fix, noFix, (uint32_t)c.agnss_after_s, netOnline, obd::ignitionOn())) requestAgnss(at);
  if (!fix) {
    // position from cell + Wi-Fi, asked by the tracker itself (needs the Wi-Fi scan: after it)
    netloc::Result nr{};
    if (netloc::step(at, netOnline, noFix, way, nr)) applyNet(nr);
    else dropNet();
    if (netOnline && c.lbs_after_s && noFix >= (uint32_t)c.lbs_after_s &&
        (!s_lastLbsMs || now - s_lastLbsMs > Aid::estimateEveryS(way || s_keep.doubt(now)) * 1000UL))
      tryLbs(at);
    // Wi-Fi access points as a location hint (basements: ~20-100 m, the browser resolves them)
    wifiloc::step(false, noFix, 0, 0, 0, obd::state() == obd::State::IgnOff, way);
  } else {
    // with a fix: occasional learning scan (teaches the browser's private Wi-Fi map)
    wifiloc::step(true, 0, f.lat, f.lon, f.speedKmh);
  }
}

void powerOff(AtChannel& at) {
  persist(true);
  at.cmd(5000, nullptr, "AT+CGNSSPWR=0");
  s_engineOn = false;
}

void modemReset() {
  s_engineOn = false;
  s_hold.reset();
  s_nextPollMs = after(5000);
}

void snapshot(LocInfo& out) {
  Lock l;
  out = s_loc;
  uint32_t now = millis();
  out.ageMs = now - s_locMs;
  out.noFixSec = s_hold.held() ? 0 : noFixS(now);
  out.engineOn = s_engineOn;
  out.lastFromNet = s_loc.src == LocSrc::Last && s_lastFromNet;
  out.stands = s_loc.src == LocSrc::Last && !s_lastFromNet && s_keep.stands();
}

uint8_t skySignal(uint32_t* atMs) {
  Lock l;
  *atMs = s_skyMs;
  return s_sky.valid ? s_sky.withSignal : 0;
}

void toJson(JsonObject o) {
  LocInfo l;
  snapshot(l);
  o["on"] = l.engineOn;
  o["src"] = srcName(l.src);
  o["sat"] = l.sats;
  // fix quality only (ops): 0 none, 2 = 2D, 3 = 3D, and its age - never the position
  const bool live = l.valid && l.src == LocSrc::Gnss;
  o["fix"] = live ? l.fixMode : 0;
  if (live) o["fix_age_s"] = l.ageMs / 1000;
  o["hdop"] = serialized(String(l.hdop, 1));
  o["nofix_s"] = l.noFixSec;
  if (const char* why = s_why; why && !live && l.engineOn) {
    o["why"] = why;
    if (!strcmp(why, "hdop")) o["why_hdop"] = serialized(String(s_whyHdop, 1));
  }
  o["ttff_s"] = l.ttffMs / 1000;
  o["agnss"] = l.assisted;
  o["lbs"] = !s_lbsUnsupported;
  wifiloc::toJson(o);  // AP count and scan age only - BSSIDs go into the sealed loc
  netloc::toJson(o);   // enabled, last outcome / HTTP status / age - never the position
  o["ant"] = s_antBias ? "active" : "passive";
  if (s_antFault) o["ant_fault"] = true;  // since 1.8.2
  // sky view (counts and signal levels only - no satellite ids or directions)
  sky::Summary sk;
  uint32_t skyMs;
  {
    Lock lk;
    sk = s_sky;
    skyMs = s_skyMs;
  }
  if (skyMs && sk.valid) {
    o["sv"] = sk.inView;
    o["sv_sig"] = sk.withSignal;
    o["cn0_max"] = sk.cn0Max;
    o["cn0_avg"] = sk.cn0Top4;
    o["sky_age_s"] = (millis() - skyMs) / 1000;
  }
}

// Plain-language reading of a sky sample (console, docs/MQTT_PROTOCOL.md health "gnss").
static const char* skyVerdict(const sky::Summary& s) {
  if (!s.valid) return "no data (engine off or NMEA not available)";
  if (!s.withSignal) return "no satellite received: no sky view (indoors) or antenna not connected";
  if (s.cn0Top4 < 25) return "very weak: indoors / covered - move to open sky or check the antenna";
  if (s.cn0Top4 < 32) return "weak: near a window or partly covered - a fix may take long or fail";
  if (s.withSignal < 4) return "good signal but fewer than 4 satellites - partly blocked sky";
  return "good: a fix should follow within ~1 min (cold start up to a few min)";
}

void print(Print& out) {
  LocInfo l;
  snapshot(l);
  out.printf("GNSS engine=%s src=%s valid=%d fix=%dD sats=%u hdop=%.1f\n", l.engineOn ? "on" : "off", srcName(l.src),
             l.valid, l.fixMode, l.sats, l.hdop);
  bool red = privacy::redactOutput();  // position is E2EE-class once paired
  if (red)
    out.printf("  pos %s  age %lu s\n", privacy::REDACTED, (unsigned long)(l.ageMs / 1000));
  else
    out.printf("  pos %.6f, %.6f alt %.1f m  speed %.1f km/h course %.0f  age %lu s\n", l.lat, l.lon, l.alt,
               l.speedKmh, l.course, (unsigned long)(l.ageMs / 1000));
  out.printf("  no-fix %lu s  TTFF %lu s  odometer %.2f km  AGNSS %s  LBS %s\n", (unsigned long)l.noFixSec,
             (unsigned long)(l.ttffMs / 1000), red ? 0.0 : l.odometerKm, l.assisted ? "used" : "no",
             s_lbsUnsupported ? "unsupported" : "available");
  if (const char* why = s_why; why && l.src != LocSrc::Gnss)
    out.printf("  no position because: %s (receiver HDOP %.1f, limit %.1f)\n", why, s_whyHdop, cfg().gnss_max_hdop10 / 10.0f);
  out.printf("  antenna %s (VAUX %s)%s\n", cfg().gnss_ant_active ? "active" : "passive", s_antBias ? "on" : "off",
             s_antFault ? "  PROBLEM: no satellite received while driving" : "");
  {
    sky::Summary sk;
    uint32_t skyMs;
    {
      Lock lk;
      sk = s_sky;
      skyMs = s_skyMs;
    }
    if (skyMs)
      out.printf("  sky: %u in view (GPS %u, GLONASS %u, Galileo %u, BeiDou %u), %u with signal, C/N0 max %u, "
                 "top-4 avg %u dB-Hz, %lu s ago\n  -> %s\n",
                 sk.inView, sk.gps, sk.glonass, sk.galileo, sk.beidou, sk.withSignal, sk.cn0Max, sk.cn0Top4,
                 (unsigned long)((millis() - skyMs) / 1000), skyVerdict(sk));
    else
      out.println("  sky: not sampled yet (`gps sky`)");
  }
  if (l.valid && !red) out.printf("  https://maps.google.com/?q=%.6f,%.6f\n", l.lat, l.lon);
  wifiloc::print(out);
  netloc::print(out);
}

}  // namespace gnss
