#pragma once
// On-device alert engine - normative spec: web portal docs/ALERTS.md (§2 config, §3
// evaluation, §4 alert event). Behaviourally identical to tools/virtual_tracker.py.
//
// Why on the device: the server cannot read positions or vehicle data (E2EE, SYSTEM_DESIGN
// §5), so the tracker evaluates the rules itself and publishes each alert as an encrypted
// e2e/alert envelope; the server only learns "tracker X raised an alert".
//
// Business logic in one place:
//
//   Config (§2.1)   "alerts set" (E2EE command, member class: signer group or org) carries an
//                   AlertConfig v1 JSON object in the command's `args`. It is validated
//                   completely before anything is stored (fail closed: any bad field ->
//                   "invalid <field>", nothing changes). `rev` must be strictly greater than
//                   the highest rev ever stored (kept across "alerts clear" and reboots) ->
//                   otherwise "stale rev" (a replayed or reordered old config never wins).
//                   The config is E2EE-class (fences are places): it is never logged and only
//                   ever leaves the device inside a sealed cmdresp ("alerts get").
//   Geofences (§3)  Only GNSS fixes with 0 < hdop <= 5 count; a fence changes side only after
//                   2 consecutive fixes on the new side (debounce). The inside/outside state is
//                   persisted per fence so a reboot inside a fence does not raise a false
//                   "enter". The first side learned after a new config is a baseline (silent).
//                   Circle: haversine distance <= r. Polygon: ray casting on lat/lon (fences
//                   are small; polygons spanning more than 180 deg of longitude are refused).
//   Rules (§2.1)    overspeed / idle / low_voltage / tow are "continuously for N seconds"
//                   rules: they fire once per episode and re-arm when the condition breaks.
//                   ignition fires on every observed on/off edge; dtc_new when a stored DTC
//                   appears that the previous read did not have (first read = baseline);
//                   harsh mirrors the existing harsh_accel / harsh_brake driving events.
//   Rate limit (§3) at most one alert per (kind, fence) per 5 minutes and at most 30 alerts
//                   per rolling hour; everything above is dropped and counted (alert_drop).
//   Guard (§3.1)    parked guard: armed by "alerts guard on" or automatically after the vehicle
//                   stood still for auto_min minutes (ignition not on, speed < 3 km/h; a
//                   "guard off" blocks auto-arming until the vehicle is driven again). Armed
//                   state, parked position (first usable GNSS fix) and raised triggers are in
//                   NVS ("gd") so a reboot / unplug does not disarm. Triggers, each once per
//                   armed period: guard_ignition (ignition seen on, not if it was on when
//                   armed) and guard_move (2 consecutive usable fixes > move_m away). After a
//                   trigger takeLiveRequest() asks the glue for live_min minutes of live
//                   reporting. The armed state is E2EE-class: never logged. Losing the
//                   vehicle supply while armed is a third trigger (power_cut, trig bit 4).
//   Power (§3.2)    power_cut after the vehicle supply (sensed via the CAN chip) has been
//                   absent for POWER_HOLD_S - the tracker runs on its backup battery - and
//                   power_restored (d.s = the real outage, loss to return, not alert to
//                   alert) once it is back for POWER_HOLD_S. "Cut raised" is in NVS ("pw"): a reboot on battery neither
//                   repeats the cut nor loses the restore.
//   Unpaired        the glue does not evaluate (there is no one to encrypt to) and the engine
//                   resets its running episodes when it sees an unpaired sample.
//
// Pure C++ (ArduinoJson + std, no Arduino / NVS / RTOS): the device glue (alerts.cpp)
// implements Platform with NVS and feeds samples; the host test (test/alerts_host) drives
// every rule with a fake clock. Durations and rate limits use the monotonic uptime (never
// the wall clock, which can jump when GNSS time arrives); alert `ts` is the wall clock.
// Memory is fixed: one Config (~3.6 KB) + small state; "alerts set" briefly allocates a
// second Config and the parse document (bounded by the 4096-byte size limit).
#include <stddef.h>
#include <stdint.h>

#include <mutex>
#include <string>
#include <vector>

namespace alerts {

constexpr size_t MAX_CONFIG_BYTES = 4096;  // §2.1 plaintext size limit (compact JSON)
constexpr int MAX_FENCES = 16;
constexpr int MIN_PTS = 3, MAX_PTS = 24;
constexpr int MAX_ID = 16;
constexpr uint32_t KEY_GAP_S = 300;        // one alert per (kind, gf) per 5 min
constexpr uint32_t HOUR_S = 3600;
constexpr int HOUR_MAX = 30;               // alerts per rolling hour
constexpr int DEBOUNCE_FIXES = 2;
constexpr float MAX_HDOP = 5.0f;
constexpr float IDLE_KMH = 3.0f;           // "not moving" below this
constexpr float TOW_KMH = 10.0f;
constexpr uint32_t TOW_MIN_S = 60;
constexpr int MAX_DTC = 16;                // same as the OBD service
constexpr size_t DTC_LEN = 6;              // "P0301" + NUL
constexpr uint32_t POWER_HOLD_S = 10;      // supply absent / back this long before an alert

enum class Kind : uint8_t {
  GeofenceEnter, GeofenceExit, Overspeed, Idle, IgnitionOn, IgnitionOff, LowVoltage, DtcNew,
  HarshAccel, HarshBrake, Tow, GuardIgnition, GuardMove, PowerCut, PowerRestored, Count
};
const char* kindName(Kind k);

enum class FenceType : uint8_t { Circle, Polygon };
enum FenceOn : uint8_t { ON_ENTER = 1, ON_EXIT = 2, ON_BOTH = 3 };

// Coordinates are kept as integer micro-degrees (1e-6 deg ~ 0.11 m): exact orientation
// tests for the simple-polygon check, half the RAM of doubles.
struct Fence {
  char id[MAX_ID + 1];
  FenceType type;
  uint8_t on;      // FenceOn bits
  uint8_t n;       // polygon points
  int32_t lat, lon;  // circle centre
  uint32_t r;        // circle radius, metres
  int32_t pts[MAX_PTS][2];  // polygon [lat, lon]
};

struct Config {
  uint64_t rev = 0;
  uint8_t nFences = 0;
  Fence fences[MAX_FENCES];
  bool overspeed = false; float osKmh = 0; uint16_t osMinS = 0;
  bool idle = false; uint16_t idleMinS = 0;
  bool ignition = false;
  bool lowVoltage = false; float lvV = 0; uint16_t lvMinS = 0;
  bool dtc = false, harsh = false, tow = false, power = false;
  bool guard = false; uint16_t gAutoMin = 0, gMoveM = 0; uint8_t gLiveMin = 0;
};

// Full §2.1 validation of an AlertConfig JSON text (rev is parsed, not compared).
// nullptr = valid, else "invalid <field>" (top-level field name). Never logs content.
const char* parseConfig(const char* json, size_t len, Config& out);

// ------------------------------------------------------------------ geometry (pure)
double haversineM(double lat1, double lon1, double lat2, double lon2);
// Ray casting on (lon = x, lat = y), points in micro-degrees.
bool pointInPolygon(double lat, double lon, const int32_t (*pts)[2], int n);
// No repeated vertex, no zero area, no two edges touching except neighbours at their
// shared vertex (exact integer arithmetic).
bool simplePolygon(const int32_t (*pts)[2], int n);
bool insideFence(const Fence& f, double lat, double lon);

// ------------------------------------------------------------------ inputs
// One snapshot of everything the rules look at (built by the glue every second).
struct Sample {
  uint32_t mono = 0;    // monotonic seconds (uptime)
  uint64_t utc = 0;     // wall clock, 0 = unknown (alert ts then 0)
  bool paired = false;  // unpaired -> nothing is evaluated
  // position: last known (any source), used for the alert lat/lon
  bool posValid = false;
  double lat = 0, lon = 0;
  // live GNSS fix: geofences + tow + fallback speed
  bool gnss = false;     // posValid and src == gnss
  uint32_t fixId = 0;    // changes with every new fix (UTC of the fix)
  float hdop = 0;
  float gnssKmh = 0;
  // vehicle (OBD)
  bool ignKnown = false, ign = false;
  bool obdKmhValid = false;
  float obdKmh = 0;
  bool voltValid = false;
  float volt = 0;
  // vehicle supply (CAN chip VSUP): unknown until the OBD task has probed the chip
  bool vpowKnown = false, vpow = false;  // vpow = supply present
};

class Platform {
 public:
  virtual ~Platform() {}
  // Persistent storage (NVS namespace "alerts"). read() fails for a missing key or a record
  // longer than max.
  virtual bool read(const char* key, std::string& out, size_t max) = 0;
  virtual bool write(const char* key, const void* buf, size_t len) = 0;
  virtual void erase(const char* key) = 0;
  virtual void dropped() {}                        // counter alert_drop
  virtual void log(int level, const char* msg) {}  // 1 error 2 warn 3 info - never content
};

// Alert records ready to be sealed as e2e/alert (§4 JSON).
typedef std::vector<std::string> Out;

class Engine {
 public:
  explicit Engine(Platform& p) : _p(p) {}
  // Loads rev, config and fence/DTC state. A stored config that no longer validates is
  // removed (rev kept).
  void begin();
  // "alerts set|get|clear" with the command's args JSON ("" if none). Returns ok; out is
  // the cmdresp text ("rev N", the config JSON, "{}", "cleared" or the error).
  bool command(const std::string& sub, const std::string& args, std::string& out);
  // Periodic evaluation (glue: every second).
  void step(const Sample& s, Out& out);
  // Driving event from the OBD service (harsh_accel / harsh_brake).
  void onHarsh(bool accel, float kmhS, float kmh, const Sample& s, Out& out);
  // Result of a DTC read: the currently stored codes ("P0301" ...).
  void onDtcRead(const char (*codes)[DTC_LEN], int n, const Sample& s, Out& out);
  // E2EE factory reset (new owner): config, rev and state erased.
  void eraseAll();
  // Console summary without content (rev, number of fences, rules on).
  std::string summary();
  bool hasConfig();
  uint64_t rev();
  // Seconds of live reporting a guard alert asked for since the last call (0 = none).
  uint32_t takeLiveRequest();
  bool guardArmed();

 private:
  struct Slot { uint8_t kind; int8_t gf; uint32_t at; };
  struct StateRec {  // "st": fence sides + DTC baseline, tied to the config rev
    uint8_t ver;
    uint8_t dtcValid, nDtc, pad;
    uint64_t rev;
    uint8_t side[MAX_FENCES];  // 0 unknown, 1 outside, 2 inside
    char dtc[MAX_DTC][DTC_LEN];
  };

  struct GuardRec {  // "gd": parked guard state (§3.1), independent of the config rev
    uint8_t ver;
    uint8_t armed, autoArmed, anchor, trig;  // trig bits: 1 ignition, 2 move, 4 power
    uint8_t pad[3];
    int32_t lat, lon;  // parked position, micro-degrees
    uint64_t since;    // wall clock of arming (0 = unknown)
  };
  struct PowerRec {  // "pw": a power_cut was raised and its power_restored is pending
    uint8_t ver;
    uint8_t cut;
    uint8_t pad[6];
    uint64_t since;  // wall clock of the cut (0 = unknown)
  };
  void powerTrack(const Sample& s);
  void powerStep(const Sample& s, Out& out);
  void arm(bool autoArmed);
  void disarm(bool manual);
  void saveGuard();
  void guardStep(const Sample& s, bool newFix, bool spdValid, float spd, Out& out);
  std::string guardCommand(const std::string& sub, bool& ok);
  void resetState();
  void resetEpisodes();
  void saveState();
  bool allow(Kind k, int gf, uint32_t mono);
  void raise(Kind k, int gf, const Sample& s, const char* d, Out& out);
  void logf(int lvl, const char* fmt, ...) __attribute__((format(printf, 3, 4)));

  Platform& _p;
  std::mutex _mtx;
  bool _has = false;
  uint64_t _maxRev = 0;  // highest rev ever accepted (kept across clear)
  Config _cfg;
  std::string _json;     // stored config text (for "alerts get")
  StateRec _st{};
  // debounce (RAM only)
  uint8_t _cand[MAX_FENCES] = {0}, _candN[MAX_FENCES] = {0};
  uint32_t _lastFix = 0;
  bool _haveFix = false;
  // episodes (RAM only)
  bool _osOn = false, _osFired = false; uint32_t _osSince = 0; float _osPeak = 0;
  bool _idleOn = false, _idleFired = false; uint32_t _idleSince = 0;
  bool _lvOn = false, _lvFired = false; uint32_t _lvSince = 0; float _lvMin = 0;
  bool _towOn = false, _towFired = false; uint32_t _towSince = 0;
  bool _ignPrevKnown = false, _ignPrev = false;
  // guard (GuardRec persisted; the rest RAM only)
  GuardRec _gd{};
  bool _standOn = false, _autoBlocked = false, _ignAtArm = false;
  uint32_t _standSince = 0, _liveReq = 0;
  uint8_t _gCandN = 0;
  uint64_t _lastUtc = 0;
  // power (PowerRec persisted; debounce RAM only)
  PowerRec _pw{};
  bool _pwOffRun = false, _pwOnRun = false;
  uint32_t _pwOffSince = 0, _pwOnSince = 0;  // uptime of the first sample of the current run
  bool _pwLossValid = false;                  // _pwLossMono belongs to this boot's cut
  uint32_t _pwLossMono = 0;
  // rate limits (RAM only)
  static constexpr int SLOTS = 48;  // 15 non-fence kinds + 16 fences x 2 kinds = 47
  Slot _slots[SLOTS];
  int _nSlots = 0;
  uint32_t _hour[HOUR_MAX] = {0};
  int _hourN = 0, _hourHead = 0;
};

}  // namespace alerts
