#include "core/config.h"
#include <Preferences.h>
#include <stddef.h>
#include "core/log.h"

static Config s_cfg;
static const char* TAG = "CFG";

#define S(k, def, help)            {#k, CfgType::Str, offsetof(Config, k), sizeof(Config::k), def, 0, 0, 0, false, help}
#define SS(k, def, help)           {#k, CfgType::Str, offsetof(Config, k), sizeof(Config::k), def, 0, 0, 0, true, help}
#define I(k, def, mn, mx, help)    {#k, CfgType::Int, offsetof(Config, k), sizeof(int32_t), nullptr, def, mn, mx, false, help}

// clang-format off
static const CfgItem ITEMS[] = {
  // ---- Cellular ----
  S (apn,            "",            "APN (empty = network default)"),
  S (apn_user,       "",            "APN user"),
  SS(apn_pass,       "",            "APN password"),
  SS(sim_pin,        "",            "SIM PIN if locked"),
  I (rat_mode,       0, 0, 2,       "0 auto(LTE->2G fallback) 1 LTE only 2 GSM only"),
  I (reg_timeout_s,  120, 30, 600,  "network registration timeout"),
  I (lte_retry_s,    900, 120, 86400, "on 2G: look for LTE after 3, 6, 12 min, then every N s"),
  I (modem_baud,     115200, 9600, 921600, "modem UART baud"),
  // ---- MQTT ----
  // Secure defaults: the Servotrix broker over TLS. A tracker never publishes to a
  // public/third-party broker by default (it would leak location and VIN), and it does
  // not connect at all until mqtt_user/mqtt_pass are provisioned (see mqtt_client.cpp).
  // The Servotrix deployment serves MQTT over TLS on port 1883 (Traefik entrypoint).
  S (mqtt_host,      "mqtt.tracker.shuvoo.com", "primary broker host"),
  I (mqtt_port,      1883, 1, 65535, "primary broker port"),
  S (mqtt_user,      "",            "broker user (= IMEI); required to connect"),
  SS(mqtt_pass,      "",            "broker password; required to connect"),
  SS(mqtt_pass_old,  "",            "previous password, kept only during a remote change (mqtt newpass)"),
  I (mqtt_tls,       1, 0, 1,       "1 = TLS (default); 0 only for lab brokers"),
  S (mqtt_host2,     "",            "fallback broker host"),
  I (mqtt_port2,     1883, 1, 65535, "fallback broker port"),
  I (mqtt_keepalive, 60, 20, 1200,  "MQTT keepalive s"),
  S (topic_root,     "fleet",       "topic root"),
  // ---- Reporting ----
  I (rpt_move_s,     10, 1, 3600,   "location interval moving"),
  I (rpt_park_s,     300, 10, 86400, "location interval parked"),
  I (rpt_batt_s,     60, 10, 3600,   "location interval on backup battery (unplugged / supply cut)"),
  I (rpt_obd_s,      30, 5, 3600,   "vehicle data interval"),
  I (rpt_health_s,   300, 30, 86400, "device telemetry interval"),
  I (rpt_dist_m,     250, 0, 100000, "report every N metres (0 off)"),
  I (rpt_head_deg,   30, 0, 180,    "report on heading change (0 off)"),
  I (move_kmh,       5, 1, 50,      "moving threshold km/h"),
  // ---- GNSS ----
  I (gnss_poll_s,    2, 1, 60,      "GNSS poll interval"),
  I (gnss_mode,      0, 0, 15,      "AT+CGNSSMODE (0 = default)"),
  I (gnss_max_hdop10, 60, 10, 500,  "reject fixes with HDOP*10 above"),
  I (agnss_after_s,  15, 0, 3600,   "no fix -> AGPS assistance after N s (0 off)"),
  I (lbs_after_s,    60, 0, 3600,   "no fix -> cell-tower location after N s (0 off)"),
  I (wifi_after_s,   30, 0, 3600,   "no fix -> passive Wi-Fi scan for location after N s (0 off)"),
  I (wifi_scan_s,    120, 30, 3600, "repeat the Wi-Fi scan every N s while there is no fix"),
  I (wifi_learn_s,   900, 0, 86400, "with a fix (<20 km/h): Wi-Fi learning scan every N s (0 off)"),
  S (geo_url,        "https://api.beacondb.net/v1/geolocate", "no fix: position from cell + Wi-Fi via this MLS geolocate API (\"\" off)"),
  I (geo_after_s,    60, 0, 3600,   "no fix -> network position (geo_url) after N s (0 off)"),
  I (geo_every_s,    300, 60, 86400, "network position: a new place at most every N s"),
  S (agnss_cmd,      "AT+CAGPS",    "AGPS command (A76XX: AT+CAGPS, answers +AGPS:)"),
  I (gnss_ant_active, 1, 0, 1,      "1 = active GNSS antenna (needs bias-T on board!)"),
  I (gnss_ant_mv,    3300, 1800, 3300, "active antenna supply mV"),
  // ---- OBD ----
  I (obd_enable,     1, 0, 1,       "OBD-II polling"),
  I (obd_bitrate,    0, 0, 1000,    "0 auto, 250, 500 kbit/s"),
  I (engine_cc,      0, 0, 10000,   "engine size in cm3 for the fuel estimate without air flow sensor (0 unknown)"),
  I (obd_idmode,     0, 0, 2,       "0 auto 1 11-bit 2 29-bit"),
  I (obd_off_probe_s, 60, 10, 3600, "ignition off: first probe interval (doubles each silent probe)"),
  I (obd_off_max_s,  900, 60, 86400, "ignition off: longest probe interval"),
  I (obd_sniff,      0, 0, 1,       "log every CAN frame"),
  S (obd_custom,     "",            "custom requests tx:hexreq:every_s;..."),
  // ---- Immobilizer ---- (set on the USB console only - cmd_class.h; applied after reboot)
  I (immob_gpio,     -1, -1, 48,    "immobilizer relay GPIO (-1 not fitted; reboot)"),
  I (immob_active_high, 1, 0, 1,    "1 = relay engaged at GPIO high (reboot)"),
  // ---- System ----
  S (dev_name,       "",            "friendly device name"),
  I (log_level,      3, 0, 5,       "0 off 1 err 2 warn 3 info 4 debug 5 verbose"),
  I (ota_confirm_s,  1200, 60, 3600, "OTA health-confirm window"),
  I (pwr_eco,        1, 0, 1,       "parked (ignition off 2 min): CPU 80 MHz to save the car battery"),
  I (rpt_start_s,    180, 0, 600,   "start of a drive: location every rpt_live_s for N s (0 off)"),
  I (rpt_live_s,     1, 1, 30,      "location interval in live mode (portal live map open; 2G: at least 3 s)"),
  I (led_bright,     40, 0, 255,    "status LED brightness (0 = off, hidden install; docs/STATUS_LED.md)"),
  I (modem_sleep,    1, 0, 1,       "parked + idle: modem sleeps (CSCLK/DTR), wakes for network data"),
  I (gnss_park_s,    30, 2, 600,    "GNSS poll interval while parked (towing detected within this)"),
  I (ble_en,         1, 0, 1,       "app local link over Bluetooth LE (group members only; reboot to apply)"),
  I (ble_adv_ms,     1000, 100, 10000, "BLE advertising interval (ms), doubled while parked"),
  I (wifi_ap_ttl_s,  300, 30, 3600,  "app Wi-Fi access point turns off after N s without a session"),
  I (safe_resets,    4, 2, 20,      "abnormal resets in 10 min -> safe mode"),
  // replaces offline_reboot_h (hours, up to 1.5.2): that name was too long for NVS (max 15
  // characters), so a changed value was never stored
  I (offline_rb_min, 30, 0, 10080,  "no server connection for N min -> modem off + tracker reboot (0 = off, min 15)"),
  I (night_rb_h,     3, -1, 23,      "parked: restart tracker + modem once a night in this local hour (-1 off)"),
  I (tz_min,         360, -720, 840, "local time minus UTC in minutes (Bangladesh 360), for night_rb_h"),
};
// clang-format on

// Name of a setting in NVS. NVS refuses names over 15 characters, so immob_active_high was
// never stored up to 1.5.2: after a reboot an active-low relay was driven as active-high,
// i.e. engaged the wrong way round. test/immob_host/run.sh checks that every longer name
// has its short one here.
static const char* nvKey(const char* key) {
  if (!strcmp(key, "immob_active_high")) return "immob_act_high";
  return key;
}

namespace config {

const Config& get() { return s_cfg; }
Config& mut() { return s_cfg; }

const CfgItem* items(size_t& count) {
  count = sizeof(ITEMS) / sizeof(ITEMS[0]);
  return ITEMS;
}

const CfgItem* find(const char* key) {
  for (auto& it : ITEMS)
    if (!strcmp(it.key, key)) return &it;
  return nullptr;
}

static void applyDefaults() {
  memset(&s_cfg, 0, sizeof s_cfg);
  for (auto& it : ITEMS) {
    uint8_t* p = (uint8_t*)&s_cfg + it.offset;
    if (it.type == CfgType::Str) strlcpy((char*)p, it.defStr, it.size);
    else *(int32_t*)p = it.defInt;
  }
}

void begin() {
  applyDefaults();
  Preferences nv;
  if (!nv.begin("cfg", true)) { LOGW(TAG, "no stored config, using defaults"); return; }
  int loaded = 0;
  for (auto& it : ITEMS) {
    if (!nv.isKey(nvKey(it.key))) continue;
    uint8_t* p = (uint8_t*)&s_cfg + it.offset;
    if (it.type == CfgType::Str) nv.getString(nvKey(it.key), (char*)p, it.size);
    else *(int32_t*)p = constrain(nv.getInt(nvKey(it.key), it.defInt), it.minInt, it.maxInt);
    loaded++;
  }
  nv.end();
  LOGI(TAG, "loaded %d stored settings", loaded);
}

void save() {
  Preferences nv;
  nv.begin("cfg", false);
  for (auto& it : ITEMS) {
    uint8_t* p = (uint8_t*)&s_cfg + it.offset;
    if (it.type == CfgType::Str) {
      if (strcmp((char*)p, it.defStr)) nv.putString(nvKey(it.key), (char*)p);
      else if (nv.isKey(nvKey(it.key))) nv.remove(nvKey(it.key));
    } else {
      if (*(int32_t*)p != it.defInt) nv.putInt(nvKey(it.key), *(int32_t*)p);
      else if (nv.isKey(nvKey(it.key))) nv.remove(nvKey(it.key));
    }
  }
  nv.end();
}

// `config reset confirm` restores defaults - EXCEPT the immobilizer wiring keys. They
// describe the physical installation (which GPIO drives the relay, which level
// engages it), not a tunable setting, and they can only be changed on the USB console.
// Resetting them remotely (the command is allowed over plaintext MQTT, ops-admin) would
// turn a fitted immobilizer into "not fitted" after the next reboot and release an
// immobilized - e.g. stolen - vehicle (docs: web portal DIAGNOSTICS.md §2).
// The way to the server is kept as well (since 1.8.6): without its login the tracker would never
// be heard of again.
static bool keptOnReset(const char* key) {
  static const char* const KEEP[] = {"immob_gpio", "immob_active_high", "apn",     "apn_user", "apn_pass",
                                     "sim_pin",    "modem_baud",        "geo_url", "topic_root"};
  for (const char* k : KEEP)
    if (!strcmp(k, key)) return true;
  return !strncmp(key, "mqtt_", 5);
}

void factoryReset() {
  // Key by key (save() removes every default), never clear(): a power loss in between must not
  // leave a fitted immobilizer without its wiring.
  for (auto& it : ITEMS) {
    if (keptOnReset(it.key)) continue;
    uint8_t* p = (uint8_t*)&s_cfg + it.offset;
    if (it.type == CfgType::Str) strlcpy((char*)p, it.defStr, it.size);
    else *(int32_t*)p = it.defInt;
  }
  save();
}

bool set(const char* key, const char* value, String& err) {
  const CfgItem* it = find(key);
  if (!it) { err = String("unknown key '") + key + "'"; return false; }
  uint8_t* p = (uint8_t*)&s_cfg + it->offset;
  if (it->type == CfgType::Str) {
    // these go into AT commands between quotes: a quote would end the string and start a command
    if (strpbrk(value, "\"\r\n")) { err = "quotes are not allowed"; return false; }
    if (strlen(value) >= it->size) { err = "too long (max " + String(it->size - 1) + ")"; return false; }
    strlcpy((char*)p, value, it->size);
  } else {
    char* end;
    long v = strtol(value, &end, 10);
    if (*value == 0 || *end != 0) { err = "not a number"; return false; }
    if (v < it->minInt || v > it->maxInt) {
      err = "out of range " + String(it->minInt) + ".." + String(it->maxInt);
      return false;
    }
    *(int32_t*)p = v;
  }
  save();
  if (!strcmp(key, "log_level")) logx::setLevel(s_cfg.log_level);
  LOGI(TAG, "%s updated", key);
  return true;
}

bool valueStr(const CfgItem& it, char* out, size_t n, bool reveal) {
  const uint8_t* p = (const uint8_t*)&s_cfg + it.offset;
  if (it.type == CfgType::Str) {
    if (it.secret && !reveal && *(const char*)p) strlcpy(out, "***", n);
    else strlcpy(out, (const char*)p, n);
  } else {
    snprintf(out, n, "%ld", (long)*(const int32_t*)p);
  }
  return true;
}

}  // namespace config
