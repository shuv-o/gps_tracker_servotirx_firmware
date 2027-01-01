#include <nvs.h>
#include "services/commands.h"
#include <ArduinoJson.h>
#include <Preferences.h>
#include <memory>
#include "core/clock.h"
#include "core/runtime.h"
#include "core/config.h"
#include "core/counters.h"
#include "core/log.h"
#include "core/usb_out_logic.h"
#include "core/msgbus.h"
#include "core/supervisor.h"
#include "fw_version.h"
#include "core/privacy.h"
#include "drivers/status_led.h"
#include "services/alerts/alerts.h"
#include "services/obd/car.h"
#include "services/cellular.h"
#include "services/cmd_class.h"
#include "services/e2ee/e2ee.h"
#include "services/e2ee/e2ee_crypto.h"
#include "services/fw_sig.h"
#include "services/gnss.h"
#include "services/wifiloc.h"
#include "services/immob/immob.h"
#include "services/local/local_link.h"
#include "services/mqtt_client.h"
#include "services/obd/obd.h"
#include "services/offline_store.h"
#include "services/ota.h"
#include "services/phone.h"
#include "services/uplink/uplink.h"
#include "services/power.h"
#include "services/reporter.h"

namespace cmd {

// Collects command output for MQTT replies.
class BufPrint : public Print {
 public:
  String s;
  BufPrint() { s.reserve(2048); }
  size_t write(uint8_t c) override { return write(&c, 1); }
  size_t write(const uint8_t* b, size_t n) override {
    if (s.length() < 6000) s.concat((const char*)b, min(n, 6000 - s.length()));
    return n;
  }
};

typedef void (*Handler)(int argc, char** argv, Print& out);
struct Command { const char* name; const char* usage; Handler fn; };

static bool eq(const char* a, const char* b) { return !strcasecmp(a, b); }

// USB console output: line-buffered, written through logx::usbWrite (one lock with the
// log lines of other tasks, short writes retried) - see core/usb_out_logic.h. Only the
// console task writes to it.
class ConsoleOut : public Print {
 public:
  size_t write(uint8_t c) override { return write(&c, 1); }
  size_t write(const uint8_t* p, size_t n) override { return lb_.put(p, n, sink); }
  void flush() override { lb_.flush(sink); }

 private:
  static void sink(const uint8_t* p, size_t n) { logx::usbWrite(p, n); }
  usbout::LineBuf<256> lb_;
};
static ConsoleOut s_con;

// ------------------------------------------------------------------ handlers
static void cHelp(int, char**, Print& out);

// Offline queue and settings storage (NVS) - what is waiting to be sent and how full
// the 20 KB settings partition is (a full NVS refuses new settings and pairing data).
static void printStorage(Print& out) {
  out.printf("queue: RAM %u  flash %lu records (%lu priority), %lu KB used of %lu KB queue capacity\n",
             (unsigned)bus::pending(), (unsigned long)offline::count(), (unsigned long)offline::priorityCount(),
             (unsigned long)(offline::bytes() / 1024), (unsigned long)(offline::capacityBytes() / 1024));
  nvs_stats_t st{};
  if (nvs_get_stats(nullptr, &st) == ESP_OK)
    out.printf("settings storage (NVS): %u of %u entries used, %u free\n", (unsigned)st.used_entries,
               (unsigned)st.total_entries, (unsigned)st.free_entries);
}

static void cStatus(int, char**, Print& out) {
  out.printf("%s %s (%s)  hw %s  up %lus  boot #%lu (%s)%s%s\n", FW_NAME, FW_VERSION, FW_BUILD, HW_REVISION,
             (unsigned long)(millis() / 1000), (unsigned long)sup::bootCount(), sup::resetReason(),
             sup::safeMode() ? "  SAFE MODE" : "", sup::otaPendingVerify() ? "  OTA-UNCONFIRMED" : "");
  out.printf("device id %s  clock %s (%lu)\n", cell::deviceId(), clockx::sourceName(), (unsigned long)clockx::now());
  if (sup::lastCrash()[0]) out.printf("last crash: %s\n", sup::lastCrash());
  cell::print(out);
  mqtt::print(out);
  gnss::print(out);
  obd::print(out);
  power::print(out);
  runtime::print(out);
  printStorage(out);
}

// Status LED (docs/STATUS_LED.md): what it shows now, or `led test` (lamp test R-G-B-W).
static void cLed(int argc, char** argv, Print& out) {
  if (argc > 1 && eq(argv[1], "test")) {
    led::lampTest();
    out.println("lamp test: red, green, blue, white");
    return;
  }
  if (argc > 1) {
    out.println("usage: led [test]");
    return;
  }
  led::print(out);
}

static void cNet(int argc, char** argv, Print& out) {
  if (argc > 1 && eq(argv[1], "sleeptest")) { cell::sleepTest(out); return; }
  cell::print(out);
}
static void cMqtt(int argc, char** argv, Print& out) {
  if (argc > 1 && eq(argv[1], "reconnect")) { mqtt::reconnectNow(); out.println("reconnecting"); return; }
  if (argc > 1 && eq(argv[1], "newpass")) {
    // remote password change (docs/MQTT_PROTOCOL.md): never print the password
    String err;
    if (argc == 3 && mqtt::setNewPassword(argv[2], err))
      out.println("new password stored (previous kept as fallback) - 'mqtt reconnect' to use it");
    else
      out.printf("error: %s\n", argc == 3 ? err.c_str() : "usage: mqtt newpass <password>");
    return;
  }
  mqtt::print(out);
}
static void cGnss(int, char**, Print& out) { gnss::print(out); }
static void cObd(int, char**, Print& out) { obd::print(out); }
static void cPids(int, char**, Print& out) { obd::printPids(out); }
static void cTasks(int, char**, Print& out) { sup::printTasks(out); }
static void cLocal(int, char**, Print& out) { local::print(out); }

// Console (remote: as cmdclass allows - it only creates test events): proves the reporting chain end to end (tracker -> flash queue -> MQTT
// -> portal console "Watchdog & recovery") after installation or a firmware change.
static void cSelftest(int argc, char** argv, Print& out) {
  if (argc < 2 || !eq(argv[1], "report")) { out.println("selftest report"); return; }
  sup::report("mcu", "test", "console self-test");
  LOGE("SUP", "self-test error (console)");
  out.println("watchdog + error test events queued (sent within 1 s, console: Watchdog & recovery)");
}

static void cCounters(int, char**, Print& out) {
  forEachCounter([&](const char* n, uint32_t v) { out.printf("%-20s %lu\n", n, (unsigned long)v); });
}

static void cDtc(int argc, char** argv, Print& out) {
  if (argc > 2 && eq(argv[1], "clear") && eq(argv[2], "confirm")) { obd::requestDtcClear(); out.println("DTC clear requested"); return; }
  if (argc > 1 && eq(argv[1], "clear")) { out.println("this erases fault codes in the car: 'dtc clear confirm'"); return; }
  if (argc > 1 && eq(argv[1], "read")) { obd::requestDtcRead(); out.println("DTC read requested"); return; }
  JsonDocument d;
  obd::dtcJson(d.to<JsonObject>());
  serializeJsonPretty(d, out);
  out.println();
}

// ---------------------------------------------------------------- factory station
// USB console only (cmd_class LOCAL). Used by the factory station program
// (servotrix_gps_factory_station, docs: web portal docs/FACTORY.md):
//   factory info            one line "FACTORY {json}": identity, memory, CAN, network,
//                           GNSS sky, supply, Wi-Fi radio, storage (1.3.2), public E2EE
//                           keys (1.4.0, e2ee {v,dk,ds,paired,...}) - raw values;
//                           the STATION applies the limits
//   factory finish confirm  end of line: logs + offline queue cleared, reboot. Keys, the
//                           pairing code and the provisioned config are kept.
// Ops data only: no position, no cell ids, no VIN; the pairing code is read separately
// (`e2ee pairing-code`) and never put into this JSON.
static void cFactory(int argc, char** argv, Print& out) {
  if (argc > 1 && eq(argv[1], "info")) {
    JsonDocument d;
    d["fw"] = FW_VERSION;
    d["hw"] = HW_REVISION;
    JsonObject chip = d["chip"].to<JsonObject>();
    chip["model"] = ESP.getChipModel();
    chip["rev"] = ESP.getChipRevision();
    char mac[18];
    uint64_t m = ESP.getEfuseMac();
    snprintf(mac, sizeof mac, "%02X:%02X:%02X:%02X:%02X:%02X", (uint8_t)m, (uint8_t)(m >> 8), (uint8_t)(m >> 16),
             (uint8_t)(m >> 24), (uint8_t)(m >> 32), (uint8_t)(m >> 40));
    chip["mac"] = mac;
    JsonObject mem = d["mem"].to<JsonObject>();
    mem["flash"] = ESP.getFlashChipSize();
    mem["psram"] = ESP.getPsramSize();
    mem["heap_free"] = ESP.getFreeHeap();
    mem["psram_free"] = ESP.getFreePsram();
    NetInfo n;
    cell::snapshot(n);
    d["imei"] = n.imei;
    d["iccid"] = n.iccid;
    d["modem"] = n.model;
    d["modem_fw"] = n.modemFw;
    JsonObject net = d["net"].to<JsonObject>();
    cell::toJson(net);
    net["mqtt"] = mqtt::connected();
    JsonObject can = d["can"].to<JsonObject>();
    obd::infoJson(can);
    obd::healthJson(can);
    gnss::toJson(d["gnss"].to<JsonObject>());
    // since 1.3.2 (desk test without SIM / OBD, web portal docs/FACTORY.md §3): Wi-Fi radio
    // + antenna (APs seen, strongest dBm; start a scan first with `gps wifi`) and storage
    wifiloc::factoryJson(d["wifi"].to<JsonObject>());
    JsonObject fs = d["fs"].to<JsonObject>();
    fs["ok"] = offline::ready();
    fs["cap"] = offline::capacityBytes();
    fs["used"] = offline::bytes();
    // since 1.4.0 (E2EE_PROTOCOL §4.2): the PUBLIC device keys, exactly as in MQTT
    // info.e2ee - the station sends dk/ds to the portal, so a tracker never online can
    // still be claimed over Bluetooth (its DS signature is checked against this record)
    e2ee::infoJson(d["e2ee"].to<JsonObject>());
    JsonObject sys = d["sys"].to<JsonObject>();
    sys["up_s"] = millis() / 1000;
    sys["boot"] = sup::bootCount();
    sys["reset"] = sup::resetReason();
    sys["safe"] = sup::safeMode();
    sys["errors"] = logx::errorCount();
    sys["crash"] = sup::lastCrash();
    // one block, not byte by byte through the serializer: the line is ~800 B and must
    // reach the station intact (it is parsed as JSON)
    String json;
    serializeJson(d, json);  // replaces the String's content - so the prefix is added after
    String line = "FACTORY " + json + "\r\n";
    out.write((const uint8_t*)line.c_str(), line.length());
    return;
  }
  if (argc > 2 && eq(argv[1], "finish") && eq(argv[2], "confirm")) {
    offline::clear();
    logx::purge();
    out.println("FACTORY finished - rebooting");
    out.flush();
    delay(200);
    sup::reboot("factory finish");
    return;
  }
  out.println("factory info | finish confirm   (USB console only, factory station)");
}

static void cQueue(int argc, char** argv, Print& out) {
  if (argc > 1 && eq(argv[1], "clear")) { offline::clear(); out.println("offline queue cleared"); return; }
  printStorage(out);
}

static void cLogs(int argc, char** argv, Print& out) {
  size_t n = argc > 1 ? constrain(atoi(argv[1]), 200, 5500) : 3000;
  std::unique_ptr<char[]> buf(new char[n + 1]);
  logx::tail(buf.get(), n + 1);
  out.print(buf.get());
}

static void cLog(int argc, char** argv, Print& out) {
  if (argc > 1) {
    String err;
    if (!config::set("log_level", argv[1], err)) out.println(err);
  }
  out.printf("log level %u (0 off 1 err 2 warn 3 info 4 debug 5 verbose/AT trace)\n", logx::level());
}

static void cConfig(int argc, char** argv, Print& out) {
  const char* sub = argc > 1 ? argv[1] : "list";
  char v[200];
  if (eq(sub, "list")) {
    size_t n;
    const CfgItem* it = config::items(n);
    for (size_t i = 0; i < n; i++) {
      config::valueStr(it[i], v, sizeof v);
      out.printf("%-16s = %-24s  %s\n", it[i].key, v, it[i].help);
    }
  } else if (eq(sub, "get") && argc > 2) {
    const CfgItem* it = config::find(argv[2]);
    if (!it) { out.println("unknown key"); return; }
    config::valueStr(*it, v, sizeof v);
    out.printf("%s = %s\n", it->key, v);
  } else if (eq(sub, "set") && argc > 2) {
    String val;
    for (int i = 3; i < argc; i++) { if (i > 3) val += ' '; val += argv[i]; }
    String err;
    if (config::set(argv[2], val.c_str(), err)) out.printf("%s saved (some settings apply after 'reboot')\n", argv[2]);
    else out.printf("error: %s\n", err.c_str());
  } else if (eq(sub, "reset") && argc > 2 && eq(argv[2], "confirm")) {
    config::factoryReset();
    out.println("config reset to defaults; reboot to apply");
  } else {
    out.println("config list | get <key> | set <key> <value> | reset confirm");
  }
}

static void cReboot(int, char**, Print& out) {
  // not here: this answer leaves only after the handler has returned
  out.println("rebooting in a few seconds");
  bus::event("reboot", "{\"why\":\"command\"}");
  sup::rebootSoon();
}

static void cSafe(int argc, char** argv, Print& out) {
  Preferences nv;
  nv.begin("sys", false);
  if (argc > 1 && eq(argv[1], "on")) { nv.putBool("safe", true); out.println("safe mode on next boot"); }
  else if (argc > 1 && eq(argv[1], "off")) { nv.end(); sup::clearSafeMode(); out.println("safe mode cleared; reboot to resume"); return; }
  else out.printf("safe mode %s\n", sup::safeMode() ? "ACTIVE" : "off");
  nv.end();
}

// AT passthrough (runs on the cellular task)
static void cAt(int argc, char** argv, Print& out) {
  if (argc < 2) { out.println("usage: at AT+CSQ"); return; }
  String line;
  for (int i = 1; i < argc; i++) { if (i > 1) line += ' '; line += argv[i]; }
  if (!line.startsWith("AT") && !line.startsWith("at")) line = "AT" + line;
  auto res = std::make_shared<String>();
  bool done = cell::exec([line, res](AtChannel& at) {
    AtResp r;
    At st = at.cmd(15000, &r, "%s", line.c_str());
    *res = String(r.buf) + (st == At::OK ? "OK" : st == At::ERROR ? String("ERROR ") + at.lastError() : "TIMEOUT");
  }, 20000);
  out.println(done ? *res : String("timeout waiting for modem task"));
}

static void cModem(int argc, char** argv, Print& out) {
  if (argc > 2 && eq(argv[1], "recover")) {
    cell::forceRecovery(atoi(argv[2]));
    out.println("recovery requested (1 pdp, 2 radio, 3 soft reset, 4 hard reset, 5 power cycle)");
  } else {
    cell::print(out);
    out.println("modem recover <1-5>");
  }
}

static void cRat(int argc, char** argv, Print& out) {
  if (argc < 2) { out.printf("rat_mode %ld (0 auto 1 lte 2 gsm)\n", (long)cfg().rat_mode); return; }
  if (eq(argv[1], "test2g")) {
    if (cfg().rat_mode != 0) { out.println("needs `rat auto`"); return; }
    cell::test2G();
    out.println("going to 2G as if 4G data had failed; looks for 4G again after 3 min");
    return;
  }
  int m = eq(argv[1], "lte") ? 1 : eq(argv[1], "gsm") || eq(argv[1], "2g") ? 2 : 0;
  cell::setRatMode(m);
  out.printf("network mode -> %s\n", m == 1 ? "LTE only" : m == 2 ? "GSM only" : "auto");
}

// SIM inbox counters only - numbers and text are E2EE-class (docs/MQTT_PROTOCOL.md "sms")
static void cPhone(int, char**, Print& out) { phone::print(out); }
static void cUssd(int argc, char** argv, Print& out) { phone::console(argc, argv, out); }

static void cGps(int argc, char** argv, Print& out) {
  if (argc < 2) { gnss::print(out); out.println("gps cold|warm|hot|power|agnss|lbs|wifi|net|sky"); return; }
  String how = argv[1];
  if (how == "sky") {  // diagnosis: satellites in view + signal strength now (GSV window)
    auto ok = std::make_shared<bool>(false);
    cell::exec([ok](AtChannel& at) { *ok = gnss::sampleSky(at); }, 10000);
    if (!*ok) out.println("gps sky -> no GSV data (engine off?)");
    gnss::print(out);
    return;
  }
  if (how == "wifi") {  // diagnosis: passive Wi-Fi scan now; `gps` shows the result ~3 s later
    auto ok = std::make_shared<bool>(false);
    cell::exec([ok](AtChannel&) { *ok = wifiloc::scanNow(); }, 5000);
    out.println(*ok ? "wifi scan started - run `gps` in a few seconds" : "wifi scan busy or radio failed");
    return;
  }
  if (how == "net") {  // diagnosis: ask geo_url now (cell + last Wi-Fi scan); outcome only, never the position
    auto code = std::make_shared<int>(-1);
    cell::exec([code](AtChannel& at) { *code = gnss::requestNet(at); }, 170000);
    out.printf("gps net -> %s\n", *code == 0 ? "ok - position updated" : *code == 1 ? "not found (no data for this place)"
                                                                     : "failed (off, no hints or no answer - see `gps`)");
    return;
  }
  if (how == "lbs") {  // diagnosis: cell-tower location now; prints the result code only
    auto code = std::make_shared<int>(-1);
    cell::exec([code](AtChannel& at) { *code = gnss::requestLbs(at); }, 30000);
    out.printf("gps lbs -> code %d (%s)\n", *code, *code == 0 ? "ok - position updated" : "see LBS result codes");
    return;
  }
  auto ok = std::make_shared<bool>(false);
  cell::exec([how, ok](AtChannel& at) {
    *ok = how == "agnss" ? gnss::requestAgnss(at) : gnss::restart(at, how.c_str());
  }, 70000);
  out.printf("gps %s -> %s\n", how.c_str(), *ok ? "ok" : "failed");
}

// ota: signed firmware update (docs/MQTT_PROTOCOL.md "OTA"). Remote = anything not typed on
// the USB console (plaintext MQTT, e2e/cmd): it must carry a valid signature for a newer
// version. The checks run here first so a refusal is answered at once.
static void cOta(int argc, char** argv, Print& out) {
  if (argc < 2) {
    out.println("ota <url> version=x.y.z size=<n> sha256=<hex> sig=<b64u>   (console also: [md5] [force])");
    return;
  }
  auto req = std::make_shared<ota::Request>();
  memset(req.get(), 0, sizeof(ota::Request));
  req->remote = &out != &s_con;  // the USB console is the only local Print
  if (strlen(argv[1]) >= sizeof req->url || strncmp(argv[1], "http", 4) || strchr(argv[1], '"')) { out.println("OTA refused: bad url"); return; }
  strlcpy(req->url, argv[1], sizeof req->url);
  bool haveSize = false, haveHash = false, haveSig = false, bad = false;
  for (int i = 2; i < argc; i++) {
    const char* a = argv[i];
    if (eq(a, "force")) req->force = true;
    else if (!strncmp(a, "version=", 8)) bad |= strlcpy(req->sig.version, a + 8, sizeof req->sig.version) >= sizeof req->sig.version;
    else if (!strncmp(a, "size=", 5)) { char* e; unsigned long v = strtoul(a + 5, &e, 10); bad |= *e != 0 || !v; req->sig.size = v; haveSize = true; }
    else if (!strncmp(a, "sha256=", 7)) { bad |= !fwsig::parseHex32(a + 7, req->sig.sha256); haveHash = true; }
    else if (!strncmp(a, "sig=", 4)) { bad |= !e2ee::crypto::b64uDecodeFixed(a + 4, req->sig.sig, fwsig::SIG_LEN); haveSig = true; }
    else if (strlen(a) == 32) strlcpy(req->md5, a, sizeof req->md5);
    else bad = true;
  }
  if (bad) { out.println("OTA refused: malformed argument"); return; }
  if (haveSize || haveHash || haveSig) {
    if (!(haveSize && haveHash && haveSig && req->sig.version[0])) { out.println("OTA refused: signed update needs version, size, sha256 and sig"); return; }
    req->hasSig = true;
  }
  if (req->remote) req->force = false;  // never from the network
  String why;
  if (!ota::check(*req, why)) { out.printf("OTA refused: %s\n", why.c_str()); return; }
  auto err = std::make_shared<String>();
  out.printf("OTA started: %s %s\n", req->sig.version[0] ? req->sig.version : "(no version)", req->hasSig ? "signed" : "UNSIGNED (console)");
  cell::exec([req, err](AtChannel& at) { ota::run(at, *req, *err); }, 30 * 60000UL);
  out.printf("OTA failed: %s\n", err->c_str());  // on success the device reboots before this
}

static void cCan(int argc, char** argv, Print& out) {
  if (argc > 2 && eq(argv[1], "sniff")) { obd::setSniff(eq(argv[2], "on")); out.printf("sniff %s\n", argv[2]); return; }
  if (argc > 1 && eq(argv[1], "rescan")) { obd::requestRescan(); out.println("rescan requested"); return; }
  if (argc > 1 && eq(argv[1], "sleeptest")) {  // sleep the TCAN4550 on purpose, wake it by RST
    uint32_t hold = argc > 2 ? strtoul(argv[2], nullptr, 10) : 0;
    obd::requestSleepTest(hold);
    out.printf("TCAN4550 asleep for %lu s, then RST wake...\n", (unsigned long)hold);
    for (uint32_t i = 0; i < (hold + 5) * 10 && !obd::sleepTestResult()[0]; i++) {
      delay(100);
      sup::feed();  // console task: long wait is expected
    }
    out.printf("can sleeptest -> %s\n", obd::sleepTestResult()[0] ? obd::sleepTestResult() : "no result (OBD task busy?)");
    return;
  }
  if (argc > 3 && eq(argv[1], "send")) {
    uint32_t id = strtoul(argv[2], nullptr, 16);
    uint8_t d[8] = {0};
    uint8_t n = 0;
    for (const char* h = argv[3]; h[0] && h[1] && n < 8; h += 2) { char b[3] = {h[0], h[1], 0}; d[n++] = strtoul(b, nullptr, 16); }
    out.println(obd::sendRaw(id, id > 0x7FF, d, n) ? "queued" : "queue full");
    return;
  }
  obd::print(out);
  out.println("can sniff on|off | rescan | sleeptest [hold_s] | send <hexid> <hexdata>");
}

// The full diagnosis is an E2EE command only: its result is a sealed e2e/diag report (the
// E2EE service routes "diag" with the command id to obd::diagCommand).
static void cDiag(int, char**, Print& out) {
  out.println("diag read | units are E2EE commands (e2e/cmd); the reports are sealed as e2e/diag, e2e/units");
}

static void cReport(int argc, char** argv, Print& out) {
  const char* w = argc > 1 ? argv[1] : "health";
  out.printf("report %s -> %s\n", w, report::send(w) ? "queued" : "unknown (loc|obd|dtc|health|info)");
}

// Live mode (docs/MQTT_PROTOCOL.md "Live mode"): `live <seconds>` (0 = stop), `live` = status.
static void cLive(int argc, char** argv, Print& out) {
  if (argc > 1) {
    char* end = nullptr;
    const long s = strtol(argv[1], &end, 10);
    if (!end || *end || s < 0) {
      out.printf("error: usage: live <0-%lu seconds>\n", (unsigned long)report::LIVE_MAX_S);
      return;
    }
    report::live((uint32_t)s);
  }
  const uint32_t left = report::liveRemainingS();
  if (left)
    out.printf("live %lus, loc every %lds\n", (unsigned long)left, (long)cfg().rpt_live_s);
  else
    out.println("live off");
}

// release <org-id>: staff released the tracker from its owner (E2EE_PROTOCOL.md §4 step
// 4b, since 1.3.0). Plaintext from the server, an org-signed e2e/cmd, or USB. Forgets the
// owner only when <org-id> is the pinned organization; the pairing code stays the same.
static void cRelease(int argc, char** argv, Print& out) {
  const bool byGroup = argc == 3 && !strcmp(argv[1], "grp");  // since 1.4.2; older: usage, nothing done
  if (argc != 2 && !byGroup) {
    out.println("release <org-id> | release grp <group-id>   (forget the owner; the label code stays valid)");
    return;
  }
  String r;
  e2ee::release(argv[argc - 1], r, byGroup);
  out.println(r);
}

static void cVer(int, char**, Print& out) {
  out.printf("%s %s built %s %s, hw %s\n", FW_NAME, FW_VERSION, __DATE__, __TIME__, HW_REVISION);
}

// clang-format off
static const Command COMMANDS[] = {
  {"help",     "list commands",                                   cHelp},
  {"status",   "everything at a glance",                          cStatus},
  {"net",      "cellular details | net sleeptest",                  cNet},
  {"led",      "status LED meaning | led test",                     cLed},
  {"mqtt",     "broker connection [reconnect|newpass <pw>]",     cMqtt},
  {"gnss",     "location / fix details",                          cGnss},
  {"gps",      "cold|warm|hot|power|agnss|lbs|wifi|net|sky",      cGps},
  {"phone",    "SIM inbox, SMS control / alerts, USSD: counters",  cPhone},
  {"wifi",     "known Wi-Fi summary (scan|seen|try|set|get|test|clear: E2EE only)", uplink::console},
  {"ussd",     "USSD test: ussd send *123# | reply 1 | cancel",   cUssd},
  {"obd",      "vehicle bus state",                               cObd},
  {"pids",     "live OBD-II values",                              cPids},
  {"dtc",      "fault codes [read | clear confirm]",              cDtc},
  {"diag",     "full vehicle diagnosis (E2EE only: diag read | units)",   cDiag},
  {"immobilize", "on | off | status (on/off: E2EE org or USB)",   immob::console},
  {"car",      "car profile summary (set|get|test|clear: E2EE only)", car::console},
  {"alerts",   "alert rules summary (set|get|clear: E2EE only)",  alerts::console},
  {"can",      "sniff on|off | rescan | send <id> <hex>",         cCan},
  {"tasks",    "task stacks, heartbeats, heap",                   cTasks},
  {"local",    "app local link: BLE / Wi-Fi sessions",            cLocal},
  {"counters", "telemetry counters",                              cCounters},
  {"queue",    "offline message queue [clear]",                   cQueue},
  {"logs",     "recent log lines [bytes]",                        cLogs},
  {"log",      "log level <0-5>",                                 cLog},
  {"config",   "list | get | set | reset confirm",                cConfig},
  {"at",       "send AT command to the modem",                    cAt},
  {"modem",    "modem info | recover <1-5>",                      cModem},
  {"rat",      "auto | lte | gsm | test2g",                       cRat},
  {"report",   "send now: loc|obd|dtc|health|info",               cReport},
  {"live",     "live map mode: live <seconds> (0 = stop)",         cLive},
  {"ota",      "<url> version= size= sha256= sig= signed update",  cOta},
  {"safemode", "on | off",                                        cSafe},
  {"reboot",   "restart the device",                              cReboot},
  {"factory",  "info | finish confirm (USB, factory station)",    cFactory},
  {"selftest", "report: test watchdog + error events to the portal", cSelftest},
  {"release",  "forget the owner (server release): <org-id> | grp <group-id>", cRelease},
  {"ver",      "firmware version",                                cVer},
  {"e2ee",     "info | pairing-code | bench | factory-reset confirm (USB)", e2ee::console},
};
// clang-format on

static void cHelp(int, char**, Print& out) {
  for (auto& c : COMMANDS) out.printf("  %-9s %s\n", c.name, c.usage);
}

// Lines up to 639 chars: a signed `ota` line (url + sha256 + sig) is ~350.
bool runLine(const char* line, Print& out) {
  if (strlen(line) >= 640) { out.println("line too long"); return false; }
  char buf[640];
  strlcpy(buf, line, sizeof buf);
  char* argv[12];
  int argc = 0;
  for (char* p = strtok(buf, " \t\r\n"); p && argc < 12; p = strtok(nullptr, " \t\r\n")) argv[argc++] = p;
  if (!argc) return true;
  CNT_INC(cmds);
  for (auto& c : COMMANDS) {
    if (eq(argv[0], c.name)) {
      c.fn(argc, argv, out);
      return true;
    }
  }
  out.printf("unknown command '%s' - try 'help'\n", argv[0]);
  return false;
}

bool runCaptured(const char* line, String& out) {
  BufPrint p;
  bool ok = runLine(line, p);
  out = p.s;
  return ok;
}

void handleRemote(const char* payload) {
  JsonDocument in;
  String id, line;
  if (payload[0] == '{' && !deserializeJson(in, payload)) {
    id = in["id"] | "";
    line = in["cmd"] | "";
  } else {
    line = payload;
  }
  BufPrint out;
  bool ok;
  String echo = line;
  if (line.startsWith("keyupdate ") || line.startsWith("osrotate ")) {
    // E2EE key material (public, signed): verified by the E2EE service, not the table
    bool ku = line.startsWith("keyupdate ");
    echo = ku ? "keyupdate" : "osrotate";
    LOGI("CMD", "remote: %s", echo.c_str());
    CNT_INC(cmds);
    String o;
    ok = ku ? e2ee::keyUpdate(line.c_str() + 10, o) : e2ee::osRotate(line.c_str() + 9, o);
    out.print(o);
  } else {
    // never echo / log a password (mqtt newpass, config set *pass*/*_pin)
    char safe[48];
    if (cmdclass::redact(line.c_str(), safe, sizeof safe)) echo = safe;
    LOGI("CMD", "remote: %s", echo.c_str());
    cmdclass::Cls cls = cmdclass::classify(line.c_str());
    // e2eOnly: immobilize on/off and diag never run from plaintext MQTT, even unpaired
    if (!cmdclass::allowedPlain(cls, e2ee::paired()) || cmdclass::e2eOnly(line.c_str())) {
      CNT_INC(cmd_refused);
      ok = false;
      out.printf("refused: %s command - %s", cmdclass::name(cls),
                 cls == cmdclass::LOCAL ? "USB console only" : "send it end-to-end encrypted (e2e/cmd)");
    } else {
      privacy::PlainRemoteScope scope;  // redact positions / VIN / cell ids in the output
      ok = runLine(line.c_str(), out);
    }
  }
  JsonDocument resp;
  if (id.length()) resp["id"] = id;
  resp["cmd"] = echo;
  resp["ok"] = ok;
  resp["ts"] = clockx::now();
  resp["out"] = out.s;
  String s;
  serializeJson(resp, s);
  bus::publish("cmd/resp", s.c_str(), 1, false, false);
}

// ------------------------------------------------------------------ console
static void consoleTask(void*) {
  // No hardware watchdog: a console command may wait for the cell task, up to 30 min for
  // an OTA (cmd "ota", cell::exec timeout) - the heartbeat limit is just above that.
  int hb = sup::registerTask("console", 35 * 60000UL, false);
  char line[640];
  size_t n = 0;
  uint32_t lastRx = 0;
  s_con.println("\nconsole ready - type 'help'");
  for (;;) {
    sup::beat(hb);
    while (Serial.available()) {
      lastRx = millis();
      char c = Serial.read();
      if (c == '\r' || c == '\n') {
        if (!n) continue;
        line[n] = 0;
        n = 0;
        s_con.printf("> %s\n", line);
        runLine(line, s_con);
        s_con.flush();  // an answer without a final newline goes out too
      } else if (c == 8 || c == 127) {
        if (n) n--;
      } else if (n < sizeof line - 1) {
        line[n++] = c;
      }
    }
    // 20 ms while someone is typing / a script is sending (2 s after the last byte), else
    // 200 ms: the console is idle nearly always, and fewer wake-ups let the CPU rest. (The
    // USB RX event would need Arduino's extra HWCDC event-loop task - not worth it here.)
    vTaskDelay(pdMS_TO_TICKS(millis() - lastRx < 2000 ? 20 : 200));
  }
}

void startConsole() { xTaskCreatePinnedToCore(consoleTask, "console", 8192, nullptr, 2, nullptr, 0); }

}  // namespace cmd
