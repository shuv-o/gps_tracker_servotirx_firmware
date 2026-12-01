# Fleet Tracker firmware – architecture

## Source tree
```
include/
  board_pins.h          all GPIO assignments (one place)
  fw_version.h          bump FW_VERSION on every release
src/
  app/main.cpp          start-up order, task creation
  core/                 no hardware here
    config.*            runtime settings table (NVS) – console + MQTT editable
    log.*               logger + RAM ring buffer ("logs" command)
    counters.h          telemetry counters (X-macro, auto-serialised)
    clock.*             UTC clock, GNSS > network priority
    dataclass.h         which messages are E2EE-class (never plaintext)
    privacy.*           log / output sanitizer while paired (no position, VIN, cell ids)
    msgbus.*            outgoing message queue (any task → cellular task)
    supervisor.*        watchdogs, safe mode, crash info, OTA confirm/rollback
  drivers/              hardware only, no policy
    at_channel.*        SIMCom AT parser
    modem_hw.*          PWRKEY / RESET / DTR / STATUS / RI
    tcan4550.*          CAN controller (SPI, M_CAN)
    status_led.*        RGB LED patterns
  services/             behaviour
    cellular.*          network state machine, recovery, 4G→2G failover, delivery
    mqtt_client.*       A7672 native MQTT
    gnss.*              location + fallback chain
    ota.*               firmware download + install
    offline_store.*     flash queue while offline
    reporter.*          what to send and when (+ JSON builders)
    commands.*          console + remote command table
    cmd_class.h         command classes: ops / ops-admin / member / admin / local
    e2ee/               end-to-end encryption (tracker role of the portal's E2EE_PROTOCOL.md)
      e2ee_crypto.*     P-256, HKDF, AES-GCM, wrap, strict b64u (mbedTLS, host-testable)
      e2ee_proto.*      wire messages: pairing, bundles, keyx, envelopes, commands
      e2ee_engine.*     stateful rules: identity, pairing, keyupdate, DEKs, sealing,
                        E2EE commands, replay ring (pure C++, Platform interface)
      e2ee.*            device glue: NVS "e2ee", message bus sink, console, privacy
    obd/                isotp, pid_table, obd (protocol detect, polling, DTC, trips)
    alerts/             on-device alert rules (web portal docs/ALERTS.md)
      alert_engine.*    pure C++: config validation, geofences, rules, rate limits (host-testable)
      alerts.*          glue: NVS "alerts", 1 Hz samples from gnss/obd, sealed e2e/alert
  test_fw/              separate bench test build (env:modem_test)
test/e2ee_host/         host tests: vectors (test_e2ee) + engine handlers (test_engine), run.sh
test/alerts_host/       host test of the alert engine (test_alerts), run.sh
docs/                   this file, MQTT_PROTOCOL.md
```

## Tasks
| task | core | prio | owns | heartbeat |
|---|---|---|---|---|
| cell | 0 | 5 | modem UART (exclusively): network, MQTT, GNSS, OTA, delivery, remote commands | 90 s |
| obd | 1 | 6 | TCAN4550 SPI | 60 s |
| app | 1 | 3 | reporting policy, LED | 30 s |
| console | 0 | 2 | USB serial | – |
| loop | 1 | 1 | supervisor tick | – |

Rules that keep it stable:
- **Only the cell task touches the modem.** Other tasks use `cell::exec(job)`; it runs inline when already on the cell task.
- Shared state lives in its owning module behind a mutex; others call `snapshot()` / `toJson()`.
- No AT or SPI I/O while holding a state mutex.
- Long waits call `sup::feed()` (the AT driver does this automatically).

## End-to-end encryption (data path)
```
reporter/obd/events ─ bus::publish("loc"…) ─┐ dataclass: E2EE-class?
                                            ├─ no ─→ RAM queue → MQTT (or flash while offline)
                                            └─ yes → PrivateSink = e2ee engine
                                                     paired?  no → withheld (e2ee_withheld)
                                                              yes → seal (DEK, kid, s) → bus "e2e/<type>"
MQTT in (cell task): cmd ─→ commands (keyupdate/osrotate → e2ee; class gate)
                     pair ─→ e2ee::onPair      e2e/cmd ─→ e2ee::onCmd → class check → runCaptured → e2e/cmdresp
```
- Keys live in NVS namespace `e2ee`; private scalars and the pairing code are loaded only
  for the operation that needs them and wiped after; RAM keeps public keys + the current DEK.
- The engine (`e2ee_engine.cpp`) is pure C++ behind a `Platform` interface (storage,
  publish, clock, buffer state, counters) so pairing, keyupdate, DEK rotation, sealing and
  commands are tested on the host (`bash test/e2ee_host/run.sh`).
- One recursive mutex; command execution and `stateChanged` (info publish) run outside it,
  so a long command (OTA) never blocks sealing on other tasks.
- `e2ee::begin()` runs in `setup()` before GNSS/OBD (so their first log lines are already
  sanitized) with the SAR-ADC entropy source enabled (`bootloader_random_enable`) while the
  DRBG is seeded and a first-boot identity is generated.
- DEK rotation (wrap + ECDSA, tens of ms) normally runs on the cell task (`e2ee::tick`);
  the first envelope after boot / the 2^20 limit may trigger it on the sealing task.

## On-device alerts (data path)
```
e2e/cmd "alerts set" + args ─→ e2ee::onCmd ─→ alerts::command ─→ validate (fail closed) ─→ NVS "alerts"
app task 1 Hz: gnss snapshot + obd (ign, speed, ecu_volt, DTC seq, harsh seq) ─→ alerts::tick
   ─→ Engine::step / onHarsh / onDtcRead (only while paired) ─→ rate limit ─→ bus::publishPrivate("alert")
   ─→ sealed e2e/alert (offline-buffered)
```
- The engine is pure C++ (no Arduino/NVS) with a `Platform` interface; durations and rate
  limits use the uptime, alert `ts` the wall clock. Fence sides and the DTC baseline are
  persisted (only on change); episodes and rate limits are RAM-only.
- Bounded memory: one Config (~3.6 KB, coordinates as int32 micro-degrees) + ~0.2 KB state;
  `alerts set` briefly allocates a second Config and the JSON parse (input ≤ 4096 B).
- Inbound size: the MQTT RX buffer is 8 KB (a 4 KB config is a ~6 KB CmdEnvelope).

## Failover chains
| area | chain |
|---|---|
| Network | L1 PDP re-attach → L2 radio off/on → L3 `AT+CRESET` → L4 RESET pin → L5 power cycle with 2…30 min backoff. Resets to L0 after 5 min stable. |
| Radio | LTE data failing → force GSM (2G) → retry LTE every `lte_retry_s`; kept if MQTT reconnects within 4 min |
| MQTT | backoff 5 s → 5 min with jitter → fallback broker after 3 failures → network escalation only if DNS also fails (a broker outage never resets the modem) |
| Data | RAM queue → flash queue (2.5 MB, oldest dropped first) → replay on reconnect |
| Location | GNSS → AGNSS assist → cell-tower LBS → last known (flash) + cell IDs in every message |
| Time | GNSS → network NITZ/CCLK → uptime (`up`) |
| CAN/OBD | passive listen → probe 500/250 k × 11/29-bit → bus-off recovery → re-detect → chip re-init |
| Firmware | task heartbeat → reboot; 30 s HW watchdog → panic + core dump; crash loop → safe mode (auto-exits after 1 h stable; brownouts from engine cranking do not count); bad OTA → bootloader rollback |

## Adding things
- **Setting**: field in `Config` (config.h) + one line in `ITEMS` (config.cpp). Instantly editable via `config set`.
- **OBD PID**: one line in `pid_table.cpp`.
- **Counter**: one `X(name)` in `counters.h`; appears in `health.cnt`.
- **Command**: handler + one line in `COMMANDS` (commands.cpp) + its class in `cmd_class.h`; works on console and MQTT.
- **Alert rule**: kind in `alert_engine.h`, field + validation in `parseConfig`, evaluation in
  `Engine::step` (or an event hook), input in `alerts.cpp build()`; keep it in sync with the
  portal's `docs/ALERTS.md` and `tools/virtual_tracker.py`.
- **Message type**: builder in `reporter.cpp`, call `bus::publish("suffix", json)`. If it
  reveals position, vehicle identity or driving behaviour, classify it in `dataclass.h`
  (and add the type to the portal's envelope types) – it is then sealed automatically.
- **Manufacturer data** (door, fuel on some makes, …): no firmware change –
  `config set obd_custom 7E0:221234:30` sends UDS 22 1234 to ECU 0x7E0 every 30 s; the raw
  response appears in `obd.custom` for decoding on the server.

## Vehicle compatibility
OBD-II over CAN (ISO 15765-4) only, which covers every car sold in the US since 2008 and
in the EU from about 2008–2010 (Toyota, Honda, BMW, Mercedes, Nissan, Hyundai, VW, Ford, …),
11- and 29-bit, 250/500 kbit/s. Older K-line (ISO 9141 / KWP2000) and J1850 cars need
extra transceiver hardware this board does not have.

Standard OBD-II gives powertrain/emissions data (speed, RPM, temperatures, fuel level on
most cars, faults, VIN, odometer on newer cars). Doors, locks, tyre pressure, exact fuel
level on some makes are **manufacturer-specific** – use `obd_custom` requests per model.
