# Fleet Tracker firmware – architecture

## Source tree
```
include/
  board_pins.h          all GPIO assignments (one place)
  fw_version.h          bump FW_VERSION on every release (x.y.z; OTA needs strictly newer)
  fw_signing_keys.h     public firmware signing keys FS.pub (signed OTA, max 4)
src/
  app/main.cpp          start-up order, task creation
  core/                 no hardware here
    config.*            runtime settings table (NVS) – console + MQTT editable
    log.*               logger + RAM ring buffer ("logs" command)
    counters.h          telemetry counters (X-macro, auto-serialised)
    runtime.*           runtime totals across restarts (NVS "rt", every 10 min + before reboot):
                        powered / active / parked / modem asleep, power-ons, since (1.1.12);
                        health.rt = ops part, active/parked only in sealed info (E2EE)
    clock.*             UTC clock, GNSS > network priority; a same-source time > 60 s behind
                        the running clock is refused (clock_logic.h) - since 1.1.10
    (services/gnss_fresh.h) a GNSS record is a fix only if its UTC advances with real time
                        between polls; 2 min standing still = frozen engine -> restart, counter
                        gnss_stale (1.1.11). Seen 2026-12-13: the A7672 engine repeated one record
                        (time + position) for 2 h, across ESP32 reboots - it was shown as a live
                        3D fix and pulled the clock back 2 h. One bad record is not a lost fix
                        (FixHold, 1.5.2): read again every 2 s, lost after 4 failed rechecks and
                        10 s without a live record; the fallbacks start only then
    dataclass.h         which messages are E2EE-class (never plaintext)
    privacy.*           log / output sanitizer while paired (no position, VIN, cell ids)
    msgbus.*            outgoing message queue (any task → cellular task)
    supervisor.*        watchdogs, safe mode, crash info, OTA confirm/rollback
  drivers/              hardware only, no policy
    at_channel.*        SIMCom AT parser
    modem_hw.*          PWRKEY / RESET / DTR / STATUS / RI
    tcan4550.*          CAN controller (SPI, M_CAN)
    status_led.*        RGB LED driver (brightness led_bright, lamp test)
    led_logic.*         LED language: colour = category, rhythm = detail (docs/STATUS_LED.md)
    wifi_radio.*        Wi-Fi arbiter: STA scans (wifiloc), known Wi-Fi (uplink) and the SoftAP (local link)
                        off = driver stopped; de-initialised only while BLE is off (with BLE
                        the deinit times out under Wi-Fi/BT coexistence and broke later scans)
  services/             behaviour
    cellular.*          network state machine, recovery, 4G→2G failover, delivery
    mqtt_client.*       the one server connection: A7672 native MQTT, or over a saved Wi-Fi
    uplink/             known Wi-Fi as second way to the server (1.7.0, MQTT_PROTOCOL "Known Wi-Fi")
      uplink_logic.*    pure C++: settings, when to scan / join / leave / retry mobile data (test/uplink_host)
                        and, since 1.8.0, the list to choose from + trying a network before it is saved
      uplink.*          glue: radio steps, NVS "wifinet", commands, test of saved networks
      wifi_net.*        esp-mqtt, HTTPS ranges (OTA), TLS check; big TLS buffers in PSRAM
      server_ca.h       Let's Encrypt roots the server is checked against
    gnss.*              location + fallback chain
    wifiloc*.*          passive ESP32-S3 Wi-Fi scan (no-fix hints + learning samples)
    netloc*.*           no fix: tracker asks geo_url (BeaconDB) for a position, src "net"
    ota.*               firmware download + install (signature / version / standstill checks)
    ota_phone.h         image a phone brings (§14.9): pieces, hash, when to restart (pure)
    gnss_filter.h       wrong jumps and weak fixes wait, jitter is no movement, antenna watch (pure)
    fw_sig.*            pure C++: signed-image verification, version compare, streaming SHA-256
    power.*             parked power saving (CPU 80 MHz while the ignition is off)
    offline_store.*     flash queue while offline: main + priority queue (offline_logic.h: record format, priority, dly)
    reporter.*          what to send and when (+ JSON builders)
    commands.*          console + remote command table
    cmd_class.h         command classes: ops / ops-admin / member / admin / local
    e2ee/               end-to-end encryption (tracker role of the portal's E2EE_PROTOCOL.md)
      e2ee_crypto.*     P-256, HKDF, AES-GCM, wrap, strict b64u (mbedTLS, host-testable)
      e2ee_proto.*      wire messages: pairing, bundles, keyx, envelopes, commands
      e2ee_engine.*     stateful rules: identity, pairing, keyupdate, DEKs, sealing,
                        E2EE commands, replay ring (pure C++, Platform interface)
      e2ee.*            device glue: NVS "e2ee", message bus sink, console, privacy
    obd/                isotp, pid_table, obd (protocol detect, polling, DTC, trips, diag glue)
      diag_engine.*     pure C++: full diagnosis sequence + decoders + JSON / size cap (host-testable)
      unit_scan.*   fault codes of all control units, read only, standing (1.8.0, DIAGNOSTICS.md §1b)
    immob/              immobilizer relay (web portal docs/DIAGNOSTICS.md §2)
      immob_engine.*    pure C++: off/pending/on state machine + safety rules (host-testable)
      immob.*           glue: config pin, GPIO, NVS "immob", 1 Hz samples, sealed event + info
    local/              local link app <-> tracker over BLE / Wi-Fi AP (E2EE_PROTOCOL.md §14)
      local_proto.*     pure C++: frames, handshake state machine, sealed session, adv tag (host-testable)
      local_link.*      glue: event queue, sessions per transport, bus tap, snapshot, live, cmd, wifi
      ble_link.*        NimBLE GATT server, rotating advertising tag + random address
      wifi_link.*       on-request SoftAP SVX-xxxx + TCP 7300 (TTL wifi_ap_ttl_s)
    alerts/             on-device alert rules (web portal docs/ALERTS.md)
      alert_engine.*    pure C++: config validation, geofences, rules, rate limits (host-testable)
      alerts.*          glue: NVS "alerts", 1 Hz samples from gnss/obd, sealed e2e/alert
  test_fw/              separate bench test build (env:modem_test)
test/e2ee_host/         host tests: vectors (test_e2ee) + engine handlers (test_engine), run.sh
test/alerts_host/       host test of the alert engine (test_alerts), run.sh
test/diag_host/         host test of the diagnosis (simulated 2-ECU vehicle, truncation, gate), run.sh
test/start_host/        host test of the start of a drive (positions every second), run.sh
test/immob_host/        host test of the immobilizer state machine, run.sh
test/fwsig_host/        host test of signed OTA (shared vector "firmware") + tools/fw_sign.py cross-check
test/local_host/        host test of the local link (shared vector "local", handshake, roles, tamper)
test/netloc_host/, test/wifiloc_host/  host tests of the network-location / Wi-Fi filters
tools/fw_sign.py        release signing: keygen / sign / verify (private key stays offline)
docs/                   this file, MQTT_PROTOCOL.md
```

## ESP-IDF build

Two PlatformIO envs build the same sources:

| env | framework | ESP-IDF configuration |
|---|---|---|
| `fleet_tracker` | Arduino-ESP32 2.0.17, prebuilt libraries | fixed (Arduino's: `-Os`, no power management, 16 KB I-cache) |
| `fleet_tracker_idf` | Arduino-ESP32 2.0.17 as a component of ESP-IDF 4.4.7 (the IDF those libraries come from) | ours: `sdkconfig.defaults` |

`fleet_tracker_idf` exists so the ESP-IDF configuration can be tuned (power management and
light sleep, compiler optimisation, caches). Its files: `CMakeLists.txt` (board defines for
Arduino's core too), `src/CMakeLists.txt` (all of `src/` except `src/test_fw/`),
`sdkconfig.defaults`, and `components/esp_littlefs` (git submodule pinned to 41873c2 =
esp_littlefs 1.14.1 / LittleFS 2.9, exactly what Arduino's prebuilt libraries contain, so the
offline queue partition keeps its on-flash format when switching builds either way).
`sdkconfig.fleet_tracker_idf` is generated from the defaults on the first build and then
wins - delete it after changing `sdkconfig.defaults`. Console `status` and the boot log name
the build (`idf` / `arduino`).

Stages, each flashed over USB and checked on the tracker before the next:
1. Parity: Arduino's own esp32s3 sdkconfig + qio_opi variant + 16 MB flash and our partition
   table. Only deliberate difference: PSRAM memory test at boot. Verified 2026-12-17 on
   OBD-V0.3: NVS (pairing, settings, alert rules), the LittleFS queue and the RTC
   last-moments record all carry over from the Arduino build; online, CAN, BLE, console.
2. Tuning (done 2026-12-17, measured with console `e2ee bench` at 240 MHz): `-O2` instead
   of `-Os`, and mbedTLS bignum in software (the RSA accelerator is slower for P-256).
   ECDSA sign 163 -> 114 ms, verify 324 -> 228 ms, ECDH 157 -> 110 ms (-30 %; these run per
   command, pairing and key announcement - SHA / AES-GCM stay on their accelerators, ~0.5 ms
   per 1 KB). Image 1.30 -> 1.54 MB, internal heap free 110 -> 105 KB. Rejected: 32 KB
   I-cache (+1.5 % for 21 KB RAM). The -O2 timing exposed a boot race in Arduino's
   attachInterrupt (fixed for both builds in 1.1.26: GPIO ISR service installed in setup()).
3. Memory (done 2026-12-17, console `tasks` on the parked tracker, after Wi-Fi scans):
   internal heap free 105 -> 128 KB, largest block 94 -> 119 KB, lowest since boot
   88 -> 127 KB. (a) Wi-Fi buffers sized for what Wi-Fi does here (passive scans and the
   app's small local-link frames, no throughput): static RX 8 -> 4, dynamic RX 32 -> 16,
   static TX 8 -> 4, A-MPDU / CSI / FTM off: +6 KB, which matters because with BLE up the
   driver stays initialised after the first scan (wifi_radio.cpp). (b) Long-lived buffers
   moved from static .bss to PSRAM (`core/psram.h`): MQTT RX payload 8 KB, alert engine
   4.5 KB, OBD values 2 KB, OTA block 2 KB: +16.7 KB, in both builds (static PSRAM .bss
   via EXT_RAM_ATTR is not supported on the S3 in IDF 4.4). Not moved: task stacks (a
   task with its stack in PSRAM must never run while the flash cache is off) and key
   material.
4. Next: power management + tickless idle (light sleep) with PM locks around the modem UART,
   CAN SPI and USB - after the parked current has been measured.

Both builds use bootloaders from the same IDF (4.4.7) and the same partition table, so an
OTA image of either kind is expected to run on a tracker flashed with the other - not yet
tested over the air: do that before the first ESP-IDF OTA rollout.

## Tasks
| task | core | prio | owns | heartbeat |
|---|---|---|---|---|
| cell | 0 | 5 | modem UART (exclusively): network, MQTT, GNSS, OTA, delivery, remote commands | 90 s |
| obd | 1 | 6 | TCAN4550 SPI | 60 s |
| app | 1 | 3 | reporting policy, LED | 30 s |
| local | 0 | 3 | local link sessions (BLE + TCP), live stream | 30 s |
| console | 0 | 2 | USB serial | 35 min heartbeat only (waits up to 30 min for an OTA) |
| loop | 1 | 1 | setup(), supervisor tick (12 KB stack, `SET_LOOP_TASK_STACK_SIZE`) | HW watchdog from the first line of setup() |

USB console output (since 1.1.15): every byte for the USB port - our logs, ESP-IDF component
logs (`esp_log_set_vprintf`) and console answers - goes through `logx::usbWrite`
(`core/log.cpp`): one lock, so lines never mix, written straight into the USB-Serial/JTAG
FIFO with partial writes accounted for. Arduino's HWCDC `write()` is not used for TX: its
interrupt handler drops the part of a 64 B chunk that does not fit the FIFO, which lost
pieces of long answers (`factory info`, `status`, `counters`) and broke the factory station
and `tools/provision_usb.py`. Console answers are line-buffered (`usbout::LineBuf`, pure
logic in `core/usb_out_logic.h`, host test `test/usbout_host`). A host that keeps the port
closed stalls one write for 250 ms; after that, lines are dropped at once until it reads
again, so logging never slows the tracker. RX stays with HWCDC (`Serial.read`).

Memory (ESP32-S3-WROOM-1-N16R8: 16 MB QIO flash, 8 MB octal PSRAM on GPIO 35-37 - never
board pins; `board_build.arduino.memory_type = qio_opi`). Internal SRAM is the scarce part
(~140 KB free at run time): task stacks, FreeRTOS objects, NimBLE pools, DMA buffers and
anything used while the flash cache is off stay there. `setupMemory()` lowers the PSRAM
malloc threshold from 4 KB (prebuilt sdkconfig) to 512 B, so JSON documents, strings and
message buffers go to PSRAM and do not fragment internal RAM. Guards: compile time
`-Wframe-larger-than=3072` (no big objects on stacks - the 1.1.7 boot loop was a 3.7 KB
alert `Config` temporary, twice nested, on the 8 KB loop stack); run time `sup::tick` -
task stack < 1 KB free -> `watchdog` mcu/stack_low, internal heap < 20 KB or no 4 KB block
for 30 s -> reboot "low heap"; health carries heap / heap_min / heap_blk / psram.

Flash layout (`partitions_tracker_16MB.csv`, since 1.1.13 for USB / factory flashing):
nvs 20 KB @0x9000 and otadata @0xe000 exactly as in `default_16MB.csv` (a USB reflash keeps
identity, pairing and settings), two 3 MB app slots (firmware ~1.3 MB), LittleFS 9.9 MB for
the offline queue, core dump 64 KB. A partition table cannot be changed over OTA: trackers
updated over the air keep the old layout (6.25 MB app slots, 3.4 MB LittleFS), and the
firmware sizes its queues from whatever partition it finds. NVS stays 20 KB on both:
health `nvs_used` / `nvs_total` and console `queue` / `status` show how full it is.

Rules that keep it stable:
- **Only the cell task touches the modem.** Other tasks use `cell::exec(job)`; it runs inline when already on the cell task.
- Shared state lives in its owning module behind a mutex; others call `snapshot()` / `toJson()`.
- No AT or SPI I/O while holding a state mutex.
- TCAN4550 must never sleep (PCB v0.3: WAKE pin not wired). RST (GPIO14) is the wake
  substitute: measured 2026-12-07 with console `can sleeptest [hold_s]` (sleep on purpose,
  then RST) - a 100 us pulse wakes it, SPI answers after 2 ms, also after 5 min asleep;
  `hardReset()` still escalates 100 us / 1 ms / 10 ms and waits up to 500 ms. Before 1.1.7
  the chip once stayed unreachable for minutes and RST pulses did not help - not plain
  sleep; the DEV_IR fault flags (UVSUP, UVIO, TSD, WDTO, WKERR, SMS) are now read before
  clearing and reported as `watchdog` can/fault, so a repeat shows the cause.
  `Tcan4550::keepAwake()` at begin() and every 30 s from the OBD task in every chip state:
  sleep-wake-error timer off (MODE bit 1 SWE_DIS), chip watchdog off (bit 3), flags read
  and cleared; a chip back at defaults -> can/chip_reset + re-detect; not answering ->
  no vehicle supply (below). Next PCB: wire WAKE (and nWKRQ) anyway.
- Vehicle supply (1.1.9, `obd.cpp` setVehiclePower): the TCAN4550's VSUP comes from OBD
  pin 16, the rest of the board may run on USB / bench power, and there is no ADC on VSUP -
  the chip is the sensor. Measured 2026-12-13 on the Insight: unplugging gives UVSUP, then
  SPI silence; plugging in gives a chip at register defaults. So: chip silent = `vehicle_power`
  `absent` (ops event, once, no warning; the 30 s "not found" is a LOGW, not an error),
  answering again = `present`; UVSUP latched at power-up is ignored; a lone UVSUP is re-checked
  after 3 s and reported (can/fault) only if the chip is still powered = a dip while plugged
  in (cranking). Silent for 2 min while GNSS shows driving >= 15 km/h = can/silent (chip or
  wiring fault: VSUP must be there in a running car). Health `obd.vpow`.
- No object > ~1 KB on a stack: static, member or heap (PSRAM). Reset big structs from a
  static empty instance, never `x = Big()`.
- Long waits call `sup::feed()` (the AT driver does this automatically).
- **Wait for events, do not poll** (FreeRTOS-native, 1.1.22). A task that waits for I/O
  blocks on a task notification given by the I/O event, always with a timeout cap so the
  watchdog is fed and deadlines hold, and always with a fallback to the old 1-tick polling:
  - CAN RX: TCAN4550 nINT (GPIO4, active low) -> `canIntIsr` (IRAM, counts + notifies the
    waiting OBD task) -> `Tcan4550::waitRx()`. Before sleeping it clears RF0N (W1C) and
    re-checks the FIFO, so a frame that arrived meanwhile is never missed. DEV_IE = 0: only
    M_CAN (RX, bus-off) drives nINT; device flags are read by keepAwake() every 30 s. While
    nINT is held low (a flag still set) it sleeps 1 tick; if the interrupt never fires
    (8 frames found after timeouts, 0 interrupts) it logs once and polls for good.
  - Modem UART: `HardwareSerial::onReceive` (Arduino's UART event task, every RX event:
    FIFO threshold or line idle) -> notifies the cell task waiting in `AtChannel::waitRx()`
    (readLine / readRaw, capped at 100 ms). The cell task's idle step waits there too, and
    `cell::exec()` notifies it, so URCs, incoming MQTT and queued jobs are handled at once;
    at least one tick per loop so a streaming modem cannot keep it spinning.
  - Console `obd` and `net` show the counters (interrupts / events, woken, timed out,
    polled, and NOT WORKING if a fallback took over).
  Only one task waits on each source (OBD task: CAN, cell task: modem). Other notifications
  are deliberate early wakes: `cell::exec()` and `bus` (every queued message, RAM or flash,
  `bus::setConsumer`) wake the cell task; OBD requests (DTC read/clear, rescan, raw TX,
  sleep test) wake the OBD task.
  - Idle waits (1.1.25, measured parked: cell ~20 -> ~5 wakes/s, OBD 20 SPI reads/s -> 1,
    local 20 -> 1): the cell task waits 250 ms when parked and connected (50 / 20 ms
    otherwise); the OBD task with the ignition off sleeps in `waitRx()` until a frame, a
    request, the next probe / keep-awake check or 1 s (GNSS movement check), then 50 ms
    for the burst to collect; with no chip (unplugged) it sleeps until the next try.
  - Local link: `post()` / `tap()` notify the local task after queueing, so BLE / TCP
    events and live-stream items are handled at once; its 10 / 50 ms step stays while the
    app's Wi-Fi AP is up or a session is open (polled TCP side, `wifilink::poll`), else 1 s.
  - Console: 20 ms while bytes arrive (2 s after the last one), 200 ms when idle.
- **Periodic loops use `waitPeriod()`** (`core/deadline.h`): `vTaskDelayUntil` for a fixed
  period without drift (app task 100 ms, loop task 1 s), but after an overrun it restarts
  the period and yields one tick instead of catching up with back-to-back runs. The Arduino
  loop task stays on purpose: it is the task registered with the hardware watchdog.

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
  Since 1.8.4 the identity is stored twice (`id`, `id2`) and the damaged copy is repaired from the
  other. A **paired** tracker whose identity cannot be read at all does not make a new one (its owner's
  certificate would no longer match): E2EE stays off until `e2ee factory-reset confirm` over USB.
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
- Parked guard (1.1.18, ALERTS.md §3.1): part of the engine; armed state + parked position
  in NVS key `gd` (survives reboot / unplug). A guard alert asks the glue for `live_min`
  minutes of live reporting; `alerts::tick` renews `report::live` (capped at 300 s per
  request) until then. The armed state is never logged or published in plaintext.

## Full diagnosis (data path)
```
e2e/cmd "diag read" ─→ e2ee::onCmd (member class) ─→ obd::diagCommand(id)      [cell task, no bus I/O]
     answers at once: "diag scheduled" | "no obd" | "ignition off" | "busy" (gate: 1 at a time, 1/min)
obd task (Running): r_diag ─→ runDiag ─→ diag::run (isotp requests: VIN, 03/07/0A, 01 01/41/30/31/4E/21/4D,
     02 frame 0, 09 00/0A/04/06, 06 MIDs; 45 s budget) ─→ diag::toJson (cap 7168 B, truncate mode06 then freeze)
     ─→ bus::publishPrivate("diag") ─→ sealed e2e/diag (QoS 1, offline-buffered)
ignition off / OBD disabled before it ran ─→ error-only report {"ts","req","errors":["ignition off"]}
```
- Exactly one report per accepted request; the gate is released after publishing.
- Responses refresh the "ECU silent" timer, so a long diagnosis does not look like ignition off.
- `isotp` matches the echoed PID / MID of modes 01, 02, 06, 09, so a late answer to an
  earlier request is never taken for the current one.
- Memory: one `diag::Report` on the heap (bounded by `MAX_*` in `diag_engine.h`), freed
  before the envelope is sealed. The sealed envelope (~9.7 KB) is the largest MQTT publish
  (`bus::MAX_PAYLOAD` 10000 B, A7672 limit 10240 B).

## Car profiles (data path)
```
e2e/cmd "car set" + args ─→ e2ee::execCommand ─→ car::command ─→ signature ─→ parse (reads only) ─→ LittleFS /car.bin
obd task: detect ─→ configurePolling (profile's answer ids into the CAN filter) ─→ VIN / cal ids ─→ car::setVin (hash)
     Running: runCar, one question per pass ─→ isotp::requestUnit ─→ Engine::result ─→ obd.car / info.obd.car (sealed)
```
- The engine (`car_engine`) is pure C++ and the counterpart of the portal's
  `tools/car_profile.py`; both run `docs/car-profile-vectors.json`.
- The CAN filter normally passes OBD answers only. Up to 16 further 11-bit ids get a filter
  each (list moved to the free message RAM at 0x220); without a profile it is as before.
- Before the first question of a drive `listenBeforeAsking` is silent for 1 s with the filter on
  the profile's request ids: an id the car uses itself is not asked. A bus-off suspends the
  profile for the rest of the drive.
- A silent maker-specific unit costs 300 ms at most once per `e` seconds and never counts as
  "ECU silent"; one that asks for more time gets it once (5 s).
- A new profile takes effect without a restart (generation counter → filter rewritten).

## Immobilizer (data path)
```
setup(): config::begin ─→ immob::begin: GPIO = released level ─→ NVS "immob" (on → engage, pending → wait)
e2e/cmd "immobilize on|off" (signer org) / "immobilize status" ─→ immob::command ─→ Engine (mutex)
app task 1 Hz (also safe mode): gnss speed (live fix ≤ 2.5 s; asked every second while a request is pending) + obd speed / rpm ─→ immob::tick ─→ Engine::step
   pending + stationary 10 s ─→ relay engaged ─→ changed(): bus::event("immobilizer") = sealed e2e/event
                                                           + report::sendVehicleInfo() (sealed info.immob)
```
- Only this module drives the relay pin; the wiring keys are local-class (USB console) and
  read once at boot; pins outside `immob::pinAllowed` are refused (treated as not fitted).
- Fail closed: no valid speed source = not stationary; `off` releases before saving and a
  failed save is retried every second; a `pending` that cannot be saved is refused.

## Local link (data path)
Near the vehicle the app talks to the tracker directly (web portal `docs/E2EE_PROTOCOL.md`
§14) - no cloud round trip, same E2EE guarantees:
```
app ── BLE (always, while paired) ─┐
app ── Wi-Fi AP + TCP 7300 (on request) ┴─> local::rx -> event queue -> task "local"
   -> Session: H1 hello -> H2 signed with DS -> H3 auth with GKs (current epoch, member)
      or OS (pinned version, admin) -> sealed frames (AES-GCM, per direction, counters)
   -> ready + snapshot (info, vehicle, loc, obd, dtc)
bus::publish / publishPrivate ── tap ──> {"t":"data"} to ready sessions (local only)
"cmd" -> cmdclass::allowedE2e(role) -> e2ee::execCommand (immobilizer rules unchanged)
```
- **Stored records** (`hist`, since 1.6.0, §14.8): the phone asks, the local task answers with
  up to ~7.6 KB of what waits in the offline queue (`offline::readAt` + `offline_logic::
  takeRecords`), sealed envelopes and `keyx` only, signed with DS. Reading removes nothing:
  the queue is emptied by the tracker's own replay over MQTT, and the server ignores what it
  already has. The place (`next`) belongs to the current boot.
- Paired adverts carry no name, only a tag that rotates every 15 min with a random static
  address; only key-group members can recognise the car.
- Unpaired (since 1.4.0, §14.7): adverts carry the claim tag (`0xFFFF‖0x02‖tag`, from the
  label's pairing key - only the label holder's app recognises it). The only message
  accepted is one plaintext `{"t":"pair","v":1,"req":<PairRequest>}`: checked by the E2EE
  engine like `fleet/<IMEI>/pair` (same 5/h limit), answered `{"t":"pair","v":1,"resp":..}`
  (link closed 2 s later) or `{"t":"err","e":"paired|rate|auth|proto|version|busy"}`. The
  PairResponse is also published on `pair/resp` (persisted) for the portal.
- Failed handshakes back off (2 s doubling to 60 s, `rate`); handshake 10 s, idle 60 s.
- One BLE and one TCP session at a time; frames ≤ 8192 B; queues bounded (events 96,
  tap 24 - a full queue drops and counts `local_drop`).
- Settings: `ble_en` (1), `ble_adv_ms` (1000; doubled while parked), `wifi_ap_ttl_s`
  (300). Wi-Fi scans pause while the AP is up. Console `local` shows sessions, roles,
  back-off and counters `local_sessions local_auth_fail local_drop local_cmds local_wifi_on local_hist`.

## Failover chains
| area | chain |
|---|---|
| Network | L1 PDP re-attach → L2 radio off/on → L3 `AT+CRESET` → L4 RESET pin → L5 power cycle with 2, 4, then 8 min pause (30 min before 1.5.4; a car that starts driving ends the pause). Resets to L0 after 5 min stable. |
| Radio (`services/net_logic.h`, since 1.5.4) | LTE data failing → force GSM (2G). The modem has one radio, so on 2G the tracker looks for LTE in short probes: after 3, 6, 12 min, then every `lte_retry_s` (15 min) - LTE only, at most 45 s for a cell and 150 s in all. MQTT connected on LTE = it stays there, 2G is dropped; otherwise back to 2G. Same when the modem took 2G by itself. 2G failing too **ends** the force: all networks are searched again (before 1.5.4 LTE was only retried while 2G was online: 6 h outages) |
| MQTT | at once on a new data session, then 3 s → 1 min with jitter (3 min after 10 failures) → fallback broker after 3 failures. TLS time 45 s first, then 75 s (2G: 150 / 300 s). From the 2nd failure the network is checked: DNS or the HTTP check without answer → escalation; both fine = broker side, no modem reset, but on LTE 2G is tried once an hour after 6 failures (3 on a weak signal: small packets pass where a TLS handshake does not) |
| Server link (1.7.0) | mobile data → after 60 s without server a saved Wi-Fi → mobile data again when it answers (asked after 10-60 min) or the Wi-Fi is gone. The AT wait hook (`onAtWait`) keeps the Wi-Fi and outgoing messages going while the modem blocks the cell task |
| Data | RAM queue → flash queue (main + priority for alerts/driving events/DTCs, each drops its own oldest; sized from the partition) → replay on reconnect, priority first, `dly` marker on late records |
| GNSS aid (1.8.1, `services/gnss_aid.h`) | AGPS data after `agnss_after_s` without fix, every 2 h (since 1.8.5 every hour with the ignition off, so that a drive does not begin with a download), at once after a cold start and when the ignition goes on without a fix (data > 75 min old); failures 5 → 120 min. Cold start only for a stuck engine: ≥ 5 satellites ≥ 30 dB-Hz (since 1.8.8: 28, going on at 25) for 10 min (since 1.8.9: 5 min) and no fix, at most every 6 h; since 1.8.8 also while driving without a fix (see "Found on a real drive") - never for a missing sky (until 1.8.0: after any 30 min without fix, which erased the data of cars parked indoors) |
| Start of a drive (1.8.1) | Leaving the parked state polls GNSS at once; `loc` is sent at once on ignition on and on the first fix. Driving without a fix: tower / network estimate every 60 s (standing: 300 s), which replaces the last fix as soon as that lies outside its circle. Since 1.8.5: a parked car whose bus talks again after 60 s of silence is asked every 5 s for 2 min (20 s before) and counts as not parked meanwhile, so GNSS and modem are ready (`WakePace`, listening only wakes nobody); the ignition is reported before the car's details are read (VIN etc., seconds); GNSS every second for the first minute; positions every second for `rpt_start_s` from the first movement (`services/start_logic.h`) |
| Location | GNSS → AGNSS assist → cell-tower LBS → last known (flash) + cell IDs in every message |
| Time | GNSS → network NITZ/CCLK → uptime (`up`) |
| CAN/OBD | passive listen → probe 500/250 k × 11/29-bit → bus-off recovery → re-detect → chip re-init |
| Firmware | task heartbeat → panic + core dump (every task's stack; boot event `stall` = task @ breadcrumb); 30 s HW watchdog on every working task, start-up and the supervisor loop → panic + core dump; internal heap < 20 KB or no 4 KB block for 30 s → reboot; no server connection for `offline_rb_min` (30 min since 1.5.3; 6 h before; while driving it waits for the stop, 6 h at most, so the trip is not cut) → modem off + tracker reboot; every recovery action → event `watchdog` (portal: "Watchdog & recovery", acknowledged by staff); crash loop → safe mode (auto-exits after 1 h stable; brownouts from engine cranking do not count); bad OTA → bootloader rollback; last moments before any reset (modem VBAT, 12 V supply, parked/active, CPU clock, modem phase/sleep, Wi-Fi use, heap) written to RTC RAM every second in two CRC-checked slots (`core/last_moments.h`) → next boot event `pre`, and `rtc_kept` when a power-on reset did not lose RTC RAM (supply dip / EN-pin pulse, not a real power loss; 1.1.24) |
| OTA | signature + newer version + standstill checked before download → 32 KB Range chunks, 3 tries each → size + SHA-256 checked before the slot becomes bootable → reboot in PENDING_VERIFY → confirmed on first MQTT success, else rollback after `ota_confirm_s` (1200 s; 300 s before 1.8.4, too short for a weak cell; also on crash loops). By phone without a server connection: 24 h, an authenticated app session counts too, and the `offline_rb_min` restart waits meanwhile |

## Power (parked)
The tracker sits on the permanent 12 V supply, so a parked car must not be drained and
parked control units must not be woken:
- **CAN**: ignition off = listen-only (no transmit). Probes wake ECUs, so they back off:
  `obd_off_probe_s` (60 s) doubling to `obd_off_max_s` (15 min); bus traffic (doors, key)
  or GNSS movement probes at once (≥ 20 s apart; ≥ 5 s for 2 min after a silent car woke up).
- **CPU**: `pwr_eco` = 1 → 80 MHz after 2 min ignition off without movement (APB stays
  80 MHz, so UART / SPI / Wi-Fi are unaffected); 240 MHz again as soon as OBD sees the
  ignition, GNSS sees movement or an OTA starts (`services/power.*`, `status` shows it).
- **Wi-Fi**: no-fix rescans in a parked car back off from `wifi_scan_s` doubling to 30 min.
- **Reports**: `rpt_park_s` (5 min) while parked; network geolocation asks once per place.
- **Battery mode** (1.1.19, web portal `docs/ALERTS.md` §3.2): the board has a backup
  battery (BQ25616 charger; ESP 3.3 V regulator and modem run from it). Without vehicle
  supply (`obd::vehicleSupply()` = absent: the CAN chip's VSUP comes from the vehicle)
  `power::parked()` is true whatever the vehicle does - 80 MHz, modem sleep, slow GNSS
  polling - and locations go out every `rpt_batt_s` (60 s). The supply's return is noticed
  within ~5 s (`Tcan4550::answers()` ID read every 5 s, full init every 30 s, 1.1.21). Live mode still wins (guard
  alert, open live map). Health `pwr` = `battery`. The alert engine raises `power_cut` /
  `power_restored` for the `power` rule or an armed guard.
- **Modem sleep** (`modem_sleep` = 1, verified on the A7672SA over LTE 2026-12-04):
  `AT+CSCLK=1`; while parked, MQTT connected, nothing queued and no OTA, the cellular
  task releases DTR after 2 s without AT traffic and the modem sleeps. It wakes by
  itself for network data and sends the URC (incoming command, MQTT lost) - commands
  still arrive (bench: 0.9-1.4 s, occasionally ~8 s with the LTE paging cycle). Every AT
  command wakes it first (`AtChannel::ensureAwake`: DTR low, "AT" until OK, ≤ 1.2 s);
  MQTT keep-alive runs in the modem's own stack. While parked the signal check runs every
  2 min (20 s when active) and GNSS is polled every `gnss_park_s` (30 s; towing is still
  seen within that). `net` shows releases / wakes / wake failures; `net sleeptest` checks
  that the modem really sleeps (DTR released → no answer to "AT").

## Vehicle identity
`obd` reads mode 09 PID 02 on every ignition on. Accepted: a 17-character VIN, or a
Japanese domestic-market frame number (`ZE4-1234567`, no VIN on JDM cars such as a 2019
Honda Insight). Padding (00 / spaces) is skipped; implausible answers are retried
60 s → 30 min.

## Adding things
- **Setting**: field in `Config` (config.h) + one line in `ITEMS` (config.cpp). Instantly editable via `config set`.
- **OBD PID**: one line in `pid_table.cpp`.
- **Counter**: one `X(name)` in `counters.h`; appears in `health.cnt`.
- **Command**: handler + one line in `COMMANDS` (commands.cpp) + its class in `cmd_class.h`; works on console and MQTT.
- **Alert rule**: kind in `alert_engine.h`, field + validation in `parseConfig`, evaluation in
  `Engine::step` (or an event hook), input in `alerts.cpp build()`; keep it in sync with the
  portal's `docs/ALERTS.md` and `tools/virtual_tracker.py`.
- **Diagnosis section**: a step in `diag::Runner` (diag_engine.cpp) + its JSON in `toJson`
  (keep the truncation order: mode06, then freeze) + a simulated-vehicle case in
  `test/diag_host`; mirror it in the portal's `tools/virtual_tracker.py` and `docs/DIAGNOSTICS.md`.
- **Message type**: builder in `reporter.cpp`, call `bus::publish("suffix", json)`. If it
  reveals position, vehicle identity or driving behaviour, classify it in `dataclass.h`
  (and add the type to the portal's envelope types) – it is then sealed automatically.
- **Manufacturer data** (doors, AC, …): a signed car profile, no firmware change (web portal
  `docs/CAR_PROFILES.md`; sign with `tools/fw_sign.py car`). For a quick look at one raw answer:
  `config set obd_custom 7E0:221234:30` sends UDS 22 1234 to ECU 0x7E0 every 30 s; the raw
  response appears in `obd.custom` for decoding on the server. Read-only services only
  (OBD 01 02 05 06 09, UDS 19 22, KWP 1A 21), at most one request per 2 s each; anything
  that could change the car (10 11 14 27 28 2E 2F 31 3B 34-37 ...) is refused at parse.

## Car safety (universal plug-in device)
What the tracker sends on a car's CAN bus, in every mode:
- detection: listen-only first at each bitrate; no transmit at a bitrate that shows bus
  errors; then a single-shot `01 00` (functional 0x7DF / 0x18DB33F1), no retransmission. Since
  1.8.3, only while the car is awake (traffic heard, or driving): if nobody answers, the same
  question to the engine unit alone (0x7E0 / 0x18DA10F1), and up to 3 tries when the frame lost
  against the car's own traffic. A car that never answers is then asked only every 5 min
- running: standard read-only OBD-II requests only (modes 01, 03, 07, 09, 0A; 02 and 06 in
  the on-demand full diagnosis), one request in flight, ISO-TP flow control
- ignition off: one probe at 60 s, doubling to every 15 min (12 V battery)
- the only writes: mode 04 clear DTC (owner command, ADMIN class) and the immobilizer relay
  (DIAGNOSTICS.md rules: never while moving); custom requests are read-only (above)
- car profile (since 1.5.0): only `01`, `21` and `22` reads to diagnostic addresses, only while
  the car is on; the parser cannot express anything else, also in a signed profile
- no termination resistor (the car's bus is already terminated at both ends)
- since 1.8.4 the bus that worked is remembered (NVS `obd`/`bus`) and tried first; it is doubted
  after a replug, a rescan or bus errors. The pause between searches survives a deliberate restart
  (RTC memory), so a car that does not answer is not asked again at every start (`BusMemory`,
  `ProbeWait` in `services/obd/obd_logic.h`);
- self-learning, no per-car setting: bitrate + 11/29-bit at detection, the ECU list from
  the `01 00` answers, supported PIDs from the ECU's bitmaps, VIN from whichever ECU
  answers `09 02` - all re-learned every drive (the tracker may move to another car)

## Vehicle compatibility
OBD-II over CAN (ISO 15765-4) only, which covers every car sold in the US since 2008 and
in the EU from about 2008–2010 (Toyota, Honda, BMW, Mercedes, Nissan, Hyundai, VW, Ford, …),
11- and 29-bit, 250/500 kbit/s. Older K-line (ISO 9141 / KWP2000) and J1850 cars need
extra transceiver hardware this board does not have. `info.obd.reply` tells the owner so.

Standard OBD-II gives powertrain/emissions data (speed, RPM, temperatures, fuel level on
most cars, faults, VIN, odometer on newer cars). Doors, locks, tyre pressure, exact fuel
level on some makes are **manufacturer-specific** – they need a car profile for the model.

## Is it our server? (since 1.8.6)

Over Wi-Fi the ESP32 checks the server's certificate and name. Over mobile data TLS runs in the
modem. `mqtt_client.cpp` stores the root certificate (ISRG Root X1) in the modem (`AT+CCERTDOWN`)
and connects in SSL context 1 with `authmode 1`. The rule is `netlogic::ServerCheck`: tried first;
while it has never worked, a failure leads back to context 0 without a check (as before 1.8.6) and
it is tried again after a day or a restart; **after the first success nothing else is accepted**
(NVS `srvcheck`, per server name). Health `mqtt.srv` = `checked` / `unchecked`.

* Not known until tried on hardware: whether this modem firmware accepts the certificate, and
  whether it compares the server's **name** (else any Let's Encrypt certificate passes).
* The broker's chain must lead to ISRG Root X1. Another issuer = firmware with its root first.

## Safe mode in two stages (since 1.8.6)

`safe_resets` abnormal resets: OBD, SMS control and known Wi-Fi off; **GNSS, positions, geofences and
the parked guard go on**. Two more crashes: GNSS and alerts off too (`sup::bareMode`), only the
connection, commands and updates remain. Back to normal after 1 h without trouble.

## Found on a real drive (since 1.8.8)

Three faults seen on 2027-01-01, each with host tests:
- **The engine was shown off for whole drives.** `passiveListen()` took a receive error counter
  above 0 as "wrong bitrate, do not transmit". The counter survives a new configuration, and on a
  silent bus nothing lowers it: a few errors when the car fell asleep blocked every later
  question. Only errors that happen while listening count now (`obd::listenErrors`).
- **The GNSS receiver was stuck after days in a garage** (good signals, no fix). The cold start
  now forgives one weaker sample and begins at C/N0 28 instead of 30; a vehicle that moves for
  5 min with no fix for 15 min gets one whatever the signal, at most every 2 h (`gnss::Aid`).
- **A parked vehicle "moved"**: a weak receiver reports 5-15 km/h. With the engine not known to run,
  a speed counts only after two fixes at least 60 m (40 m x HDOP if worse) from its place;
  without way for 3 min it stands again (`gnss::MoveCheck`). Until then `loc` has `spd` 0 and
  `mv` false. The immobilizer and the restart after an update use the receiver's own speed
  (`LocInfo::rawKmh`): when in doubt the vehicle moves.

## Second real drive (since 1.8.9)

2027-01-01 evening, fw 1.8.8: a whole drive without a position although 7-19 satellites were heard.
The cold start came after the drive and brought the fix in 3 min. And the engine was noticed up to
5 min late: a silent parked car is asked every 15 min only.
- **Stuck receiver while the engine is on** (`gnss::Aid`): at least 5 satellites at C/N0 22 for 2 min,
  the engine on for 2 min and no fix for 10 min = cold start, moving or not, at most once an hour.
- **A restart does not start the waiting again**: the receiver runs on in the modem. Time without a
  fix, driving time and the last cold start stay in RTC memory (`Aid::kept` / `restore`), used only
  when the receiver is found switched on.
- **Leaving the garage** (`obd::LeaveHint`): with no fix, clearly more satellites than usual at this
  place or a mobile cell never used here = the car is asked at once and once more after 30 s.
  Asking every few minutes instead was rejected: a question can wake the control units, and a
  car parked for weeks would lose its battery. Hints that follow each other wait 1 ... 15 min.
- **The reason for a missing position** is in health `gnss.why`.
- **`reboot` answers first** (`watch::Restart`, done by `sup::tick`): the restart waits until the
  answer has left the send queue, 3 s at least and 10 s at most.

## A drive after a night in a garage (since 1.8.12)

2027-01-02, fw 1.8.11: 12 min of city traffic without a position; the receiver heard 3-4 satellites at
C/N0 18-24, below every limit above. A cold start after the drive brought the fix in 75 s.
- **Cold start when the engine goes on** (`gnss::Aid`), if there was no fix for 2 h and the tracker is
  online, so that fresh assistance data is downloaded right after it. Once per drive, not within an
  hour of another cold start. If it did not help (still inside), the rules for a stuck receiver may
  do it once more after 15 min, then once an hour.
- **Heard** now means 4 satellites at C/N0 18 (before: 5 at 22), only with the engine on.
- **Under way** (`gnss::UnderWay`: the wheels turned in the last 3 min) instead of "moving at this
  moment": without a fix the Wi-Fi is scanned every 45 s and the place asked every minute, failures
  are repeated after 5 min at the latest. Before, a red light at the wrong moment meant 5 min.

## Which control unit is asked (since 1.8.11)

Until 1.8.10 live values came from one unit, the lowest address that answered. With 29-bit ids this
need not be the engine: a hybrid's unit 0E comes before the engine's 10, and the engine's values (air
flow, intake air, fuel) were never asked. Suspected on the user's Honda Insight, 2027-01-02. Now (`engineFirst`, `PidUnits` in
`services/obd/obd_logic.h`):
- the engine unit (0x7E8 / 0x18DAF110) comes first; if only others answered the general question, it
  is asked once by its own address at the start of a drive;
- every unit that answered is asked which values it has; each value comes from the first unit that has
  it, so the others only fill gaps. The questions are the same read-only mode 01 ones;
- only the main (first) unit decides whether the car is on. If it gives no engine speed, the unit that
  does becomes the main one;
- "not available now" (NRC 31) pauses a value for a minute instead of ending it for the drive; a value
  another unit misses is paused too.

Fuel without an air flow sensor: with the engine size set (`config set engine_cc 1500`) the air flow is
worked out from the absolute load (PID 43), else from intake pressure and temperature (`airFlow`). It is
always reported as an estimate. The setting belongs to the car: change it when the tracker moves.

## Night restart (since 1.8.10)

Once every night between 3:00 and 4:00 local time (`night_rb_h`, `tz_min`) the modem (AT+CRESET, GPS
receiver included) and then the tracker restart, so both start fresh (`core/night_logic.h`, done by
the cellular task). The user asked for it on 2027-01-02. Every tracker has its own minute, from its
IMEI, so they do not all reconnect together. It happens only when **all** of this is true, else it
waits until the end of the hour and then for the next night:
- parked for 30 min, on vehicle power, no movement;
- connected to the server and both queues empty;
- at least 6 h since the last start;
- no update running, waiting or unconfirmed, no safe mode, no phone connected directly, no live map;
- immobilizer off: its relay is released for a moment while the processor starts.

The tracker is away for a minute or two. The parked guard keeps its place and state (flash). It is
reported as `boot` with `why` = `planned restart` and is no recovery. The modem is not switched off:
PWRKEY could leave it off, and the board cannot cut its supply.

## When only our server is away (since 1.8.7)

On 2026-12-29 all trackers lost the server for 85 min. The internet worked, yet they reset their
modems and restarted every 30 min. Now, while the HTTP check answers 204:

* the hourly 2G attempt that fails too leads back to all networks **without** a recovery step, and
  a 4G probe that finds working internet stays on 4G (`RatPolicy::serverTrial`);
* `offline_rb_min` counts for the first restart only (it clears a stuck modem client); the next
  waits 2 h, later ones 6 h (`watch::offlineLimitMin`, counter in RTC memory, cleared by a
  connection). Without internet nothing changes;
* event `mqtt_fail` says why.
