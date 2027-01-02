# Fleet Tracker – MQTT protocol

Transport: the A7672SA's **built-in MQTT client** (`AT+CMQTT*`). It works the same on
LTE and on 2G (GPRS/EDGE). All payloads are compact JSON (UTF-8).

## Provisioning (required before the tracker connects)

Secure defaults: broker `mqtt.tracker.shuvoo.com`, port `1883`, **TLS on**. The tracker
does **not** connect until it has credentials - it never connects anonymously and never
to a public broker (that would leak location and VIN). Set over the USB console:

```
config set mqtt_user <IMEI>
config set mqtt_pass <password from the Servotrix console>
```

Until then `status` / `health` show `err: "no MQTT credentials (mqtt_user/mqtt_pass)"`.
A missing configuration is *not* treated as a network failure (no modem recovery).
`mqtt_tls 0` is for lab brokers only and logs a warning.

### Live mode (`live <seconds>`)
While someone has the portal's live map open, the portal sends the plaintext ops-admin
command `{"id":"live-<ts>","cmd":"live 60"}` to each online tracker on the page, and sends it
again every 30 s while the page stays visible (web portal `docs/SYSTEM_DESIGN.md` §10.2).
For `seconds` (max 300, `live 0` = stop) the tracker:
- sends `loc` (sealed `e2e/loc` once paired, as always) every `rpt_live_s` (default **1 s**,
  at least 3 s on 2G), moving or parked. Only while MQTT is connected: live points are
  **not** stored offline, because a late live point is useless.
- never counts as parked. GNSS polls every second, the modem does not sleep, and the CPU is not
  slowed. When live mode ends, the normal policy (`rpt_move_s` / `rpt_park_s`) resumes.
Answer: `"live 60s, loc every 1s"` / `"live off"`. `live` alone = status (ops read).
Privacy: the command carries no data; the content stays E2EE. The server learns only that
someone watches the map, which it knows anyway from the HTTP requests.
Cost: about 0.4-1 KB per second per watched tracker (≈ 1.5-3.5 MB per hour of watching).

### Start of a drive (since 1.8.5)
From the first movement after the ignition went on, the tracker sends `loc` every `rpt_live_s`
(2G: at least 3 s) for `rpt_start_s` (default **180 s**, 0 = off), whether or not the map is open
(`services/start_logic.h`). Same message as always. On cars whose ignition can not be read a start
is movement for 2 s after standing for 5 min. Only with a satellite fix, while moving and
connected; the extra positions are not stored offline, the normal ones (`rpt_move_s`) are.
Cost: about 0.1-0.2 MB per start. Portal and app need nothing for it.

### Remote password change (`mqtt newpass`)

The device password can be changed without physical access. The design rule: **no step
may lock the tracker out** - at every moment it holds a password the portal accepts.

1. Portal (console → device → *Change password remotely*, tracker online): generates a
   new password and keeps it as **pending**; the current password stays valid.
2. Portal → `cmd` (plaintext, ops-admin, QoS 1), in this order:
   `{"id":"cred-<n>","cmd":"mqtt newpass <new>"}` then `{"id":"cred-<n>-rc","cmd":"mqtt reconnect"}`.
3. Tracker: `mqtt newpass` keeps the password it is **connected with right now** (proven
   good) as `mqtt_pass_old`, stores the new one as `mqtt_pass` (NVS), replies `ok`.
   `mqtt reconnect` reconnects with the new password.
4. Portal: the first login with the pending password promotes it (the old one stops
   working at that moment). Until then both passwords are accepted.
5. Tracker after the reconnect, event `mqtt_cred` (ops):
   * `{"state":"confirmed"}` - the new password was accepted; `mqtt_pass_old` is erased;
   * `{"state":"rolled_back"}` - 3 consecutive CONNECT failures with the new password,
     then a successful login with `mqtt_pass_old`: the tracker goes back to the old
     password for good (`mqtt_pass` = old, `mqtt_pass_old` erased). The portal still shows
     the change as pending; the operator cancels or retries it.

Rules: the password is 8-63 characters of `A-Z a-z 0-9 - _ . ~` (it is placed in quotes
in `AT+CMQTTCONNECT`); anything else is refused and nothing changes. The new password is
**never echoed**: the reply, the device log and `config get` show `***`
(`cmdclass::redact`, also for `config set <secret key>`). The portal keeps only hashes;
the outbox row with the password is blanked once it has been published or has failed.

Topic layout: `<topic_root>/<device_id>/<suffix>`

- `topic_root` – config `topic_root` (default `fleet`)
- `device_id` – modem IMEI (e.g. `860710056784732`)

Subscribe on the server to `fleet/+/#`.

## Common fields

| field | meaning |
|---|---|
| `ts` | UTC epoch seconds (from GNSS, else network time; `0` = clock unknown yet) |
| `up` | device uptime in seconds (always valid; use with `ts=0` messages) |

Messages produced while offline are stored in flash and **replayed oldest-first**
after reconnect, so `ts` can be in the past. Order by `ts`, not by arrival time.

### Offline queue (since 1.1.13; `src/services/offline_logic.h`, `offline_store.cpp`)

* **Two queues** in LittleFS. *Priority*: sealed `e2e/alert`, `e2e/event` (ignition,
  trips, harsh driving), `e2e/dtc`, `e2e/sms` and `e2e/call` (1.1.28), `e2e/ussd` (1.2.0) - small and rare, the ones an owner must not lose.
  *Main*: everything else (positions, OBD, info, health, plaintext ops events - a crash
  loop's thousands of `boot` events must not push alerts out). After reconnect the
  priority queue is sent first, then the main queue, each oldest-first.
* **Capacity** follows the LittleFS partition: 75 % of it in 32 KB segments, 15 % of those
  for the priority queue. Original layout (3.4 MB): ~2.2 MB main + ~0.4 MB priority;
  factory layout since 1.1.13 (`partitions_tracker_16MB.csv`, 9.9 MB): ~6.3 MB + ~1.1 MB.
  A full queue drops **its own** oldest segment (counters `q_dropped`, `q_prio_dropped`).
  Rough reach on the original layout: parked (position + health every 5 min) ~10 days,
  driving ~15-20 h; the factory layout about three times that.
* **Delay marker `dly`**: every record carries the device time it was queued. A record
  replayed 120 s or more later gets `"dly":<seconds>` as the **first key of its JSON**
  (plaintext, also on sealed envelopes - outside the ciphertext and the AAD). It says
  only how late the message is; the server uses it to word notifications ("delayed
  alert") and to skip SMS for alerts over 1 h old (docs/ALERTS.md). It is untrusted
  metadata: the true time is `ts` inside the payload / ciphertext. Not added when the
  clock was unknown at queue time or now (`dly` absent = not delayed or unknown).
* **Hand-over to a phone** (since 1.6.0): while a member's app is connected directly, it copies
  the waiting sealed records and can bring them to the server before the tracker is online
  again (web portal `docs/E2EE_PROTOCOL.md` §14.8). The tracker still sends them itself; the
  server drops the second copy by `(kid, s)`.

## Device → server

| suffix | QoS | retained | when |
|---|---|---|---|
| `status` | 1 | yes | `{"online":true,"ts","fw","s":N}` on connect; broker publishes LWT `{"online":false,"s":N}` if the device drops. `s` = MQTT session number (boot count × 1000 + connects this boot, monotonic): the broker may deliver a dead session's will late (keepalive timeout), after the tracker reconnected - consumers ignore an offline `s` older than the newest online `s`. |
| `info` | 1 | yes | on every connect: firmware, IMEI/ICCID, OBD bus state/protocol/ECUs, `e2ee` public keys (no VIN / PIDs) |
| `health` | 1 | no | every `rpt_health_s` – device telemetry |
| `led` | 0 | no | since 1.1.17: the three board LEDs, **on every change** (live view in the portal, see `led` below) - not queued offline |
| `event` | 1 | no | ops events (see below) |
| `cmd/resp` | 1 | no | reply to a plaintext command |
| `keyx` | 1 | yes | E2EE key announcement (signed DEK, see *End-to-end encryption*) |
| `e2e/<type>` | 1 | no | E2EE envelope; `type` ∈ `loc obd dtc event info cmdresp log alert diag units sms call ussd` |
| `pair/resp` | 1 | no | E2EE PairResponse |

**E2EE-class data is never published in plaintext.** `loc`, `obd`, `dtc`, the vehicle
part of `info` (VIN, supported PIDs, immobilizer state), driving events (`ignition_on/off`,
`trip_end`, `harsh_*`, `moving`, `stopped`), the `immobilizer` event, the full diagnosis
report (`diag`) and E2EE command responses are sealed into
`e2e/<type>` envelopes once the tracker is paired, and **withheld** (counter
`e2ee_withheld`) while it is not. The JSON *inside* the envelopes is exactly the
plaintext format documented below.

### `loc` (sealed as `e2e/loc`)
```json
{"ts":1762339200,"up":5120,"src":"gnss","lat":23.810331,"lon":90.412521,"alt":12,
 "fix_ts":1762339199,"age":1,"spd":42.5,"crs":184,"hdop":0.9,"sat":11,"acc":5,
 "obd_spd":43,"mv":true,"ign":true,"odo":1234.56,
 "cell":{"mcc":"470","mnc":"02","tac":"0xC1EE","cid":33440526,"rat":"LTE","csq":31,"rsrp":-79}}
```
`mv` = vehicle moving, **debounced** (10 s of movement to start, 60 s still to stop; GNSS
speed ≥ `move_kmh` or OBD speed). `spd` = GNSS speed, reported as 0 while not moving and below
`move_kmh` (a standing receiver jitters by a few km/h). Raw OBD speed is in `obd_spd`.
Firmware ≤ 1.1.4 sent the raw per-fix flag and speed.
Since 1.8.8, while the engine is not known to run, a GNSS speed counts only after the vehicle has
left its place (60 m, more with poor accuracy): until then `spd` is 0 and `mv` false.
`hold`:true (since 1.8.14, only with `src` `gnss`, else absent) = the vehicle stands, and `lat` / `lon` are its
averaged place instead of the newest, wandering fix (`services/gnss_filter.h` `PlaceHold`); `spd` is then 0. It
starts when the car's own speed is 0, the engine is off, or (a car that does not answer) after 15 s below
`move_kmh`. It ends at once when the wheels turn; otherwise when GNSS shows a speed and a growing distance (3
fixes), or when the fixes stay elsewhere: 60 s at one other place (120 s while the wheels are said to stand, 10 s
beyond 300 m) make that the new place, 120 s (240 s) without one end it. So a towed vehicle is followed. Place
alerts and the parked guard use the same place; the immobilizer and firmware updates use the raw speed.
`ign` is absent since 1.8.3 when this car never answers (`obd.reply` in `info`: `none`,
`refused`, `no_can`): its ignition can not be read. Older firmware sends `false` there, also
while driving, so clients find trips by movement when no position of the time range says `true`.
`fix_ts` = when the vehicle was at this place, `ts` = when the message was made. The two differ while
the tracker keeps its last place for some seconds (a doubtful fix is checked first: `gnss` with an
older `fix_ts`), and for `net` / `lbs`, where `fix_ts` is the time of the estimate. Clients work out
speed, jumps and age from `fix_ts`, never from `ts`.
`src` = location source, best first:

| src | meaning |
|---|---|
| `gnss` | live satellite fix |
| `net` | position from the serving cell + Wi-Fi scan, asked **by the tracker** from a geolocation service (default BeaconDB, see below); `acc` = accuracy radius in metres |
| `lbs` | modem cell-tower location (if the modem firmware supports `AT+CLBS`) |
| `last` | last known position (stale – check `fix_ts` / `age`): the last GNSS point, or a `net` position whose place has changed since |
| `none` | nothing yet – use `cell` / `wifi` with a geolocation database (see below) |

**Which wins without satellites (since 1.8.15, `services/gnss_aid.h` `KeepPlace`).** The tracker adds up the way
driven since the last GNSS point from the car's own speed. `net` / `lbs` replace that point only when they are more
exact than "its accuracy + that way", or when it stood still and 3 estimates in a row, over at least 2 min, are
farther away than 3 x `acc` + 1 km (towed without satellites; then asked every minute; the same answer
counts once in 5 min; since 1.8.16 towers and Wi-Fi are counted each by themselves, and an answer of 300 m or
better that fits ends the doubt). `kept`:true (only with `src` `last`, else absent) = the vehicle has not moved since
`fix_ts`: clients show that place however old it is and do not resolve the hints. It holds over the nightly restart, not
over a power loss. A car that does not tell its speed and was moving: as before, 10 min; if it stood (since 1.8.16):
never `kept`, and 3 estimates farther away than 1.5 x `acc` + 300 m end its place, because it may have driven off. Before 1.8.15 an
estimate replaced the point after 10 min also in a parked car, which then seemed to jump by hundreds of metres.

`cell` (serving cell) is always included. Wi-Fi access points seen by the ESP32-S3's own
radio are added in two cases:

* **no fix** (`src` is not `gnss`, e.g. basement / covered car park): the latest scan, so
  the browser can estimate ~20–100 m;
* **learning sample** (`src` = `gnss`): occasionally, while the vehicle is slow or parked
  with a fix, the scan is reported together with the satellite position. These pairs
  build each user's **private Wi-Fi map in the browser** (web portal SYSTEM_DESIGN
  §10.1): the next time the car is in that basement, the APs resolve without any third
  party.

```json
 "wifi":[{"mac":"50:fa:84:af:c8:b9","ss":-61,"ch":11},{"mac":"1c:15:1f:55:56:7a","ss":-76,"ch":1}],
 "wifi_age":12
```

| field | meaning |
|---|---|
| `wifi` | 2–8 access points, strongest first: `mac` BSSID (lower-case), `ss` RSSI dBm, `ch` channel |
| `wifi_age` | seconds since that scan |

Scan rules (firmware `services/wifiloc`, decision in `wifiloc_core.cpp includeInLoc`):

| | no fix | with fix (learning) |
|---|---|---|
| started | after `wifi_after_s` (30) without a fix, then every `wifi_scan_s` (120) | every `wifi_learn_s` (900, 0 = off) while below 20 km/h |
| reported in `loc` | scan ≤ 600 s old; a learning scan only while ≤ 60 s old (it was taken before the car drove in) | only while the vehicle is within 50 m of where the scan ran (≤ 600 s) |

All scans are passive (the tracker sends no probe requests and never associates) and the
radio is switched off after every scan. Access points whose SSID ends in `_nomap` (owner
opt-out) and locally administered BSSIDs (phone hotspots – they move with their owner)
are dropped. BSSIDs are location data: like `cell` they exist only inside the sealed
envelope and are never logged (the console prints the count only once paired).

**Network position by the tracker (`src` = `net`)** – firmware `services/netloc`
(schedule and parsing in `netloc_core.cpp`, host test `test/netloc_host`). Browsers cannot
ask BeaconDB (no CORS) and the Servotrix server must never see the hints, so the tracker
asks itself, over the modem's HTTPS, and seals only the result:

| | rule |
|---|---|
| when | after `geo_after_s` (60, 0 = off) without a fix – the Wi-Fi scan (30 s) has run by then |
| request | `POST geo_url` (default `https://api.beacondb.net/v1/geolocate`, MLS/Ichnaea geolocate API; `""` = off): `considerIp:false`, `fallbacks:{ipf:false,lacf:true}`, the serving cell (`cellTowers`) and the no-fix Wi-Fi scan if ≥ 2 APs (`wifiAccessPoints`). `User-Agent: Servotrix-Tracker/<fw>`, no IMEI or other identifier. **Changing `geo_url` (since 1.4.1)** is an admin command accepted only as an E2EE command (org signer) or on the USB console - never from plaintext MQTT, paired or not: it decides where location-equivalent data goes |
| answer | `200 {"location":{"lat","lng"},"accuracy"}` → `src:"net"`, `lat`/`lon`/`acc` (≥ 10 m; > 50 km rejected). `404` = not found |
| one request per place | same serving cell and ≥ half of the APs in common = same place: the answer stands, no new request (a parked car costs one). Returning to an answered place reuses its answer. A new place is asked at most every `geo_every_s` (300 s); not found: same place again after 1 h; failures (no data, TLS, 5xx, garbage) back off `geo_every_s`·2ⁿ up to 1 h. Under way (the car's own speed in the last 3 min; since 1.8.1 only at the moment of the question) a new place is asked every 60 s, and since 1.8.12 the Wi-Fi is scanned every 45 s and failures wait 5 min at most |
| best position | the answer does not replace the last GNSS point when its accuracy circle contains that point (the car has most likely not moved: the point is more precise – stays `last`); LBS never replaces a `net` position |
| place changed, no answer | the `net` position becomes `last` with `"last_src":"net"` (coordinates kept, `age` grows) – the browser then resolves the hints itself, and never learns Wi-Fi from such a point |

The service sees the cell id, the BSSIDs and the modem's IP address (like the operator's
LBS server for `AT+CLBS`), not who or which tracker asks. Coordinates and hints are never
logged; the plaintext `health` only carries `gnss.geo` (enabled), `geo_res`
(`ok`/`not_found`/`failed`), `geo_http`, `geo_age`, and the counters `geo_ok`,
`geo_notfound`, `geo_fail`. Console: `gps net` (query now, prints the outcome only).

`cell` / `wifi` are still sent (sealed) with every no-fix `loc`: when the tracker has no
`net` answer, turning them into coordinates happens **in the browser** after decryption
(web portal `docs/SYSTEM_DESIGN.md` §10.1): learned Wi-Fi map first, then the optional
third-party provider, then the self-hosted OpenCellID cell database; the Servotrix server
never sees them. The SIMCom modem's
own Wi-Fi scan (`AT+CWSTASCAN`, A76XX manual §25.2) was tested on the A7672SA and returned
no access points (it shares the LTE antenna), so the ESP32-S3 radio is used instead.

### `obd` (sealed as `e2e/obd`)
```json
{"ts":...,"ign":true,"eng":true,"vin":"JTDBR32E720123456","mil":false,"dtc_n":0,
 "v":{"rpm":"812.00","speed":"0.00","coolant":"88.00","load":"21.18","fuel_level":"63.14",
      "ecu_volt":"14.12","maf":"3.21","throttle":"14.90","fuel_lph_est":"1.06"},
 "trip":{"km":"12.40","max_kmh":78,"idle_s":95,"fuel_l":"1.10","dur_s":1260},
 "custom":{"7E0:221234":"621234015A"}}
```
`v` contains only PIDs the vehicle supports and that were read recently, since 1.8.11 from every
control unit that answers (the engine first; docs/ARCHITECTURE.md "Which control unit is asked"). Keys and
units: `src/services/obd/pid_table.cpp` (rpm, speed km/h, coolant °C, load %, maf g/s,
fuel_level %, ecu_volt V, odometer km, fuel_rate L/h, oil_temp °C, ...).

`fuel_lph_est` = estimate from the air flow (petrol 14.7:1; since 1.8.3 corrected by the
commanded lambda, and without PID 10 worked out from the engine size, `engine_cc`, since 1.8.11; ethanol 9:1, and **absent** for diesel and gas, where it was wrong). A car
converted to CNG still reports petrol: the value is then its petrol equivalent. `trip.fuel_l`
since 1.8.3: absent when the car gives nothing to tell it from (before: `"0.00"`), with
`trip.fuel_src` = `rate` (the car's own fuel flow, PID 5E) or `est` (at least partly from the
air flow). Without `fuel_src` clients treat a `fuel_l` of 0 as not known.

Since 1.5.0, with a car profile (web portal `docs/CAR_PROFILES.md`), maker-specific values are
added: `"car":{"id":"example-suv-2022","v":{"door_fl":"0","cabin_temp":"24.50"}}`. Absent
without a profile or without a fresh value.

### `dtc` (sealed as `e2e/dtc`)
```json
{"ts":...,"mil":true,"stored":["P0301","P0420"],"pending":["P0171"],"permanent":[]}
```

### `health` (device telemetry)
```json
{"ts":...,"up":2821,"fw":"1.1.0","boot":17,"rst":"power_on","safe":false,"heap":201344,"heap_min":187220,
 "heap_blk":110580,"psram":8100000,"psram_min":8090000,"mcu_temp":"41.3","clk":"gnss","q_flash":0,"q_ram":0,"q_bytes":36864,"q_prio":0,"q_cap":2621440,"nvs_used":96,"nvs_total":504,
 "pwr":"parked","eco":true,"cpu":80,"led":"parked","log_e":0,"log_w":3,
 "net":{"ph":"online","rat":"LTE","csq":31,"rsrp":-79,"rsrq":-11,"op":"Robi","mccmnc":"470-02",
        "band":"EUTRAN-BAND3","on_s":2819,"fb2g":false,"rl":0,"vbat":"4.21","mtemp":31,"fail":"..."},
 "mqtt":{"conn":true,"broker":0,"host":"mqtt.tracker.shuvoo.com","up_s":3600,"fails":0,"err":"...","via":"cell","srv":"checked"},
 "wnet":{"st":"idle","nets":2},
 "gnss":{"on":true,"src":"gnss","sat":11,"fix":3,"fix_age_s":2,"hdop":"0.9","nofix_s":0,"ttff_s":34,
         "agnss":false,"lbs":true,"wifi_n":0,"geo":true,"ant":"active",
         "sv":24,"sv_sig":11,"cn0_max":44,"cn0_avg":41,"sky_age_s":12},
 "rt":{"life_s":86400,"msl_s":40000,"pwr_on":3,"since":1797200000},
 "obd":{"st":"running","vpow":"present","kbps":500,"detect":1,"busoff":0,"tec":0,"rec":0},
 "cnt":{"mqtt_connects":2,"mqtt_pub_ok":812,"rat_fallbacks":1,"gnss_fixes":3}}
```
`rt` (since 1.1.12, `src/core/runtime.h`) = device runtime totals, kept across restarts
(NVS, written every 10 min and before a deliberate reboot): `life_s` powered on in total,
`msl_s` of that the modem was allowed to sleep (parked + idle), `pwr_on` starts from a
power-on, `since` UTC when counting started (0/absent until the clock is known; counting
starts with 1.1.12). Active vs parked time is E2EE-class: sealed `info` only.
`obd.vpow` (since 1.1.9) = vehicle supply as the CAN chip sees it: `present` / `absent`
(unplugged: the chip has no VSUP) / `unknown` (not checked yet), see event `vehicle_power`.
`cnt` only lists non-zero counters (all names in `src/core/counters.h`). `heap` / `heap_min`
= free internal RAM now / lowest since boot, `heap_blk` = largest free internal block
(fragmentation; since 1.1.7), `psram` / `psram_min` = free PSRAM (8 MB on the N16R8).
`gnss.sat` = satellites used in the fix; since 1.1.7 the sky view from NMEA GSV
(`services/gnss_sky.h`, every 30 s without fix / 5 min with fix, not in live mode):
`sv` in view (almanac), `sv_sig` received, `cn0_max` / `cn0_avg` (best 4) C/N0 in dB-Hz.
Reading: `sv_sig` 0 = no sky view or antenna fault; `cn0_avg` < 25 indoors / covered,
25-32 weak, >= 32 good. Counts and signal levels only - no satellite ids or directions.
`why` (since 1.8.9, only without a position) = the reason: `none` the receiver has none, `hdop` it has
one but too inaccurate (its value in `why_hdop`, limit setting `gnss_max_hdop10`), `stale` its time
stands still. `nofix_s` counts on over a restart of the tracker since 1.8.9. The sky view is also
taken in live mode once there has been no fix for a minute.
`ant_fault`:true (since 1.8.2, `services/gnss_filter.h`) = the vehicle drove for 8 min and not
one satellite was received: antenna plug, cable or supply. Stays until a satellite is received,
absent otherwise; never raised while parked (garage). It tells the server no more than `rt` and
the health interval already do about driving. `cnt.gnss_jumps` (since 1.8.2) = positions the
vehicle could not have reached, held back until three records over 5 s confirmed them (20 s at
most); since 1.8.14 with 30 m instead of 50 m of tolerance under a good sky. `cnt.gnss_held` (since 1.8.14) =
times a standing vehicle was kept at its place although a fix said otherwise. A weak fix (2D or HDOP > 4) right after a good one waits up to 8 s for a better one.
The window enables NMEA on the AT port (`AT+CGNSSPORTSWITCH=0,1`, `AT+CGNSSTST=1` for
~2 s); the AT driver treats `$` lines as URCs and only GSV is parsed - positions in
GGA/RMC are never parsed, logged or sent.
Ops only - the console shows these (web portal Console → device). **Never** in `health`:
coordinates, altitude, speed, course, odometer, TAC, cell id, Wi-Fi BSSIDs (all E2EE, in
`e2e/loc`). `pwr` = `parked` / `active` / `battery` (power.cpp; `battery` since 1.1.19 =
vehicle supply gone, running on the backup battery), `eco` = 80 MHz core, `cpu` = MHz,
`q_bytes` = flash bytes used, `q_flash` = records waiting in flash (both queues),
`q_prio` = of which in the priority queue, `q_cap` = queue capacity in bytes (since 1.1.13;
depends on the partition layout), `nvs_used` / `nvs_total` = settings-storage (NVS) entries
used / total (since 1.1.13; pairing data, keys and config live there - a full NVS refuses
new settings), `net.mccmnc` = operator code, `net.on_s` = seconds
online, `net.fail` / `mqtt.err` = last failure text (only when set), `gnss.fix` = 0 / 2 (2D)
/ 3 (3D) of a live GNSS fix, `gnss.fix_age_s` its age, `gnss.ant` = active / passive.
`led` = what the status LED shows (`docs/STATUS_LED.md`; ids from `src/drivers/led_logic.cpp`:
`ota safe_mode sim_problem data_blocked net_recover net_search net_attach server_refused
server_connecting unpaired parked online_fix online_net_pos online_no_fix boot`) - computed
**without** the immobilizer (`immob_on` / `immob_pending` are E2EE-class and never appear here).
`leds` (since 1.1.17) = the three board LEDs, same object as in the `led` message below.
`mqtt.via` (since 1.7.0) = `cell` or `wifi`: which link carries the connection; `wnet` (only with
saved networks) = state of the known Wi-Fi, how many, `rssi` while joined - never a name.
`net.rl` = current recovery level (0 healthy … 5 power cycling), `fb2g` = forced 2G fallback.
`net.blk` (only when set) = HTTP status of the operator's captive portal: data is blocked by the operator
(recharge / activate the SIM's data package); cleared on the next successful data connection.

### `led` (live board LEDs, since 1.1.17)
```json
{"ts":1797300000,"leds":{"st":"online_fix","bright":40,"modem":true,"net":"data"}}
```
The board (OBD-V0.3 schematic, stack 4) has three LEDs; this message lets the portal show
them as they are, instead of the 5-minute `health` snapshot:

| field | LED | source |
|---|---|---|
| `st` | RGB **status LED** (GPIO21) | the pattern id it shows (`health.led` ids, `docs/STATUS_LED.md`), **without** the immobilizer (E2EE-class, as in `health`) |
| `bright` | | `led_bright` 0..255 - 0 = the status LED is switched off (hidden installation) |
| `modem` | red **STATUS** LED (modem pin 66 via Q3) | lit while the modem is powered on - read from the same signal (GPIO8) |
| `net` | green **NET** LED (modem NETLIGHT pin 97 via Q2) | not wired to the ESP32: reproduced from the network state with SIMCom's NETLIGHT rules (A7672X hardware design): `off` modem off or asleep · `search` always on (searching) · `reg` 800 ms on / 800 ms off (2G registered, no data) · `data` 200 ms on / 200 ms off (LTE registered, or 2G data) |

Sent when a field changes, once the new state has held for 1 s (a state that flickers is
not reported), at most every 3 s. **Privacy:** a change that only reflects parking or driving
does not trigger a message on its own - `st` changes among `parked`, `online_fix`,
`online_net_pos` and `online_no_fix`, and `net` `off` ↔ on
while the modem is powered (it sleeps only when parked) - because the second the ignition
goes on or off is driving behaviour (E2EE-class, like the `ignition_on` event). Such changes
travel with the next other change or the next `health` (coarse, as before); QoS 0, not retained and **not queued offline** (an old LED
state is worthless later). The same object is in every `health` as `leds`. Ops data only.
Pure logic: `src/drivers/led_logic.h` (`netLed`, `ReportGate`), host test `test/led_host`.

### `event`
`{"ts":...,"up":...,"ev":"<name>","d":{...}}`

| ev | d |
|---|---|
| `boot` | fw, rst (reset reason), boot count, safe, ota_pending, crash (core-dump summary), stall (task that stopped making progress before this reboot, `task @ breadcrumb`, e.g. `cell @ mqtt connect`; since 1.1.6 such a reboot goes through a panic, so `rst` is `panic` and the core dump holds every task's stack), why (since 1.1.7: reason of a deliberate reboot - `command`, `ota installed`, `task stall`, `low heap`, `offline too long`, `planned restart` (since 1.8.10: once a night while parked, no fault), `leave safe mode` (1 h stable after automatic safe mode); empty after a power-on or an unplanned reset); since 1.1.24 **pre** - the last moments of the previous boot, kept in RTC RAM and written once a second (`core/last_moments.h`): `{"boot","up" (s),"vbat" (modem VBAT V or null),"vsup" (vehicle 12 V: present/absent/unknown),"pwr" (active/parked/battery),"mhz","modem" (network phase),"msleep","wifi" (off/scan/app),"wifi_ago" (s since the last Wi-Fi scan or null),"heap_kb"}`; absent when the record did not survive (real power loss) - and **rtc_kept**:true on a `power_on` reset whose record survived: the supply never went fully off (short dip or EN-pin pulse), not an unplugged tracker. Ops data only, no location) |
| `ignition_on` / `ignition_off` ¹ | proto, ecus, vin |
| `trip_end` ¹ | start, dur_s, km, max_kmh, idle_s, fuel_l, fuel_src (`obd` above), harsh_accel, harsh_brake, over_rev |
| `harsh_accel` / `harsh_brake` ¹ | kmh_s, kmh |
| `moving` / `stopped` ¹ | – |
| `immobilizer` ¹ | state `off` / `pending` / `on` (every change, see *Immobilizer*) |
| `gnss_fix` / `gnss_lost` | src. Since 1.5.2 a single bad record while parked is read again (2 s, up to 4 times) before the fix counts as lost; up to 1.5.1 a parked tracker could report lost / fix every minute |
| `vehicle_power` | since 1.1.9: state `absent` / `present`. The TCAN4550's VSUP comes from the vehicle (OBD pin 16) and the board has no ADC on it, so the CAN chip is the sensor: it stops answering SPI without VSUP. `absent` = unplugged from the car (or booted without one), `present` = power back (plugged in again). Sent on every change except the normal start in a car; ops data, not a recovery - unplugging is not a fault. |
| `net_online` | rat, op, csq, ip, fb2g |
| `net_lost`, `net_recovery` | level, why |
| `net_blocked` | http - the operator intercepts data although DNS works (captive portal: no data package / blocked SIM); the plain-HTTP connectivity check answered this status instead of 204. No modem reset; instead the tracker refreshes its data session (LTE: radio re-registration - the default bearer cannot be renewed otherwise; 2G: new PDP context, every 3rd time a re-registration) after 2, 4, 6 … up to 15 min until data flows - operators apply a recharge only to a new session. |
| `rat_fallback` / `rat_restore` | LTE→GSM failover (`why`; `test` = console) and back: MQTT connected on LTE again |
| `mqtt_lost` | since 1.8.7: cause = the modem's `+CMQTTCONNLOST` code (0 = noticed by the tracker itself), via `cell` / `wifi` |
| `mqtt_fail` | since 1.8.7, why the server is not reached over mobile data: err (modem or connect error, max 47 characters), net = does the internet answer: `ok` / `none` / `blocked` / `unknown`, dns = the server's name resolves, rat, n = failures on this network. Looked at from the 2nd failure on; each different reason once per 30 min. Kept in flash, so it arrives after the outage |
| `watchdog` | since 1.1.7, one per recovery action (at most one per `src`+`act` per 10 min; `n` = how often it happened since the previous event): src `modem` act `self_reboot` / `reattach` (L1) / `radio_cycle` (L2) / `soft_reset` (L3) / `hard_reset` (L4, RESET pin) / `power_cycle` (L5) / `stuck` (ignores AT, RESET and PWRKEY: only removing power helps - the board has no switch on the modem supply) / `no_power_on`; src `can` act `bus_off` / `reinit` / `chip_reset` (TCAN4550 back to register defaults, e.g. a supply dip: its sleep timer is disabled again and OBD re-detects) / `silent` (since 1.1.9: the CAN chip does not answer while GNSS shows the vehicle driving for 2 min - VSUP should be there, so chip or wiring fault) / `fault` (why = the chip's fault flags; since 1.1.9 a lone UVSUP is reported only if the chip is still powered 3 s later - a dip while plugged in, e.g. cranking; when VSUP is gone it was an unplug: `vehicle_power` `absent` instead, and UVSUP latched while the chip powers up is ignored: UVSUP VSUP undervoltage, UVIO 3.3 V undervoltage, TSD thermal shutdown, WDTO chip watchdog, WKERR wake error, SMS slept because of a fault); src `mcu` act `test` (console `selftest report`, also sends an `error`) / `low_heap` / `stack_low` (why = task name; a firmware fix is needed) / `no_psram`; why = short text. Occurrences are counted in RTC memory and the event goes straight into the flash queue, so neither a reset nor an outage loses them (a power loss does). |
| `error` | since 1.1.7: every firmware error log line (LOGE), as tag + msg = the message **template** (the format string; values are never sent - they may be private), n = occurrences; same rate limit and durability as `watchdog`. The console lists them under "Watchdog & recovery". ESP32 resets (panic, task watchdog, stall, low heap, offline too long) are reported by the next `boot` event (`rst`, `stall`, `why`). Ops data, no location. The portal console lists them under "Watchdog & recovery" for staff to acknowledge. |
| `mqtt_cred` | state `confirmed` / `rolled_back` (remote password change, see *Provisioning*) |
| `ota` | state start/progress/installed/failed, pct, err; since 1.8.2 `via`:"phone" when a member's phone brought the image (E2EE_PROTOCOL §14.9; no `progress`) |
| `ota_confirmed` | new firmware passed its health check (rollback cancelled) |
| `dtc_clear` | `ok`; since 1.8.6 `why` when it was not even asked: `ignition off`, `speed unknown`, `moving`, `engine running` (never kept for later) |
| `reboot` | – |
| `e2ee_released` | since 1.3.0: the tracker forgot its owner after `release <org>` (staff release); `info.e2ee.paired` is false again, the identity and pairing code are unchanged |

¹ E2EE-class: only ever sent sealed as `e2e/event` (same JSON inside).

### `alert` (sealed as `e2e/alert`) - on-device alert rules
Normative: web portal `docs/ALERTS.md` §3-§4. Raised only for rules configured with
`alerts set` (below) and only while paired; QoS 1, persisted in the offline store like all
sealed data (delivered later with the original `ts`).
```json
{"ts":1762339200,"kind":"geofence_exit","gf":"depot","lat":23.810000,"lon":90.415000,"spd":32.0,"d":{}}
```
| kind | `d` | firmware condition |
|---|---|---|
| `geofence_enter` / `geofence_exit` | – (`gf` = fence id) | 2 consecutive GNSS fixes (0 < hdop ≤ 5) on the new side; side persisted in NVS |
| `overspeed` | `kmh` (peak), `limit` | speed (OBD, else GNSS) > `kmh` for `min_s` |
| `idle` | `s` | ignition on, speed < 3 km/h for `min_s` |
| `ignition_on` / `ignition_off` | – | OBD ignition edge |
| `low_voltage` | `v` (lowest), `limit` | OBD `ecu_volt` < `v` for `min_s` |
| `dtc_new` | `codes` | stored codes not in the previous DTC read |
| `harsh_accel` / `harsh_brake` | `kmh_s`, `kmh` | the existing driving events |
| `tow` | – | ignition off and GNSS speed > 10 km/h for ≥ 60 s |
| `guard_ignition` | – | parked guard armed (1.1.18): ignition seen on (not if it was on at arming); once per armed period |
| `guard_move` | `m` | parked guard armed: 2 consecutive usable fixes > `move_m` from the parked position; once per armed period |
| `power_cut` | – | 1.1.19: vehicle supply (CAN chip VSUP) absent for 10 s, running on the backup battery; `power` rule or guard armed (then also live reporting); once per outage (state in NVS `pw`) |
| `power_restored` | `s` | supply back for 10 s after a `power_cut`; `s` = real outage, supply lost → back (1.1.20; 1.1.19 counted from the `power_cut` alert) |

`lat`/`lon` = last known position, `spd` = current speed; omitted when unknown; `ts` = `0`
if the clock was unknown. Rate limit: one alert per (`kind`, `gf`) per 5 min and 30 per
hour (rest dropped, counter `alert_drop`). Duration / episode rules fire once per episode.
Without OBD (no ignition / voltage) `idle`, `ignition`, `low_voltage` and `tow` are not
evaluated: the board has no vehicle-supply ADC, so there is no "supply voltage" fallback.

### `diag` (sealed as `e2e/diag`) - full vehicle diagnosis
Normative: web portal `docs/DIAGNOSTICS.md` §1. Requested with the E2EE command `diag read`
(member class); the command is answered at once (`e2e/cmdresp` `out`: `"diag scheduled"`,
or `ok:false` with `"no obd"` (no CAN OBD vehicle detected / OBD disabled), `"ignition off"`
(known vehicle, ECUs asleep) or `"busy"` (one diagnosis at a time, at most one per minute)).
The OBD task then reads the bus (never the cellular / MQTT task) and publishes **one**
envelope within ~60 s (no new request after a 45 s budget) - also when the ignition goes
off before the read could start (`{"ts","req","errors":["ignition off"]}`):
```json
{"ts":1762339200,"req":"<command id>","proto":"CAN11/500","vin":"JTDBR32E720123456","mil":true,
 "dtc":{"stored":["P0301"],"pending":[],"permanent":["P0301"]},
 "readiness":{"ignition":"spark","since_clear":{"warmups":12,"km":340,"s":40980},
              "mil_on":{"km":5,"s":600},
              "monitors":{"misfire":"complete","fuel":"complete","components":"complete",
                          "catalyst":"incomplete","heated_catalyst":"unsupported","evap":"complete",
                          "secondary_air":"unsupported","ac_refrigerant":"unsupported",
                          "o2_sensor":"complete","o2_heater":"complete","egr":"unsupported"},
              "this_cycle":{"misfire":"complete","evap":"disabled",...}},
 "freeze":[{"dtc":"P0301","frame":0,"ecu":"7E8","v":{"load":"48.24","coolant":"91.00","rpm":"2120.00","speed":"64.00"}}],
 "mode06":[{"mid":"0x01","tid":"0x80","ecu":"7E8","value":120,"min":0,"max":300,"unit":"0x0B","pass":true}],
 "ecus":[{"addr":"7E8","name":"ECM-EngineControl","cal_ids":["37805RNAA720"],"cvns":["0x1A2B3C4D"]},
         {"addr":"7E9","name":"TCM-TransmissionCtrl","cal_ids":[],"cvns":[]}],
 "errors":["mode06 7E9: not supported"]}
```
| field | firmware source / rule (`src/services/obd/diag_engine.*`) |
|---|---|
| `vin` | cached by the OBD service, else Mode 09 PID 02; omitted when unknown |
| `dtc`, `mil` | Mode 03 / 07 / 0A on every ECU (deduplicated, ≤ 16 per list); MIL from PID 01 |
| `readiness.monitors` | Mode 01 PID 01 of every ECU combined (supported if any ECU supports, incomplete if any says so); set by PID 01 byte B bit 3: **spark** `misfire fuel components catalyst heated_catalyst evap secondary_air ac_refrigerant o2_sensor o2_heater egr`, **compression** `misfire fuel components nmhc_catalyst nox_scr boost_pressure exhaust_gas_sensor pm_filter egr`; state `complete` / `incomplete` / `unsupported` |
| `readiness.this_cycle` ² | PID 41 (primary ECU) when supported; adds state `disabled` (not enabled this drive cycle) |
| `readiness.since_clear` | `warmups` PID 30, `km` PID 31, `s` PID 4E × 60; each only when supported |
| `readiness.mil_on` ² | `km` PID 21, `s` PID 4D × 60 |
| `readiness.ignition` ² | `spark` / `compression` |
| `freeze` | Mode 02 frame 0 per ECU: PID 02 = DTC that stored it (none → no entry); values with the `obd.v` keys / units / `"%.2f"` of `pid_table.cpp`, only PIDs the ECU answers; `ecu` ² |
| `mode06` | Mode 06 per ECU, every supported MID; raw `value` / `min` / `max` (signed when `unit` ≥ `0x80`), `unit` = J1979 unit-and-scaling id, `pass` = min ≤ value ≤ max |
| `ecus` | every responding ECU: Mode 09 PID 0A `name` (omitted if not supported), 04 `cal_ids`, 06 `cvns` (≤ 4 each; multi-frame ISO-TP) |
| `errors` | `"<section> <ecu>: not supported"` (or `no response` / `bad response`), `"timeout: report incomplete"` (≤ 16) |
| `truncated` | `true` only when something was dropped |

² additive fields beyond the DIAGNOSTICS.md example.

**Size.** The spec allows 11 KB of plaintext; one A7672 publish is at most 10240 B
(`AT+CMQTTPAYLOAD`), so the firmware truncates the report to **7168 B**
(`e2ee::MAX_DIAG_PLAINTEXT`, sealed ~9.7 KB < `bus::MAX_PAYLOAD` 10000 B): `mode06` records
are dropped from the end first, then `freeze` frames, and `"truncated":true` is added. A
typical report is 1–3 KB. Never logged (the log only shows its size). Counters `diag_sent
diag_fail diag_refused`.

### `units` (sealed as `e2e/units`, since 1.8.0) - fault codes of all control units
Normative: web portal `docs/DIAGNOSTICS.md` §1b. E2EE command `diag units` (member class), answered
`"units scheduled"` or `no obd` / `ignition off` / `moving` / `busy` / `bus fault`; then ONE envelope
`{"ts","req","proto","asked","done","units":[{"addr","name"?,"st":"ok|refused","nrc"?,"codes":[{"c","s"}],"more"?}],"errors"}`.
Source `src/services/obd/unit_scan.*`: only UDS 19 02 and 22 F1xx can be sent, one physical address
at a time, only standing with the ignition on, after 3 s of silent listening.

### `sms` and `call` (sealed as `e2e/sms` / `e2e/call`, since 1.1.28) - SIM inbox
The tracker's SIM receives SMS (operator balance / data-package messages, anyone who texts
the number) and calls. The owner reads them in the portal; the server never sees number or
text (E2EE class, SYSTEM_DESIGN §5). Firmware: `src/services/phone.cpp`, PDU decoder
`src/services/sms_pdu.cpp` (host test `test/sms_host`).

**SMS.** The modem stores each incoming SMS on the SIM (`AT+CMGF=0` PDU mode,
`AT+CPMS="SM","SM","SM"`, `AT+CNMI=2,1` → `+CMTI`). The cellular task reads every stored
message (`AT+CMGD=?` for the indices, `AT+CMGR=<i>`), decodes the PDU, publishes one sealed
`e2e/sms` per SMS part and deletes it from the SIM **only after** the envelope is queued
(RAM or flash). It sweeps the SIM on `+CMTI`, after the SIM is ready and every 10 min (a
`+CMTI` lost while the modem slept or the ESP restarted). **While unpaired** nothing can be
sealed: messages stay on the SIM until the tracker is paired (no plaintext fallback).
```json
{"ts":1762339200,"sent":1762339195,"from":"+8801712345678","text":"Your data pack expires today","part":{"ref":42,"n":3,"i":1}}
```
| field | meaning |
|---|---|
| `ts` | device time when the tracker read it (`0` = clock unknown) |
| `sent` | service-centre time stamp from the PDU, Unix UTC (`0` if invalid) |
| `from` | sender: `+<digits>` (international), digits (national / short code) or the decoded alphanumeric name (`"Robi"`); `""` if absent |
| `text` | message text as UTF-8: GSM 7-bit default alphabet + extension table, UCS-2 (Bangla etc., surrogate pairs joined) |
| `bin` | `true` when the SMS is 8-bit data: `text` is then the payload in hex |
| `part` | only for a long (concatenated) SMS: `ref` (reference, same for all parts), `n` parts, `i` this part (1-based). The **browser** joins parts with the same `from` + `ref` (parts may arrive in any order or days apart; the tracker keeps no reassembly state) |
| `pdu`, `err` | only if the PDU could not be decoded: the raw PDU (hex) and the reason - the message is still delivered instead of lost |

Only SMS-DELIVER PDUs are published; status reports / stored outgoing messages are deleted
(counter `sms_other`). Counters `sms_rx` (published), `sms_bad` (undecodable, sent as `pdu`),
`sms_kept` (left on the SIM: unpaired or queue full). Console `phone` shows the counters and SIM
storage use, never numbers or text.

**Calls.** Nobody can talk to the tracker: every incoming call is **rejected at once**
(`AT+CLIP=1` for the caller id; on `RING` / `+CLIP` the cellular task sends `AT+CHUP`), and
one sealed `e2e/call` per call is published (the repeated `RING`s of one call within 15 s
count once):
```json
{"ts":1762339200,"from":"+8801712345678","act":"rejected"}
```
`from` = caller id (`""` = withheld / unknown); `act` = `rejected`, or `failed` if `AT+CHUP`
returned an error (the call then rang out). While unpaired the call is rejected but not
recorded (counter `call_unsealed`). Counters `call_rx`, `call_rejected`.

**Privacy.** Numbers and text are never logged: the `+CMGR`, `+CMGL`, `+CMT`, `+CLIP` lines
and PDU hex lines are replaced in the AT trace whether paired or not. No notification is
sent (the server sees only that an `sms` / `call` envelope arrived - metadata).

### SMS control, SMS alerts and USSD (since 1.2.0; `services/phone.cpp`, rules `services/phone_ctl.cpp`)
Three owner-controlled uses of the SIM. All are **off** until an owner / admin switches them
on in the portal (E2EE command `phone set`, signer **org**). Host test `test/sms_host/test_phone.cpp`.

> **An SMS is not end-to-end encrypted.** It travels through the mobile operator in plain
> text. The SMS command replies and SMS alerts below are the one place where the tracker
> sends vehicle data outside an E2EE envelope - only to numbers the owner entered, only
> when the owner switched it on. Servotrix's server is not involved (the tracker sends the
> SMS itself). Immobilizer and guard arming state are never put in an SMS.

**Settings** (`phone set`, args = JSON; `phone get` answers the same without the PIN;
`phone clear`). Stored in NVS `phone`, bound to the organization that set them: after a
transfer to another organization they are inert until the new owner saves their own, and
the E2EE factory reset erases them.
```json
{"v":1,"name":"DHA-METRO-1004","tz":360,"pin":"4821","cmd":true,"auth":["+8801712345678"],
 "notify":true,"to":["+8801712345678"],"kinds":["power_cut","guard_move","tow"],
 "when":"offline","loc":true,"max_day":20}
```
| key | meaning |
|---|---|
| `name`, `tz` | vehicle name (≤ 48 bytes UTF-8) and local-time offset in minutes (−720..840) used in the texts |
| `cmd`, `pin`, `auth` | SMS commands on; PIN 4-8 digits (not 1111 / 1234 / 9876-style); up to 5 authorized numbers. `pin` may be omitted to keep the stored one (`phone get` returns only `pin_set`) |
| `notify`, `to`, `kinds` | SMS alerts on; up to 3 numbers; alert kinds (ALERTS.md §2 names) |
| `when` | `always`, or `offline` = only while the tracker has no portal connection |
| `loc` | add a map link to SMS alerts |
| `max_day` | SMS budget per 24 h, 1..100 (default 20); also at most 10 per hour, hard limit |

Unknown keys, invalid numbers, weak PINs etc. are refused (`ok:false` + reason). `phone get`
adds `"set":true|false` and `sent_day` (SMS sent in the last 24 h).

**SMS commands** - work with **no internet** at all. An SMS from an authorized number whose
text is exactly `<COMMAND> <PIN>` is answered by SMS:

| command | reply |
|---|---|
| `LOC <PIN>` (or `WHERE`) | position + time + source (GPS / network ±m / cell / last known), map link, speed, ignition |
| `STATUS <PIN>` | vehicle power (or UNPLUGGED, on tracker battery), ignition / engine / speed, GPS fix, operator + signal, internet ok / NO internet, map link |
| `HELP <PIN>` | the command list |

Numbers match in national and international form (last 10 digits). Caller ids can be
spoofed, hence the PIN. A wrong PIN gets **no reply**; 5 wrong PINs from one number in an
hour lock that number for an hour, 15 from any numbers lock all commands for an hour.
Replies count against the budget (over budget: no reply). Other SMS from authorized numbers
(and everything from other numbers) are ordinary inbox SMS. The inbox copy of a command is
masked and carries the outcome:
```json
{"ts":1762339200,"sent":1762339195,"from":"+8801712345678","text":"LOC ****","cmd":{"c":"loc","st":"replied"}}
```
`st` = `replied` (answer queued), `bad_pin`, `locked`, `limited` (over budget), `busy`
(outbox full). A command SMS is deleted from the SIM even if its inbox copy cannot be queued
(it must not be answered twice).

**SMS alerts.** Every on-device alert (`alert` above) whose kind is in `kinds` is also sent as
an SMS to each `to` number (`when: offline`: only while the portal connection is down), e.g.
`DHA-METRO-1004: Tracker unplugged from vehicle power (17 Dec 10:00)` + map link if `loc`.

**Sending.** One outbox of 8 SMS in the cellular task; PDU mode `AT+CMGS` (GSM 7-bit, or
UCS-2 when the text needs it; up to 3 concatenated parts), 3 tries. Counters `sms_tx`,
`sms_tx_fail`, `sms_limited`, `sms_cmd`, `sms_cmd_refused`; console `phone`.

**USSD** (E2EE command, class admin, signer **org**; feature `remote_commands`):
`ussd send <code>` (`*123#`: digits `* # +`, ends with `#`), `ussd reply <text>` (menu
answer, 1-64 printable characters), `ussd cancel`. The command answers at once (`ussd
queued`, or `ussd busy` / `no USSD menu open` / a menu is open - reply or cancel it first);
the network's answer follows as a sealed
`e2e/ussd`:
```json
{"ts":1762339200,"req":"<command id>","act":"send","st":"menu","code":"*123#","text":"1. Balance\n2. Packs"}
```
| field | meaning |
|---|---|
| `req` | id of the command it answers (`""` for a network-initiated message, `act` `net`) |
| `act` | `send`, `reply`, `cancel`, `net` |
| `st` | `menu` (session open: reply within ~3 min), `done`, `ended` (network ended it), `other`, `unsupported`, `timeout`, `cancelled`, `expired` (menu closed after 3 min), `error` |
| `code` / `in` | what was dialled: the code; a menu reply, shown as `*` when it is 4+ digits (likely a PIN) |
| `text` | the network's text, UTF-8 (`\n` between menu lines) |
| `err` | reason for `error` / `timeout` |

**Without internet (since 1.8.13).** USSD needs a registered SIM, not a data package. Over the direct
link (webportal E2EE_PROTOCOL §14) the command works without the server, and the answer is forwarded
to the app there, like `e2e/sms` and `e2e/call` (`ready.caps.msgs`). Without registration the command
is refused at once: `SIM card not ready`, `SIM refused by the operator` or `no mobile network`. While
a code runs or a menu is open, the tracker does not attach again or restart the modem for the missing
internet. A request that could not be dialled within 75 s is given up (`error`), never dialled later.

One session at a time (the modem cannot run two). Since 1.5.1 a code is dialled as plain text
(`AT+CSCS="IRA"`; the lines of a menu are joined until the closing quote). If the modem or
the network refuses it (`+CME ERROR`), the same code is tried once more as UCS2 hex, and the
form that worked is used for the next codes until a restart. A menu reply uses the form of
its session and is never repeated. Up to 1.5.0 only the UCS2 form was used; "unexpected data
value" was reported with it in the field; plain-text-first was confirmed on a Robi SIM (2026-12-24). `err` is the first refusal. The character set
returns to `IRA` after the session.
Answer wait 40 s (60 s on 2G). Codes, menus and replies are never logged (`AT+CUSD` /
`+CUSD` are redacted in the AT trace). USB console `ussd send|reply|cancel` for hardware
tests (the answer is printed to the log only while unpaired).

### Known Wi-Fi (since 1.7.0; `services/uplink/`, rules `uplink_logic.cpp`)
A second way to the server for a tracker whose mobile data does not work (no package, weak
operator, dead SIM). The owner saves up to 5 networks (home, garage, phone hotspot); the ESP32's
own Wi-Fi joins one of them, 2.4 GHz, WPA2 or newer. **Off** until an owner / admin saves one.

The server sees the same tracker: same client id, login, topics, retained messages and session
number `s`, one connection at a time. Everything E2EE-class is sealed as always; the Wi-Fi and
whoever runs it see only a TLS connection to the server. Unlike the modem link the server's
certificate and host name are checked (`uplink/server_ca.h`) because anyone can run a hotspot;
`mqtt_tls=0` is refused there, and so are networks without a password.

**When.** Mobile data stays the normal way. The server not reached over it for 60 s: passive scan,
join the strongest saved network (>= -85 dBm), connect. Not found: again after 15, 30, 60 s ...
5 min (ignition on: 1 min at most, a hotspot may appear; on the backup battery: 15 min). A network
that refuses the password or does not reach the server (3 tries) is left alone for 2, 4 ... 30 min.
Meanwhile mobile data keeps being repaired and is asked after 10, 20, 40, 60 min whether it works
(HTTP 204 check, LTE only: 2G is not worth leaving a working Wi-Fi for). Yes: the connection moves
back, and the Wi-Fi is left once that held for 60 s; it fails: back over the Wi-Fi at once. The
network gone (car drives away): mobile data at once. Not used in safe mode.
Firmware updates go over whichever link is connected. Network time is asked for only while the
tracker has no clock at all. Position requests (`geo_url`) use mobile data only.

**Commands** (E2EE or local link only; feature `remote_commands`): `wifi get` (member), `wifi set`,
`wifi test`, `wifi clear`, since 1.8.0 `wifi scan`, `wifi seen`, `wifi try` (admin, signer **org**). `wifi set` args:
```json
{"v":1,"on":true,"nets":[{"ssid":"Home","psk":"secret-12"},{"ssid":"Garage"}]}
```
`ssid` 1-32 bytes UTF-8; `psk` 8-63 printable ASCII characters, left out = keep the stored one of
the same name. Unknown keys, doubles and new networks without `psk` are refused (`ok:false` +
reason). Changed networks are checked at once, also while mobile data works (`wifi test` does it
again): joined one by one and a verified TLS connection opened, for 90 s at most.
`wifi get` never returns a password:
```json
{"v":1,"on":true,"nets":[{"ssid":"Home","st":"ok"},{"ssid":"Garage","st":"password"}],"set":true,
 "state":"joined","testing":false,"now":{"ssid":"Home","rssi":-61,"server":true}}
```
| field | meaning |
|---|---|
| `st` | last result: `new` (not tried), `ok` (reached the server), `unseen`, `password` (refused), `failed` (could not join), `no_internet` |
| `state` | `off`, `idle` (not needed), `searching`, `joining`, `joined` |
| `now` | while joined; `server` = the server connection runs over it (false: only a check) |

Nothing saved: `{"v":1,"set":false}`. Stored in NVS `wifinet` (not encrypted there, like
`mqtt_pass`), bound to the organization that saved it, erased by release and factory reset. Names
and passwords are never logged or sent in plaintext; the console and `health` show counts, state
and signal only. Outgoing messages leave over the Wi-Fi even while the modem is busy; an incoming
command waits for the running modem step (normally a second, up to 150 s while mobile data fails).

**Choose from a list, save only what works (since 1.8.0).** This is how clients add a network;
`wifi set` stays for switching on / off, removing, and firmware 1.7.0 (which answers the new commands with
`usage: wifi set | get | test | clear`: the client then asks for the name).
- `wifi scan` → `"looking for networks"`: one passive scan, also while mobile data works. Refused
  while the tracker's own access point is up (the app is on it) and in safe mode, `busy` during a try.
- `wifi seen` → `{"v":1,"scanning":true}`, then
  `{"v":1,"scanning":false,"age":2,"nets":[{"ssid":"Home","rssi":-48},{"ssid":"Cafe","rssi":-55,"no":"open"}]}`;
  `"failed":true` when the radio did not answer, no `nets` when there was no scan. At most 20 names,
  usable ones first, strongest first, hidden ones left out. `no` = can not be used: `open` (no
  password), `old` (WEP / WPA), `login` (company network with user names). In RAM for 5 minutes.
- `wifi try` `{"v":1,"ssid":"Home","psk":"secret-12"}` → `"trying the network"`: joined and a
  verified TLS connection to the server opened, also while mobile data works. Only when that
  succeeds is it saved (new, or the new password of a saved name) and the feature switched on; until then
  the password is in RAM only and wiped when the try ends. `wifi get` tells how it goes, in every state:
  `"try":{"ssid":"Home","busy":true}`, then `{"ssid":"Home","busy":false,"st":"ok"}` with `st` as above.
  Up to 3 scans, at most 4 min (a modem step can hold it up; normally 10-30 s). The tracker may be offline
  meanwhile when a saved Wi-Fi was its way to the server; it returns there when the try fails.

### Immobilizer (`immobilize on|off|status`)
Normative: web portal `docs/DIAGNOSTICS.md` §2. A relay on a tracker GPIO cuts the starter /
fuel circuit. **Not fitted by default**: `immob_gpio -1` → every `immobilize` command answers
`ok:false out:"immobilizer not fitted"`. The installer sets the wiring **on the USB console
only** (`config set immob_gpio <pin>`, `config set immob_active_high 0|1`, then `reboot`);
over MQTT these keys are refused (local class). Up to 1.5.2 `immob_active_high 0`
was not stored and was back at 1 after the reboot: fit active-low relays only with 1.5.3 or
later, and check `config get immob_active_high` after the reboot. Allowed pins: 1 2 6 9 38–42 47 48 (free, not
strapping / USB / PSRAM / UART0); another pin is treated as not fitted (log error).

| cmd | class | answer |
|---|---|---|
| `immobilize on` | admin: E2EE signer **org** (or USB console) | `"state pending"` (or the current state when already pending / on); `ok:false "storage error"` if it cannot be saved |
| `immobilize off` | admin: E2EE signer **org** (or USB console) | `"state off"` - relay released immediately |
| `immobilize status` | member | `"state off"` / `"state pending"` / `"state on"` |

`immobilize on|off` are refused on plaintext `cmd` even while unpaired (the ops server alone
can never cut an engine). Safety rules enforced by the tracker (`src/services/immob/immob_engine.*`):
`pending` becomes `on` only after the vehicle was stationary for **10 s continuously** - every
valid speed source (GNSS live fix ≤ 5 s old, OBD speed) < 5 km/h, at least one source valid
(no speed information = stays pending), and, when OBD reports rpm, the engine off or idling
(≤ 1500 rpm); samples more than 3 s apart restart the window. `on` / `pending` / `off` persist
in NVS (`immob`): at boot the GPIO is first driven to the released level, then a saved `on`
re-engages and a saved `pending` waits for fresh evidence. `e2ee factory-reset confirm`
releases the relay and erases the state. Every change → sealed `e2e/event`
`{"ev":"immobilizer","d":{"state":"on"}}` + sealed `e2e/info` with `immob`. Counter
`immob_changes`.

### `info` (plaintext, retained)
```json
{"ts":...,"fw":"1.1.0","fw_build":"...","hw":"OBD-V0.3","name":"","imei":"860710056784732",
 "iccid":"...","imsi":"...","modem":"A7672SA-FASE","modem_fw":"...","boot":17,"rst":"power_on",
 "safe":false,"ota_pending":false,
 "obd":{"state":"running","proto":"CAN11/500","ecus":["7E8","7E9"]},
 "rpt":{"move_s":10,"park_s":600,"obd_s":30,"health_s":300},
 "e2ee":{"v":1,"dk":"<b64u 65 B>","ds":"<b64u 65 B>","paired":true,"grp":"<group uuid>","ep":3}}
```
`obd.reply` (since 1.8.3, also in the sealed info) = does this car answer standard OBD-II
questions? Absent = not known yet; `ok`; `none` = CAN traffic on the port, but nobody answers;
`refused` = the engine unit answers, but refuses the standard questions; `no_can` = no CAN
traffic at all. The last three are decided only after 3 failed attempts, silence only while
GNSS shows more than 10 km/h (`services/obd/obd_logic.h`). Kept over restarts; forgotten when
the tracker is plugged in again. Clients then say that this car gives no engine values.

`e2ee` = the device's **public** keys (DK ECDH, DS ECDSA, P-256 uncompressed points) and
pairing state (`grp` `""` / `ep` `0` while unpaired) – untrusted until verified by
pairing. The vehicle part is sent sealed as `e2e/info` after each connect / `report info`:
`{"ts":...,"up":...,"obd":{"vin":"JTDBR32E720123456","pids":["rpm","speed",...]},
"immob":{"fitted":true,"state":"off"}}` (also re-sent after every immobilizer change, at
every ignition on - the copy from connect usually predates the drive: no VIN, no PIDs - and
as soon as a VIN is learned later). VIN = mode 09 PID 02, asked from the engine ECU first,
then every other ECU found; some cars (often Japanese-market) report only a frame number
(`ZE4-1234567`) or no VIN at all - then `vin` is absent.
Since 1.1.12 the sealed info also carries the runtime totals (`src/core/runtime.h`):
`"rt":{"life_s":..,"msl_s":..,"pwr_on":..,"since":..,"act_s":..,"park_s":..,"up_s":..,"boots":..}`
- `act_s` / `park_s` = active vs parked standby seconds (how the vehicle is used:
E2EE-class, therefore only here, never in plaintext `health`); `up_s` = since the last
start, `boots` = starts in total. Updated with every sealed info (connect, ignition on).
Since 1.5.0 the sealed `obd` part may also carry `"car":{"id","rev","st","ok":[keys]}` (car
profile and which of its values this car answers; `st` = `testing | ready | other_car`) and
`"cal":["37805-6L2-A540"]` (calibration ids of the engine unit, only for cars without a
17-character VIN).

## Server → device: commands

The device subscribes to exactly three topics: `<root>/<id>/cmd` (plaintext ops
commands), `<root>/<id>/pair` (E2EE pairing) and `<root>/<id>/e2e/cmd` (E2EE commands).

Publish to `<root>/<id>/cmd` (QoS 1), either plain text or JSON:
```
status
{"id":"42","cmd":"config set rpt_move_s 5"}
```
Reply on `<root>/<id>/cmd/resp`:
```json
{"id":"42","cmd":"config set rpt_move_s 5","ok":true,"ts":...,"out":"rpt_move_s saved ..."}
```
The command set is the same as the USB console – send `help`. The most useful ones:

| command | |
|---|---|
| `status` | everything at a glance |
| `live <s>` / `live 0` | live map mode: loc every `rpt_live_s` for s seconds (max 300), see "Live mode" |
| `led` / `led test` | status LED meaning (member class: it can show the immobilizer) / lamp test (ops admin); `docs/STATUS_LED.md` |
| `config list` / `config set <key> <value>` | change any setting remotely (saved in flash) |
| `report loc\|obd\|dtc\|health\|info` | send a message now |
| `logs 4000` | last 4 KB of the device log |
| `log 4` | raise log level (5 = full AT trace) |
| `at AT+CPSI?` | raw modem command |
| `config set engine_cc 1500` | since 1.8.11: engine size in cm3 (0 = not known). Petrol cars without an air flow sensor then get a fuel estimate (`fuel_lph_est`, `fuel_src` = `est`) |
| `config set night_rb_h 3` | since 1.8.10: planned restart of modem and tracker once a night while parked, in this local hour (-1 = off; `tz_min` = local time minus UTC in minutes, default 360). Conditions: docs/ARCHITECTURE.md "Night restart" |
| `rat auto\|lte\|gsm` | network mode |
| `rat test2g` | since 1.5.4: go to 2G once as if LTE data had failed; returns to LTE by itself (first look after 3 min). Needs `rat auto` |
| `modem recover 1..5` | force a recovery step |
| `gps cold\|hot\|agnss` | GNSS control |
| `dtc read` / `dtc clear confirm` | fault codes |
| `can sniff on` / `can rescan` | CAN bus debugging |
| `ota <url> version=x.y.z size=<n> sha256=<hex> sig=<b64u>` | signed firmware update (USB console also: unsigned / `force`) |
| `safemode on\|off`, `reboot` | `reboot`: since 1.8.9 the answer (`ok`, "rebooting in a few seconds") is sent first and the restart follows 3 to 10 s later. Before, the tracker restarted inside the command and **never answered**. Either way the proof of a restart is a higher `boot` in `info` |
| `release <org-id>` | since 1.3.0, staff release (web portal E2EE_PROTOCOL.md §4 step 4b): forget the owner (pin, DEKs, alert rules/fences, SMS control) if `<org-id>` is the pinned organization; keeps DK/DS and the pairing code (same label) and the immobilizer state. Answer `released` or `error: unpaired\|org\|args`; event `e2ee_released`. 1.2.0 answers `unknown command` |
| `release grp <group-id>` | since 1.4.2: the same, naming the pinned key group (`info.e2ee.grp`) instead of the organization, so a tracker whose owner account was deleted can be released too. `error: grp` when it is not the pinned group. Older firmware prints the usage and changes nothing |
| `mqtt newpass <password>` / `mqtt reconnect` | remote password change with fallback (see *Provisioning*) |

**Command classes** (`src/services/cmd_class.h`, E2EE_PROTOCOL §8.2):

| class | commands | plaintext `cmd` | E2EE `e2e/cmd` |
|---|---|---|---|
| ops | `status net obd mqtt tasks counters queue logs log config list/get modem rat report ver can help` | yes – once paired, positions / cell ids / VIN / trip in the output are replaced by `<e2ee>` | signer group or org |
| ops-admin | `reboot ota release <org> / release grp <group> config set/reset log <n> mqtt reconnect/newpass modem recover rat <m> safemode <x> gps <restart>` | yes | signer **org** |
| member | `gnss gps pids dtc dtc read alerts diag car immobilize status phone get wifi get` | only while unpaired (`diag`, `car <sub>`: never ³) | signer group or org |
| admin | `dtc clear at can sniff/rescan queue clear config set <server keys> ⁴ immobilize on/off geofence ussd phone set/clear wifi set/test/clear` | only while unpaired (`immobilize`, `ussd`, `phone set/clear`, `wifi <sub>`: never ³) | signer **org** |
| local | `e2ee ...`, `config set immob_*`, `can send`, `can sleeptest` (since 1.8.6), any line with a control character inside | never | never (USB console only) |

³ `cmdclass::e2eOnly`: `diag` (its result is a sealed report), `car set/get/test/clear` (the
profile tells which car this is) and `immobilize` other than
`status` are refused on plaintext `cmd` even while unpaired.

⁴ since 1.8.6: `mqtt_host mqtt_host2 mqtt_port mqtt_port2 mqtt_tls mqtt_user topic_root` - which
server a paired tracker belongs to is its owner's decision. To move the server, change its DNS
name's address. `queue clear` deletes the owner's unsent history. `config reset confirm` keeps
the way to the server (`mqtt_*`, `apn*`, `sim_pin`, `topic_root`, `modem_baud`, `geo_url`) and the
relay wiring; `safemode on` ends by itself after 24 h. String settings may not contain `"`.
**Before 1.8.6 a line feed in front of a command hid it from these classes**; the portal never
sends one.

A refused plaintext command answers `{"ok":false,"out":"refused: member command - send it
end-to-end encrypted (e2e/cmd)"}`. While paired, `logs` returns sanitized logs only: the
log points of gnss, obd, cellular and the AT trace print `<e2ee>` instead of coordinates,
VIN, CAN payloads and cell ids, and the ring buffer is purged at the moment of pairing.

## End-to-end encryption (E2EE)

Normative: web portal `docs/E2EE_PROTOCOL.md` (§4 pairing, §6.2 bundles, §7 key
announcements + envelopes, §8 commands, **§13 wire formats**). All binary values are
base64url without padding; integers are JSON numbers. Firmware: `src/services/e2ee/`.

| message | topic | JSON |
|---|---|---|
| PairRequest | portal → `pair` | `{"v":1,"imei","org","os_pub","osv"?,"bundle":<GroupBundle>,"nc","mac"}` (`osv` = version of `os_pub`, default 1) |
| PairResponse | device → `pair/resp` | `{"v":1,"imei","nd","mac","sig"}` |
| GroupBundle | in PairRequest / keyupdate | `{"v":1,"org","grp","epoch","gke_pub","gks_pub","issued_at","sig"}` |
| Key update | portal → `cmd` (plain) | `{"id":"ku-<grp>-<epoch>","cmd":"keyupdate <GroupBundle compact JSON>"}` |
| KeyAnnouncement | device → `keyx` (QoS1, retained) | `{"v":1,"imei","grp","epoch","kid","wrapped":{"e","n","c"},"ts","sig"}` |
| Data envelope | device → `e2e/<type>` | `{"v":1,"kid","s","n","c"}` |
| CmdEnvelope | portal → `e2e/cmd` | `{"v":1,"imei","id","signer":"group"\|"org","epoch","wrapped":{"e","n","c"},"sig"}` |
| Device keys | device → `info.e2ee` | `{"v":1,"dk","ds","paired","grp","ep","osv"}` (`osv` = pinned org key version, 0 unpaired) |
| OsRotate ² | portal → `cmd` (plain) | `osrotate {"v":1,"org","osv","os_pub","sig"}` |

² E2EE_PROTOCOL §6.5: signed bytes `tlv("svx-os-rotate-v1", org, osv, os_pub)` under the
pinned key; accepted only with a higher `osv`, so statements are applied in order. The
portal queues one per paired tracker on rotation and re-sends missed ones when `info`
reports an older `osv`.

### Device identity and the factory label
At first boot the tracker generates DK, DS and a 16-byte pairing code PC with the hardware
RNG and stores them in NVS (namespace `e2ee`; production devices enable NVS + flash
encryption). Private keys and PC never go over MQTT. The factory prints the label from
the USB console:
```
> e2ee pairing-code
SVX1:860710056784732:BH3B2ISI6VIEH67G6MREQFHONA
```
(`SVX1:<IMEI>:<PC base32, RFC 4648 alphabet, no padding>` – printed as text + QR). The
customer types/scans it in the portal; the server never sees it.

### Pairing
1. Portal publishes a PairRequest on `pair`. The tracker answers only while **unpaired**,
   at most **5 requests per hour** (the counter survives reboots).
2. It recomputes `mac = HMAC(PK, tlv("svx-pair-req-v1", imei, DK.pub, DS.pub, org, os_pub,
   bundle.sig, nc))` with **its own** keys and PC, compares in constant time, checks the
   bundle signature under the offered `os_pub` and `bundle.org == org`.
3. It pins org, `os_pub`, group, epoch, `gke_pub`, `gks_pub` (NVS), publishes the
   PairResponse on `pair/resp`, then `info` (now `paired:true`), a `keyx`, and the sealed
   `e2e/info`. Rejected requests get no answer (counter `e2ee_pair_fail`, log line).

### Key update (group epoch change)
Plaintext command `keyupdate <GroupBundle>` (reply on `cmd/resp`, `cmd` echoed as
`"keyupdate"`, `out` = `"epoch N"` or the reason). Accepted only if signed by the pinned
`os_pub`, same org, and `epoch` > the pinned epoch for the same group (rollback
protection); a bundle of a *different* group is accepted at any epoch (still signed by
OS) and replaces the group. The previous `gks_pub` of the same group is kept so commands
signed in the previous epoch still verify. Every accepted bundle → new `info` + new DEK.

### Key announcements and envelopes
A fresh DEK (32 B) with key id `kid` (8 B) is announced on `keyx` (QoS1, retained, offline
buffered) – wrapped to `GKe` with context `("dek", imei, grp, epoch, kid)` and signed by DS –
at boot when paired, every 24 h, after 2^20 envelopes, and on every new epoch. `ts` is the
device clock (`0` if the clock was still unknown at that moment). Envelopes carry a
per-kid sequence `s` (1, 2, …) and a random 12-byte nonce; `aad = tlv("svx-data-v1",
imei, type, kid, s)`. Messages produced offline are stored **already sealed** and replayed
unchanged (apart from the plaintext `dly` key in front, see "Offline queue"). DEKs that buffered envelopes may still reference (max 4) are kept in NVS until
the buffer is flushed; if the tracker reboots with a non-empty buffer it re-announces those
of the current group/epoch (fresh wrap + signature, same `kid`).

### E2EE commands
CmdEnvelope on `e2e/cmd`; inside: `{"id","cmd","args","ts","exp"}`. The tracker verifies
the signature – signer `group` with the pinned `gks_pub` of the current epoch (or the
previous one, with its epoch number), signer `org` with `os_pub` – unwraps with DK, checks
`ts ≤ now+60`, `now ≤ exp ≤ ts+600` (skipped only while the device clock is unknown; the
id check still applies), and that `id` is not among the last 256 command ids (stored in
NVS, survives reboots). Then the class check above; the command line `cmd` runs through
the normal command table; `alerts` commands go to the alert service with the decrypted `args` object,
`diag` to the OBD service with the command id, `immobilize` to the immobilizer service. The reply is an `e2e/cmdresp`
envelope: `{"id","cmd","ok","out","ts"}`. Unauthenticated / expired / replayed commands
get no reply (counter `e2ee_cmd_rej`).

### Alert rules (`alerts`, E2EE only)
Web portal `docs/ALERTS.md` §2. Member class; the config travels in the command's `args`:
`{"id","cmd":"alerts set","args":{AlertConfig v1},"ts","exp"}`, `alerts get`, `alerts clear`,
`alerts guard on|off|status` (parked guard, 1.1.18, `docs/ALERTS.md` §3.1).

| cmd | `ok` / `out` |
|---|---|
| `alerts set` | `true` / `"rev N"`; `false` / `"invalid <field>"` (`v rev geofences overspeed idle low_voltage ignition dtc harsh tow guard power`, `"invalid field"` for an unknown key, `"invalid args"` for a missing / non-object `args`, `"invalid size"` > 4096 B), `"stale rev"` (rev ≤ highest rev ever stored), `"storage error"` |
| `alerts get` | `true` / the stored AlertConfig JSON text (`"{}"` when none) |
| `alerts clear` | `true` / `"cleared"` (the rev is kept, so an old config cannot be replayed); disarms the guard |
| `alerts guard on` | `true` / `"armed"`; `false` / `"no guard rule"` |
| `alerts guard off` | `true` / `"disarmed"` (blocks auto-arming until the vehicle is driven) |
| `alerts guard status` | `true` / `{"armed","auto","since","anchor","trig":[...]}` |

Validation is complete before anything is stored; a refused config changes nothing. The
config lives in NVS namespace `alerts` (fence state + DTC baseline too) and is never logged
or published in plaintext. Over plaintext `cmd` / the USB console `alerts` prints only a
summary (rev, number of fences, rules on); `e2ee factory-reset confirm` erases config and
rev. Size: a 4096-byte config gives a ~6 KB CmdEnvelope (MQTT RX buffer 8 KB, CmdEnvelope
ciphertext limit 6144 B).

### Car profiles (`car`, E2EE only, since 1.5.0)
Web portal `docs/CAR_PROFILES.md`. Member class; `car set` carries a signed profile in `args`:
`{"p":"<b64u profile>","sig":"<b64u>"}`. Answers: `set <id> rev <n>`, or `invalid args`,
`invalid size`, `bad signature`, `invalid <field>`, `storage error`. `car get`, `car test`
(test all questions again), `car clear`. Stored in flash (LittleFS `/car.bin`), erased by
`release` and the factory reset, never logged. The USB console `car` prints counts only.

### USB console (never over MQTT)
| command | |
|---|---|
| `e2ee info` | pairing state, org, group/epoch, public keys, current kid/seq, kept DEKs, attempts |
| `e2ee pairing-code` | `SVX1:<IMEI>:<base32>` for the label |
| `e2ee factory-reset confirm` | erase keys, pins, DEKs, replay ring; generate a new identity → new label needed (unpair / transfer) |

Local link (app <-> tracker over BLE / Wi-Fi, not MQTT): web portal
`docs/E2EE_PROTOCOL.md` §14, firmware `docs/ARCHITECTURE.md` "Local link". It carries the
same payloads as the topics above (`{"t":"data","type":"loc","p":{...}}`), sealed per session;
console `local` shows its state. Since 1.4.0 an unpaired tracker can also be paired over
BLE by the mobile app (§14.7); it still publishes the PairResponse on `pair/resp` (queued
until online) - the portal ignores it when the app already delivered it.

Counters (`health.cnt`): `e2ee_sealed e2ee_withheld e2ee_keyx e2ee_pair_ok e2ee_pair_fail
e2ee_bundle_ok e2ee_bundle_rej e2ee_cmd_ok e2ee_cmd_rej`; alerts: `alert_raised alert_drop`;
diagnosis / immobilizer: `diag_sent diag_fail diag_refused immob_changes`; local link:
`local_sessions local_auth_fail local_drop local_cmds local_wifi_on local_hist` (records handed to a phone, 1.6.0).

## OTA

Images must be **signed** with the offline firmware signing key (web portal
`docs/E2EE_PROTOCOL.md` §8.4). Release flow:

1. Bump `FW_VERSION` in `include/fw_version.h`, build: `pio run -e fleet_tracker` →
   `.pio/build/fleet_tracker/firmware.bin`.
2. Sign (offline, release manager's machine):
   `python3 tools/fw_sign.py sign .pio/build/fleet_tracker/firmware.bin --key ~/.servotrix/fw-signing-key.pem`
   → `firmware.bin.sig.json` (version, size, sha256, sig).
3. Upload `.bin` + `.sig.json` in the portal console (**Firmware**); it verifies the
   signature and serves the image with HTTP Range support. Roll it out to one tracker, then
   to the fleet. The portal sends the plaintext command
   `ota <url> version=<x.y.z> size=<bytes> sha256=<hex> sig=<b64u>`.
4. The tracker refuses: bad / missing signature, version not newer than the running one,
   a vehicle that is moving (`err` "vehicle is moving - retry when parked"), wrong size or
   hash after download. The command answer (`cmd/resp`) says `OTA refused: <reason>` at
   once; otherwise it reports `event` `ota` (`state` refused/start/progress/installed/failed,
   `pct`, `version`, `signed`, `err`), reboots into the new image and confirms it (`ota_confirmed`)
   once MQTT works. If the new image cannot reach MQTT within `ota_confirm_s` (default 20 min since 1.8.4, 5 min before; or crashes
   / resets before that), the bootloader **rolls back automatically** to the previous firmware.
5. **Through a phone** (since 1.8.2, web portal `docs/E2EE_PROTOCOL.md` §14.9): a member's app next
   to the tracker hands the same signed image over by Bluetooth. Same checks; it may be received
   while driving and is installed when parked. An image that came while the tracker had no server
   connection for 10 min has 24 h, and an authenticated app session confirms it like MQTT does.

**Board identity (`hw`) is part of the signature** (`HW_REVISION` in `include/fw_version.h`):
a tracker installs only images signed for its own `hw`. Firmware 1.3.1 renamed the board
from `Nabil-V0.3` to `OBD-V0.3` (user decision 2026-12-21, before any tracker was sold), so
a tracker on 1.2.0-1.3.0 refuses 1.3.1+ over the air ("signature invalid") and needs one USB
flash (factory station or `pio ... -t upload`); after that OTA works again. Never rename
`hw` again for boards in the field - a new board revision gets a new name. Allowed
characters: `A-Z a-z 0-9 . _ -` (portal `NAME_RE`; the name is also part of file names).
