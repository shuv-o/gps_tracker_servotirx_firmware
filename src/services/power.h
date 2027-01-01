#pragma once
// Parked power saving (docs/ARCHITECTURE.md "Power").
//
// The tracker is wired to the permanent 12 V supply and must not flatten a parked car's
// battery. Without light sleep (the modem UART and the CAN listener must stay responsive)
// the biggest controllable consumer is the ESP32-S3 core clock: 240 MHz -> 80 MHz saves
// roughly 20 mA. The APB bus stays at 80 MHz at both speeds, so UART (modem), SPI
// (TCAN4550), Wi-Fi and USB keep working without re-timing.
//
// Policy, evaluated once a second from loop() (supervisor context):
//   eco (80 MHz) when cfg().pwr_eco = 1 and OBD reports the ignition off for >= 2 min,
//   GNSS sees no movement and no OTA is running; otherwise full speed (240 MHz) at once.
// Modem sleep (cellular.cpp, cfg modem_sleep): parked + idle -> DTR released, the A7672
// sleeps between network events; GNSS polling slows to gnss_park_s.
// Other parked savings live with their owners: OBD probe backoff (obd.cpp, obd_off_*),
// Wi-Fi rescan backoff (wifiloc.cpp), parked report interval (rpt_park_s).
//
// Battery mode (1.1.19, web portal docs/ALERTS.md §3.2): the board has a backup battery.
// When the vehicle supply is gone (tracker unplugged, 12 V cut; sensed by the CAN chip,
// obd::vehicleSupply) every parked saving applies at once - whatever the vehicle does -
// and locations go out every rpt_batt_s. Live mode (live map, guard alert) still wins.
#include <Arduino.h>

namespace power {
void tick();
bool eco();
// Vehicle parked (ignition off >= 2 min, no GNSS movement) - read by cellular (modem
// sleep, slower signal checks) and gnss (slower polling). Thread safe.
bool parked();
// How long it has been parked, 0 = it is not (or someone watches the live map).
uint32_t parkedForS();
// Running on the backup battery: vehicle supply absent (parked() is then true too, unless
// live). Thread safe.
bool onBattery();
// "battery" | "parked" | "active" (health pwr)
const char* modeName();
// Live mode (report::live, someone watches the live map): until `untilMs` (millis) the
// vehicle never counts as parked - GNSS polls fast, the modem stays awake.
void setLiveUntil(uint32_t untilMs);
bool live();
// GNSS polls every second without a map open: the first minutes of a drive (reporter.cpp).
void setFastGnssUntil(uint32_t untilMs);
void holdFastGnss(uint32_t ms);  // at least so long from now, never shortens
bool fastGnss();  // that, or live()
void print(Print& out);
}  // namespace power
