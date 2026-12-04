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
// Other parked savings live with their owners: OBD probe backoff (obd.cpp, obd_off_*),
// Wi-Fi rescan backoff (wifiloc.cpp), parked report interval (rpt_park_s).
#include <Arduino.h>

namespace power {
void tick();
bool eco();
void print(Print& out);
}  // namespace power
