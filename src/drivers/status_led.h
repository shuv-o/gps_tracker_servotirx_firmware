#pragma once
// RGB status LED (GPIO21, addressable). The pattern language (colour = category, rhythm =
// detail, priorities) lives in drivers/led_logic.h; the user manual is docs/STATUS_LED.md.
// The app task feeds the device state once a second (update) and calls tick() every 100 ms.
// Brightness: config led_bright (0 = off, e.g. hidden installation).
#include <Arduino.h>
#include "drivers/led_logic.h"

namespace led {
void begin();                              // power-on lamp test (red, green, blue, white)
void update(const ledlogic::Inputs& in);   // app task, ~1 Hz
void forceOta();                           // OTA download started (before the next update)
void tick();                               // call every ~100 ms
void lampTest();                           // console `led test`
ledlogic::Code code();                     // what the LED shows now
// Code without the immobilizer (E2EE-class state): for the plaintext health message.
ledlogic::Code opsCode();
void print(Print& out);                    // console `led`
}  // namespace led
