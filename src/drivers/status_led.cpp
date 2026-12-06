#include "drivers/status_led.h"
#include <atomic>
#include "board_pins.h"
#include "core/config.h"

// neopixelWrite() was renamed rgbLedWrite() in Arduino-ESP32 3.x
static inline void ledWrite(uint8_t r, uint8_t g, uint8_t b) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  rgbLedWrite(PIN_STATUS_LED, r, g, b);
#else
  neopixelWrite(PIN_STATUS_LED, r, g, b);
#endif
}

namespace led {

using ledlogic::Code;

// written by the app task (update), read by tick (same task) and the console (other task)
static std::atomic<uint8_t> s_code{(uint8_t)Code::Boot};
static std::atomic<uint8_t> s_ops{(uint8_t)Code::Boot};
static std::atomic<uint32_t> s_lampUntil{0};  // tick count until which the lamp test runs
static uint32_t s_tick = 0, s_patternStart = 0;
static uint8_t s_last[3] = {1, 1, 1};

static void write(uint8_t r, uint8_t g, uint8_t b) {
  if (r == s_last[0] && g == s_last[1] && b == s_last[2]) return;  // RMT write only on change
  s_last[0] = r, s_last[1] = g, s_last[2] = b;
  ledWrite(r, g, b);
}

static void setCode(Code c) {
  if ((uint8_t)c != s_code.load()) {
    s_code = (uint8_t)c;
    s_patternStart = s_tick;  // start the new rhythm at its beginning (first flash now)
  }
}

void begin() {
  s_tick = 0;
  s_lampUntil = ledlogic::LAMP_TEST_TICKS;
  write(0, 0, 0);
}

void update(const ledlogic::Inputs& in) {
  setCode(ledlogic::choose(in));
  ledlogic::Inputs ops = in;
  ops.immob = 0;
  s_ops = (uint8_t)ledlogic::choose(ops);
}

void forceOta() { setCode(Code::Ota); }

void lampTest() { s_lampUntil = s_tick + ledlogic::LAMP_TEST_TICKS; }

Code code() { return (Code)s_code.load(); }
Code opsCode() { return (Code)s_ops.load(); }

void tick() {
  const int32_t lb = cfg().led_bright;
  const uint8_t bright = (uint8_t)(lb < 0 ? 0 : lb > 255 ? 255 : lb);
  uint8_t r, g, b;
  const uint32_t lampUntil = s_lampUntil.load();
  if (s_tick < lampUntil) {
    // (led_bright 0 = hidden installation: the lamp test stays dark too)
    const uint32_t start = lampUntil - ledlogic::LAMP_TEST_TICKS;
    ledlogic::lampTest(s_tick - start, bright, r, g, b);
  } else {
    ledlogic::render(code(), s_tick - s_patternStart, bright, r, g, b);
  }
  write(r, g, b);
  s_tick++;
}

void print(Print& out) {
  const Code c = code();
  out.printf("LED %s (%s): %s%s\n", ledlogic::pattern(c), ledlogic::name(c), ledlogic::meaning(c),
             cfg().led_bright <= 0 ? "  [LED off: led_bright 0]" : "");
}

}  // namespace led
