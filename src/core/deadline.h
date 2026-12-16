#pragma once
// millis()-wrap-safe deadlines (uptime > 49 days).
// A deadline of 0 always means "due now" - so `x = 0` is a safe "run immediately".
#include <Arduino.h>

inline bool due(uint32_t deadline) { return deadline == 0 || (int32_t)(millis() - deadline) >= 0; }
inline uint32_t after(uint32_t ms) {
  uint32_t t = millis() + ms;
  return t ? t : 1;
}

// Fixed-period task loop: sleep until `last + period` (vTaskDelayUntil, no drift). If the
// body overran the period, do NOT catch up with back-to-back runs (vTaskDelayUntil would
// return at once, every time, without yielding): restart the period from now and give up
// the CPU for one tick so lower-priority tasks on this core (loop / watchdog) still run.
inline void waitPeriod(TickType_t& last, TickType_t period) {
  TickType_t now = xTaskGetTickCount();
  if ((TickType_t)(now - last) >= period) {
    last = now;
    vTaskDelay(1);
    return;
  }
  vTaskDelayUntil(&last, period);
}
