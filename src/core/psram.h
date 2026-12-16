#pragma once
// Long-lived buffers in PSRAM instead of internal RAM.
//
// Internal RAM (~320 KB) holds task stacks, drivers, DMA and anything ISR / IRAM code
// touches; PSRAM (8 MB) is plentiful but slower and unusable while the flash cache is off
// (flash writes). Large buffers that live for the whole run, are touched only from task
// context and are not timing-critical are allocated here once instead of as static
// .bss: the MQTT RX payload (8 KB), the alert engine (4.5 KB), OBD values (2 KB) and the
// OTA download block (2 KB). Measured: docs/ARCHITECTURE.md "ESP-IDF build", memory stage.
//
// Why not EXT_RAM_ATTR (static .bss in PSRAM): ESP-IDF 4.4 does not support it on the
// ESP32-S3 (CONFIG_SPIRAM_ALLOW_BSS_SEG_EXTERNAL_MEMORY is ESP32 / ESP32-S2 only).
//
// Safe from global constructors: both frameworks add PSRAM to the heap before C++
// constructors run. Falls back to internal RAM when PSRAM is missing; if even that fails
// the device aborts at boot (fail fast) rather than run with a null buffer.
#include <esp_heap_caps.h>
#include <stdlib.h>

namespace psram {

inline void* alloc(size_t bytes) {
  void* p = heap_caps_calloc(1, bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!p) p = calloc(1, bytes);
  if (!p) abort();
  return p;
}

}  // namespace psram
