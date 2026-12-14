#include "core/log.h"
#include "core/usb_out_logic.h"
#include <stdarg.h>
#include <esp_log.h>
#include <hal/usb_serial_jtag_ll.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

namespace logx {

static SemaphoreHandle_t s_mtx;
static SemaphoreHandle_t s_usbMtx;  // USB console output (logx::usbWrite)
static constexpr uint32_t USB_WRITE_MS = 250;  // per line; then the rest is given up
static char* s_ring = nullptr;
static size_t s_size = 0, s_head = 0;
static bool s_wrapped = false;
static volatile uint8_t s_level = LOG_INFO;
static volatile bool s_echo = true;
static uint32_t s_errors = 0, s_warns = 0;  // updated atomically

// ESP-IDF component logs ("E (1234) wifi: ...") are printed by esp_log in one vprintf
// call per line; route them through usbWrite as well, so they no longer write the USB
// port concurrently with logs and console answers.
static int idfVprintf(const char* fmt, va_list ap) {
  char b[256];
  int n = vsnprintf(b, sizeof b, fmt, ap);
  if (n < 0) return n;
  if (n > (int)sizeof b - 1) {  // keep the line end of a cut line
    n = sizeof b - 1;
    b[n - 1] = '\n';
  }
  usbWrite((const uint8_t*)b, n);
  return n;
}

void begin(size_t ringBytes) {
  s_mtx = xSemaphoreCreateMutex();
  s_usbMtx = xSemaphoreCreateMutex();
  esp_log_set_vprintf(idfVprintf);
  s_ring = (char*)(psramFound() ? ps_malloc(ringBytes) : malloc(ringBytes));
  s_size = s_ring ? ringBytes : 0;
}

void setLevel(uint8_t lvl) { s_level = lvl > (uint8_t)LOG_VERBOSE ? (uint8_t)LOG_VERBOSE : lvl; }
uint8_t level() { return s_level; }
void setSerialEcho(bool on) { s_echo = on; }

// USB console TX goes straight into the USB-Serial/JTAG hardware FIFO (64 B), NOT through
// Arduino's HWCDC write(): its interrupt handler copies up to 64 B into the FIFO and
// ignores how many bytes actually fit, so the rest of a chunk is lost (seen as missing
// pieces inside console lines, 2026-12-14). Here every partial FIFO write is accounted
// for. RX stays with HWCDC (Serial.read); HWCDC's TX ring stays empty, so its ISR never
// writes the FIFO concurrently. Only this function may write the console.
static volatile bool s_usbStalled = false;  // host stopped reading (port closed): drop fast

static size_t fifoWrite(const uint8_t* p, size_t k) {
  uint32_t w = usb_serial_jtag_ll_write_txfifo(p, k);
  if (w) usb_serial_jtag_ll_txfifo_flush();  // hand the packet to the host
  return w;
}

void usbWrite(const uint8_t* buf, size_t n) {
  if (!n || !Serial.isPlugged()) return;  // no USB host: nothing to keep
  bool locked = s_usbMtx && xSemaphoreTake(s_usbMtx, pdMS_TO_TICKS(2 * USB_WRITE_MS)) == pdTRUE;
  // a host that does not read (port closed) leaves the FIFO full: after one timeout, drop
  // lines at once until it reads again - logging must not slow the tracker down
  if (!s_usbStalled || usb_serial_jtag_ll_txfifo_writable()) {
    size_t w = usbout::writeAll(buf, n, millis() + USB_WRITE_MS, fifoWrite,
                                [] { return (uint32_t)millis(); }, [] { delay(1); });
    s_usbStalled = w < n;
  }
  if (locked) xSemaphoreGive(s_usbMtx);
}
uint32_t errorCount() { return s_errors; }
static volatile ErrorHook s_errHook = nullptr;
void setErrorHook(ErrorHook hook) { s_errHook = hook; }
uint32_t warnCount() { return s_warns; }

static void ringPut(const char* s, size_t n) {
  for (size_t i = 0; i < n; i++) {
    s_ring[s_head++] = s[i];
    if (s_head >= s_size) { s_head = 0; s_wrapped = true; }
  }
}

void write(uint8_t lvl, const char* tag, const char* fmt, ...) {
  static const char LV[] = "-EWIDV";
  char line[320];
  uint32_t ms = millis();
  int n = snprintf(line, sizeof line, "%lu.%03lu %c [%s] ", (unsigned long)(ms / 1000),
                   (unsigned long)(ms % 1000), LV[lvl < 6 ? lvl : 0], tag);
  va_list ap;
  va_start(ap, fmt);
  n += vsnprintf(line + n, sizeof line - n - 2, fmt, ap);
  va_end(ap);
  if (n > (int)sizeof line - 2) n = sizeof line - 2;
  line[n++] = '\n';
  line[n] = 0;

  if (lvl == LOG_ERROR) {
    __atomic_fetch_add(&s_errors, 1, __ATOMIC_RELAXED);
    if (ErrorHook h = s_errHook) h(tag, fmt);
  }
  if (lvl == LOG_WARN) __atomic_fetch_add(&s_warns, 1, __ATOMIC_RELAXED);

  if (s_mtx) xSemaphoreTake(s_mtx, portMAX_DELAY);
  if (s_size) ringPut(line, n);
  if (s_mtx) xSemaphoreGive(s_mtx);
  if (s_echo) usbWrite((const uint8_t*)line, n);  // outside the ring lock: USB may wait
}

void purge() {
  if (!s_size) return;
  xSemaphoreTake(s_mtx, portMAX_DELAY);
  memset(s_ring, 0, s_size);
  s_head = 0;
  s_wrapped = false;
  xSemaphoreGive(s_mtx);
}

size_t tail(char* out, size_t maxBytes) {
  if (!s_size || maxBytes < 2) { if (maxBytes) out[0] = 0; return 0; }
  xSemaphoreTake(s_mtx, portMAX_DELAY);
  size_t avail = s_wrapped ? s_size : s_head;
  size_t n = avail < maxBytes - 1 ? avail : maxBytes - 1;
  size_t start = (s_head + s_size - n) % s_size;
  for (size_t i = 0; i < n; i++) out[i] = s_ring[(start + i) % s_size];
  out[n] = 0;
  xSemaphoreGive(s_mtx);
  // start at a line boundary
  char* nl = strchr(out, '\n');
  if (nl && avail > n) {
    size_t skip = nl - out + 1;
    memmove(out, out + skip, n - skip + 1);
    n -= skip;
  }
  return n;
}

}  // namespace logx
