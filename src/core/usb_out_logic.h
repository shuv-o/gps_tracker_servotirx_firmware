// usb_out_logic.h - pure helpers of the USB console output path (no Arduino, host-tested
// in test/usbout_host).
//
// Why: the ESP32-S3 USB console (Arduino HWCDC) drops bytes silently. A write() that
// cannot take the driver's TX lock within its timeout returns 0, a write that waits too
// long for the host returns a short count. Console answers were printed in many small
// pieces while other tasks logged at the same time, so pieces were lost or interleaved
// ("e2ee_withhee2ee_keyx"), and the factory station / provision_usb.py could not parse
// them (2026-12-14). The fix (src/core/log.cpp, src/services/commands.cpp):
//   1. one USB output lock for logs AND console answers - whole lines, never mixed;
//   2. console answers are line-buffered (LineBuf) - one write per line, not per print();
//   3. writeAll() retries short writes until a deadline instead of dropping the rest.
#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace usbout {

// Writes all n bytes through `wr` (returns the bytes it accepted, 0 allowed), retrying
// until everything is out or `now()` passes `deadlineMs`. `pause()` runs between
// attempts that made no progress (a 1 ms delay on the device). Returns bytes written.
template <typename Write, typename Now, typename Pause>
size_t writeAll(const uint8_t* buf, size_t n, uint32_t deadlineMs, Write wr, Now now, Pause pause) {
  size_t done = 0;
  while (done < n) {
    size_t k = wr(buf + done, n - done);
    if (k > n - done) k = n - done;  // defensive: never run past the buffer
    done += k;
    if (done >= n) break;
    if ((int32_t)(now() - deadlineMs) >= 0) break;  // wrap-safe
    if (!k) pause();
  }
  return done;
}

// Line buffer: collects output and hands complete lines (or a full buffer) to a sink in
// one piece. CAP bytes; a longer line is passed on in CAP-sized parts.
template <size_t CAP>
struct LineBuf {
  uint8_t buf[CAP];
  size_t len = 0;

  template <typename Sink>
  size_t put(const uint8_t* p, size_t n, Sink sink) {
    for (size_t i = 0; i < n; i++) {
      buf[len++] = p[i];
      if (p[i] == '\n' || len == CAP) flush(sink);
    }
    return n;
  }

  template <typename Sink>
  void flush(Sink sink) {
    if (!len) return;
    sink(buf, len);
    len = 0;
  }
};

}  // namespace usbout
