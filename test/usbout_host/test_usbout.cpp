// Host test: USB console output helpers (src/core/usb_out_logic.h).
// Simulates the HWCDC driver's failure modes: writes that take nothing (TX lock timeout),
// short writes (ring buffer full) and a host that stops reading for good.
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#include "core/usb_out_logic.h"

static int s_fail = 0, s_pass = 0;
#define CHECK(c)                                                  \
  do {                                                            \
    if (c) s_pass++;                                              \
    else { s_fail++; printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); } \
  } while (0)

using usbout::LineBuf;
using usbout::writeAll;

static const uint8_t* B(const char* s) { return (const uint8_t*)s; }

int main() {
  // --- writeAll
  {  // everything accepted at once
    std::string got;
    uint32_t t = 0;
    size_t n = writeAll(B("hello\n"), 6, 250,
                        [&](const uint8_t* p, size_t k) { got.append((const char*)p, k); return k; },
                        [&] { return t; }, [&] { t++; });
    CHECK(n == 6 && got == "hello\n");
  }
  {  // driver takes 0 twice (lock timeout), then 3 bytes at a time: nothing lost, in order
    std::string got;
    uint32_t t = 0;
    int calls = 0;
    size_t n = writeAll(B("abcdefghij"), 10, 250,
                        [&](const uint8_t* p, size_t k) -> size_t {
                          if (calls++ < 2) return 0;
                          size_t m = k < 3 ? k : 3;
                          got.append((const char*)p, m);
                          return m;
                        },
                        [&] { return t; }, [&] { t++; });
    CHECK(n == 10 && got == "abcdefghij");
    CHECK(t == 2);  // paused only after the attempts without progress
  }
  {  // host gone: gives up at the deadline, reports what was written
    std::string got;
    uint32_t t = 1000;
    int calls = 0;
    size_t n = writeAll(B("0123456789"), 10, 1000 + 50,
                        [&](const uint8_t* p, size_t k) -> size_t {
                          if (calls++) return 0;
                          got.append((const char*)p, 4);
                          (void)k;
                          return 4;
                        },
                        [&] { return t; }, [&] { t++; });
    CHECK(n == 4 && got == "0123");
    CHECK(t == 1050);
  }
  {  // deadline across millis() wrap
    uint32_t t = 0xFFFFFFF0u;
    size_t n = writeAll(B("xy"), 2, 0xFFFFFFF0u + 0x20, [&](const uint8_t*, size_t) -> size_t { return 0; },
                        [&] { return t; }, [&] { t++; });
    CHECK(n == 0 && t == 0x10);
  }
  {  // a driver that claims more than asked never runs past the buffer
    size_t n = writeAll(B("ab"), 2, 10, [&](const uint8_t*, size_t k) -> size_t { return k + 5; },
                        [&] { return 0u; }, [&] {});
    CHECK(n == 2);
  }
  {  // n = 0 writes nothing
    int calls = 0;
    size_t n = writeAll(B(""), 0, 10, [&](const uint8_t*, size_t) -> size_t { calls++; return 0; },
                        [&] { return 0u; }, [&] {});
    CHECK(n == 0 && calls == 0);
  }

  // --- LineBuf
  {  // pieces of print() become one write per line
    LineBuf<64> lb;
    std::vector<std::string> out;
    auto sink = [&](const uint8_t* p, size_t n) { out.emplace_back((const char*)p, n); };
    lb.put(B("e2ee_withheld"), 13, sink);
    lb.put(B("        "), 8, sink);
    CHECK(out.empty());
    lb.put(B("2\ne2ee_keyx 1\n"), 14, sink);
    CHECK(out.size() == 2);
    CHECK(out.size() == 2 && out[0] == "e2ee_withheld        2\n" && out[1] == "e2ee_keyx 1\n");
    CHECK(lb.len == 0);
  }
  {  // flush sends a partial line; empty flush sends nothing
    LineBuf<64> lb;
    std::vector<std::string> out;
    auto sink = [&](const uint8_t* p, size_t n) { out.emplace_back((const char*)p, n); };
    lb.flush(sink);
    CHECK(out.empty());
    lb.put(B("no newline"), 10, sink);
    lb.flush(sink);
    CHECK(out.size() == 1 && out[0] == "no newline");
  }
  {  // a line longer than the buffer goes out in full-buffer parts, nothing lost
    LineBuf<8> lb;
    std::string all;
    int parts = 0;
    auto sink = [&](const uint8_t* p, size_t n) { all.append((const char*)p, n); parts++; CHECK(n <= 8); };
    const char* s = "FACTORY {\"fw\":\"1.1.15\"}\n";
    lb.put(B(s), strlen(s), sink);
    lb.flush(sink);
    CHECK(all == s);
    CHECK(parts == 3);  // 24 bytes: 8 + 8 + 8 (the last ends with the newline)
  }
  {  // put returns what it was given (Print contract)
    LineBuf<4> lb;
    auto sink = [](const uint8_t*, size_t) {};
    CHECK(lb.put(B("abcdefghij"), 10, sink) == 10);
  }

  printf("usbout: %d passed, %d failed\n", s_pass, s_fail);
  return s_fail ? 1 : 0;
}
