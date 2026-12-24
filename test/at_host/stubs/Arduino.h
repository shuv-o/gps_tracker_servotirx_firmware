#pragma once
// Just enough Arduino / FreeRTOS for at_channel.cpp on the host: a scripted UART and a
// fake clock that only moves while the code waits.
#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <algorithm>
#include <deque>
#include <string>
using std::min;
uint32_t millis();
void fakeWait(uint32_t ms);
typedef void* TaskHandle_t;
typedef uint32_t TickType_t;
#define pdTRUE 1
#define pdMS_TO_TICKS(ms) (ms)
#define SERIAL_8N1 0
inline TaskHandle_t xTaskGetCurrentTaskHandle() { return nullptr; }
inline void xTaskNotifyGive(TaskHandle_t) {}
inline uint32_t ulTaskNotifyTake(int, TickType_t t) { fakeWait(t); return 1; }
inline void vTaskDelay(TickType_t t) { fakeWait(t); }
class HardwareSerial {
 public:
  std::deque<char> rx;
  std::string tx;
  void setRxBufferSize(size_t) {}
  void begin(uint32_t, int, int, int) {}
  void onReceive(void (*)(), bool) {}
  void updateBaudRate(uint32_t) {}
  int available() { return (int)rx.size(); }
  int read() { if (rx.empty()) return -1; char c = rx.front(); rx.pop_front(); return (unsigned char)c; }
  int peek() { return rx.empty() ? -1 : (unsigned char)rx.front(); }
  size_t read(uint8_t* d, size_t n) { size_t k = 0; while (k < n && !rx.empty()) d[k++] = (uint8_t)read(); return k; }
  void print(const char* s) { tx += s; }
  void print(char c) { tx += c; }
  void write(uint8_t c) { tx += (char)c; }
  void write(const uint8_t* d, size_t n) { tx.append((const char*)d, n); }
};
