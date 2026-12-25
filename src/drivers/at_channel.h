#pragma once
// AT command channel for the SIMCom A76xx.
//
// NOT thread safe by design: only the cellular task talks to the modem.
// Other tasks send requests to the cellular task (see services/cellular.h).
//
// Features
//  - printf-style commands with timeouts, final result detection
//  - "OK + result URC" commands (HTTPACTION, CMQTTCONNECT, NETOPEN ...)
//  - '>' prompt commands with binary payload (CMQTTTOPIC/PAYLOAD ...)
//  - unsolicited result codes are routed to a handler even mid-command
//  - incoming MQTT messages (+CMQTTRX...) are read by exact length
//  - modem sleep (AT+CSCLK=1): with a DTR control installed, every command first wakes
//    the modem (DTR low + "AT" until OK) if the owner had released it to sleep
//    (cellular.cpp decides when: parked and idle). URCs still arrive while it sleeps -
//    the modem wakes itself to send them (A76XX sleep mode application note).
#include <Arduino.h>

enum class At : uint8_t { OK, ERROR, TIMEOUT };

// Collected response lines of one command ('\n' separated).
class AtResp {
 public:
  char   buf[1536];
  size_t len = 0;
  void clear() { len = 0; buf[0] = 0; }
  void add(const char* line);
  // Copy the text after `prefix` from the n-th matching line. Returns false if absent.
  bool get(const char* prefix, char* out, size_t outLen, int nth = 0) const;
  bool has(const char* text) const { return strstr(buf, text) != nullptr; }
  // First line that is not "OK"
  bool first(char* out, size_t outLen) const;
};

typedef void (*UrcHandler)(const char* line);
typedef void (*MqttRxHandler)(const char* topic, const char* payload, size_t len);

class AtChannel {
 public:
  void begin(HardwareSerial& port, int rxPin, int txPin, uint32_t baud);
  void setBaud(uint32_t baud);
  void setUrcHandler(UrcHandler h) { _urc = h; }
  void setMqttRxHandler(MqttRxHandler h) { _mqttRx = h; }
  // Called at least every 100 ms while waiting for the modem (some answers take minutes).
  // It must not use this channel.
  void setWaitHook(void (*h)()) { _wait = h; }

  // Send command, wait for OK / ERROR / +CME ERROR.
  At cmd(uint32_t timeoutMs, AtResp* resp, const char* fmt, ...) __attribute__((format(printf, 4, 5)));
  // Send command, wait for OK *and* a line starting with urcPrefix (copied to urcOut).
  At cmdUrc(uint32_t timeoutMs, const char* urcPrefix, char* urcOut, size_t urcLen, AtResp* resp,
            const char* fmt, ...) __attribute__((format(printf, 7, 8)));
  // Send command, wait for the "> " prompt (or the "DOWNLOAD" line of AT+HTTPDATA), write
  // data, wait for the final result.
  At cmdData(uint32_t timeoutMs, const void* data, size_t len, AtResp* resp, const char* fmt, ...)
      __attribute__((format(printf, 6, 7)));
  // Command that returns "<hdrPrefix> <n>" followed by n raw bytes (e.g. AT+HTTPREAD).
  // Copies up to cap bytes into dst, *got = bytes received.
  At cmdReadBlock(uint32_t timeoutMs, const char* hdrPrefix, uint8_t* dst, size_t cap, size_t* got,
                  const char* fmt, ...) __attribute__((format(printf, 7, 8)));
  // Wait for a line starting with prefix (others are dispatched as URCs).
  bool waitLine(const char* prefix, uint32_t timeoutMs, char* out = nullptr, size_t outLen = 0);
  // Read exactly n raw bytes (binary safe).
  size_t readRaw(uint8_t* dst, size_t n, uint32_t timeoutMs);
  // Dispatch whatever unsolicited data is pending. Non blocking.
  void poll();
  // Quick "AT" check.
  bool ping(uint32_t timeoutMs = 600);
  // Block the calling (cellular) task until UART bytes are buffered or timeoutMs passes.
  // Event driven: the UART driver's RX event (FIFO threshold / line idle) runs onReceive ->
  // task notification. Falls back to 1-tick polling if the event never comes.
  bool waitRx(uint32_t timeoutMs);
  struct RxWaitStats { uint32_t events, woken, timeouts, polled; bool eventsOk; };
  static RxWaitStats rxWaitStats();
  // Raw passthrough for the debug console (bypasses parsing).
  void writeRaw(const char* s) { ensureAwake(); _port->print(s); }

  // ---- modem sleep (DTR). dtr(true) = modem awake.
  void setDtrControl(void (*dtr)(bool awake)) { _dtr = dtr; }
  // Release DTR: the modem may sleep whenever it is idle. Next command wakes it.
  void releaseToSleep();
  // Hold the modem awake (DTR low) without sending anything.
  void holdAwake();
  bool released() const { return _released; }
  // Wake + verify with "AT". false = modem did not answer within ~1.2 s.
  bool ensureAwake();
  // Diagnosis: release DTR, wait, send "AT" WITHOUT waking. true = no answer = the modem
  // really sleeps. Leaves the modem awake again.
  bool probeSleeps(uint32_t settleMs);
  uint32_t wakeCount() const { return _wakes; }
  uint32_t wakeFailCount() const { return _wakeFails; }

  const char* lastError() const { return _err; }
  uint32_t lastRxMs() const { return _lastRx; }
  uint32_t lastTxMs() const { return _lastTx; }

 private:
  enum ReadKind : uint8_t { NONE, LINE, PROMPT };
  ReadKind readLine(uint32_t timeoutMs, bool allowPrompt);
  void sendCmd(const char* fmt, va_list ap);
  bool isUrc(const char* line) const;
  void dispatchUrc(const char* line);
  void handleMqttRx();
  At collect(uint32_t timeoutMs, AtResp* resp, const char* urcPrefix, char* urcOut, size_t urcLen);

  HardwareSerial* _port = nullptr;
  UrcHandler _urc = nullptr;
  MqttRxHandler _mqttRx = nullptr;
  void (*_wait)() = nullptr;
  char _line[800];  // longest line: a full USSD answer as UCS2 hex (182 characters, ~750 bytes)
  size_t _lineLen = 0;
  uint32_t _joinAt = 0;  // joining a multi-line +CUSD answer since (0 = no), see at_lines.h
  char _cmd[64];        // command being executed (for echo + own-response detection)
  char _cmdPrefix[24];  // e.g. "+CPIN" for AT+CPIN?
  char _err[64];
  uint32_t _lastRx = 0;
  uint32_t _lastTx = 0;
  void (*_dtr)(bool) = nullptr;
  bool _released = false;
  bool _waking = false;
  uint32_t _wakes = 0, _wakeFails = 0;
  bool rawOk(uint32_t timeoutMs);
};
