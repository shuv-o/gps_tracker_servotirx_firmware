#pragma once
// TI TCAN4550-Q1 CAN controller (Bosch M_CAN core) over SPI - classic CAN only
// (OBD-II never uses CAN FD). 40 MHz crystal.
//
// MRAM layout (2 KB @ 0x8000):
//   0x000 1 std filter | 0x010 1 ext filter | 0x020 RX FIFO0 32 x 16 B | 0x300 TX FIFO 8 x 16 B
#include <Arduino.h>

struct CanFrame {
  uint32_t id;
  bool     ext;
  uint8_t  dlc;
  uint8_t  data[8];
  uint16_t ts;
};

struct CanStatus {
  uint32_t psr, ecr, ir, devIr;
  uint8_t  tec, rec, lec;
  bool     busOff, errPassive, errWarn;
};

class Tcan4550 {
 public:
  // SPI + reset + ID check. Returns false if the chip does not answer.
  bool begin();
  // (Re)configure M_CAN. acceptAll=false keeps only OBD response IDs
  // (0x7E8-0x7EF, 0x18DAF1xx). listenOnly = bus monitoring (never transmits).
  bool configure(uint16_t kbps, bool listenOnly, bool acceptAll, bool noRetransmit);
  // Further 11-bit answer ids to let through (car profile). Used from the next configure() on;
  // 29-bit answers (0x18DAF1xx) always pass.
  static constexpr int MAX_EXTRA_IDS = 16;
  void setExtraIds(const uint32_t* ids, int n);
  // All 11-bit ids 0x700-0x7FF instead of the extra ids (reading all control units,
  // services/obd/unit_scan.h). Used from the next configure() on.
  void setDiagRange(bool on) { _diagRange = on; }
  bool send(const CanFrame& f);
  // Single-shot mode (noRetransmit): did the last frame of send() reach the bus? false = it lost
  // arbitration, nobody acknowledged it, or it is still waiting.
  bool lastSent();
  bool receive(CanFrame& f);          // non blocking
  // Block the calling task until RX FIFO0 holds a frame or timeoutMs passes (true = frame
  // waiting). Event driven: nINT (PIN_CAN_INT) falls on "new frame" -> ISR -> FreeRTOS task
  // notification, so the OBD task sleeps instead of reading the FIFO over SPI every tick.
  // Falls back to a 1-tick sleep while nINT is held low by another flag, and to polling for
  // good if the interrupt never arrives (pin not wired / chip variant) - never slower than
  // the old polling. Only one task (the OBD task) may wait.
  bool waitRx(uint32_t timeoutMs);
  // console: interrupts seen, waits woken by them, waits that fell back to polling
  struct RxWaitStats { uint32_t irqs, woken, polled, timeouts; bool irqOk; };
  static RxWaitStats rxWaitStats();
  CanStatus status();
  void recoverBusOff();
  bool alive();                       // SPI still talks to the chip
  // Light check after begin() failed (tracker unplugged): are the ID registers readable?
  // No reset pulse, ~10 us of SPI - cheap enough to poll every few seconds on battery.
  bool answers();
  // PCB v0.3: the WAKE pin is not wired. RST wakes the chip from sleep (measured: 100 us
  // pulse, SPI after 2 ms, also after 5 min asleep), but the chip must still NEVER sleep:
  // keepAwake() (at begin() and every 30 s from the OBD task) keeps the sleep-wake-error
  // timer and the chip watchdog off and clears the power-on / wake flags.
  // Returns 0 ok, 1 chip had reset to defaults (settings re-applied), -1 not answering.
  int keepAwake();
  // fault flags found by the last keepAwake() (0 = none) and their names ("UVSUP TSD")
  uint32_t lastFaults() const { return _faults; }
  const char* lastFaultNames() const { return _faultNames; }
  uint32_t faultFlags(char* names, size_t len);  // reads DEV_IR now (does not clear)
  static void faultNames(uint32_t flags, char* names, size_t len);  // "UVSUP TSD"
  static constexpr uint32_t FAULT_UVSUP = 1u << 22;  // VSUP (vehicle supply) undervoltage
  // console `can sleeptest`: sleep on purpose, wake by RST; which pulse, how long
  bool sleepNow();                                     // true = asleep (SPI silent)
  bool wakeTest(uint32_t& pulseUs, uint32_t& wakeMs);  // RST wake; which pulse, how long
  void hardReset();
  uint16_t bitrate() const { return _kbps; }

  uint32_t rd(uint16_t addr);
  void     wr(uint16_t addr, uint32_t v);

 private:
  uint32_t _faults = 0;
  char _faultNames[40] = "";
  void rdN(uint16_t addr, uint32_t* out, uint8_t n);
  void wrN(uint16_t addr, const uint32_t* in, uint8_t n);
  bool setMode(uint32_t modeBits);
  bool enterInit();
  uint16_t _kbps = 0;
  uint16_t _extra[MAX_EXTRA_IDS] = {0};
  uint8_t _nExtra = 0;
  uint8_t _lastPut = 0;
  bool _diagRange = false;
  bool rxPending();
};
