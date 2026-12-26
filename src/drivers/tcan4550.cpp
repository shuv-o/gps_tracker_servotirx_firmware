#include "drivers/tcan4550.h"
#include <SPI.h>
#include "board_pins.h"
#include "core/counters.h"
#include "core/log.h"

static const char* TAG = "CAN";
static SPIClass s_spi(FSPI);
static bool s_spiReady = false;     // s_spi.begin() done (answers() needs the bus)
static uint32_t s_quietWarnMs = 0;  // "not answering" warning: once, then every 5 min
static const SPISettings SPI_CFG(8000000, MSBFIRST, SPI_MODE0);

// ---- TCAN4550 device registers
enum : uint16_t {
  REG_ID0 = 0x0000, REG_ID1 = 0x0004, REG_REV = 0x0008, REG_SPI_STATUS = 0x000C,
  REG_MODE = 0x0800, REG_DEV_IR = 0x0820, REG_DEV_IE = 0x0830,
};
static constexpr uint16_t MRAM = 0x8000, MRAM_SIZE = 0x0800;
// ---- M_CAN registers (base 0x1000)
enum : uint16_t {
  M_TEST = 0x1010, M_CCCR = 0x1018, M_NBTP = 0x101C, M_TSCC = 0x1020, M_ECR = 0x1040, M_PSR = 0x1044,
  M_IR = 0x1050, M_IE = 0x1054, M_ILE = 0x105C, M_GFC = 0x1080, M_SIDFC = 0x1084, M_XIDFC = 0x1088,
  M_XIDAM = 0x1090, M_RXF0C = 0x10A0, M_RXF0S = 0x10A4, M_RXF0A = 0x10A8, M_RXBC = 0x10AC,
  M_RXF1C = 0x10B0, M_RXESC = 0x10BC, M_TXBC = 0x10C0, M_TXFQS = 0x10C4, M_TXESC = 0x10C8,
  M_TXBAR = 0x10D0, M_TXBTO = 0x10D8, M_TXEFC = 0x10F0,
};
enum : uint32_t { CCCR_INIT = 1u << 0, CCCR_CCE = 1u << 1, CCCR_MON = 1u << 5, CCCR_DAR = 1u << 6 };
// MODE register 0x0800 (TCAN4550 datasheet / TI TCAN4x5x driver DEV_MODES_AND_PINS):
//   bit 1 SWE_DIS (1 = sleep-wake-error timer off), bit 2 DEVICE_RESET, bit 3 WD_EN,
//   bits 7:6 MODE_SEL (01 standby, 10 normal). Default 0xC8000468: watchdog ON, SWE active.
// Until 1.1.7 these were defined as WD_EN = 0x04 / DEV_RESET = 0x02, so every setMode()
// cleared SWE_DIS: after power-up or a wake the chip must reach normal mode within
// t_INACTIVE (4 min), otherwise it goes to SLEEP - SPI then reads 0x00000000/0xFFFFFFFF.
// The tracker keeps it in standby while the ignition is off, so it fell asleep 4 min
// later ("M_CAN did not enter INIT", seen on hardware 2026-12-07).
enum : uint32_t { MODE_SEL_MASK = 0xC0, MODE_STANDBY = 0x40, MODE_NORMAL = 0x80, MODE_SWE_DIS = 0x02,
                  MODE_DEV_RESET = 0x04, MODE_WD_EN = 0x08 };
// MRAM layout (offsets inside MRAM)
static constexpr uint16_t SID_OFS = 0x000, XID_OFS = 0x010, RXF0_OFS = 0x020, RXF0_N = 32, TXB_OFS = 0x300, TXB_N = 8;
// The standard filter list moves here (free space between RX FIFO0 and TX) when it has extra ids.
static constexpr uint16_t SID_LONG_OFS = 0x220;
static_assert(SID_LONG_OFS >= RXF0_OFS + RXF0_N * 16 &&
                  SID_LONG_OFS + 4 * (1 + Tcan4550::MAX_EXTRA_IDS) <= TXB_OFS,
              "filter list overlaps a FIFO");

// ---------------------------------------------------------------- SPI
void Tcan4550::rdN(uint16_t addr, uint32_t* out, uint8_t n) {
  s_spi.beginTransaction(SPI_CFG);
  digitalWrite(PIN_CAN_CS, LOW);
  s_spi.transfer32((0x41u << 24) | ((uint32_t)addr << 8) | n);
  for (uint8_t i = 0; i < n; i++) out[i] = s_spi.transfer32(0);
  digitalWrite(PIN_CAN_CS, HIGH);
  s_spi.endTransaction();
}

void Tcan4550::wrN(uint16_t addr, const uint32_t* in, uint8_t n) {
  s_spi.beginTransaction(SPI_CFG);
  digitalWrite(PIN_CAN_CS, LOW);
  s_spi.transfer32((0x61u << 24) | ((uint32_t)addr << 8) | n);
  for (uint8_t i = 0; i < n; i++) s_spi.transfer32(in[i]);
  digitalWrite(PIN_CAN_CS, HIGH);
  s_spi.endTransaction();
}

uint32_t Tcan4550::rd(uint16_t addr) { uint32_t v; rdN(addr, &v, 1); return v; }
void Tcan4550::wr(uint16_t addr, uint32_t v) { wrN(addr, &v, 1); }

// ---------------------------------------------------------------- setup
bool Tcan4550::alive() { return rd(REG_ID0) == 0x4E414354; }  // "TCAN"

// RST high pulse -> the chip restarts in standby with register defaults. PCB v0.3 has no
// wired WAKE pin, so RST is also the only way to try to wake a sleeping chip: escalate the
// pulse (100 us, 1 ms, 10 ms) until it answers. Which width woke it is logged (hardware
// evaluation 2026-12-07: does RST wake the TCAN4550 from sleep on this board?).
// Measured 2026-12-07 on PCB v0.3: out of sleep a 100 us pulse did not wake it; a longer
// pulse did, but SPI answered only > 30 ms later (internal LDO + 40 MHz crystal start).
// So: escalate the pulse, then poll up to WAKE_WAIT_MS for the ID register.
static uint32_t s_lastPulseUs = 0, s_lastWakeMs = 0;  // diagnosis (can sleeptest)
void Tcan4550::hardReset() {
  static const uint32_t PULSE_US[] = {100, 1000, 10000};
  static const uint32_t WAKE_WAIT_MS = 500;
  s_lastPulseUs = s_lastWakeMs = 0;
  for (uint32_t us : PULSE_US) {
    digitalWrite(PIN_CAN_RST, HIGH);
    if (us >= 1000) delay(us / 1000);
    else delayMicroseconds(us);
    digitalWrite(PIN_CAN_RST, LOW);
    const uint32_t t0 = millis();
    const uint32_t wait = us == PULSE_US[2] ? WAKE_WAIT_MS : 20;  // last try: wait long
    do {
      delay(2);
      if (alive()) {
        s_lastPulseUs = us;
        s_lastWakeMs = millis() - t0;
        if (us > 100) LOGW(TAG, "TCAN4550 answered %lu ms after a %lu us RST pulse", (unsigned long)s_lastWakeMs, (unsigned long)us);
        return;
      }
    } while (millis() - t0 < wait);
  }
}

// Diagnosis for the board (console `can sleeptest`): put the chip to SLEEP on purpose,
// check it stops answering, wake it with RST, measure. Returns false if it stayed asleep
// (then only CAN traffic or a power cycle wakes it). The caller re-detects afterwards.
bool Tcan4550::sleepNow() {
  uint32_t v = rd(REG_MODE);
  if (v == 0 || v == 0xFFFFFFFF) return false;
  wr(REG_MODE, (v & ~(MODE_SEL_MASK | MODE_DEV_RESET | MODE_WD_EN)) | MODE_SWE_DIS);  // MODE_SEL 00 = sleep
  delay(50);
  return !alive();
}

bool Tcan4550::wakeTest(uint32_t& pulseUs, uint32_t& wakeMs) {
  hardReset();
  pulseUs = s_lastPulseUs;
  wakeMs = s_lastWakeMs;
  return alive() && keepAwake() >= 0;
}

// ---------------------------------------------------------------- RX interrupt (nINT)
// nINT is active low and level driven: it stays low while any enabled flag is set. The
// ISR only counts and notifies the waiting task; all SPI work stays in task context.
static TaskHandle_t s_rxWaiter = nullptr;
static volatile uint32_t s_irqs = 0;
static uint32_t s_woken = 0, s_polled = 0, s_timeouts = 0, s_missed = 0;
static bool s_isrAttached = false;
static bool s_irqOk = true;  // false once the interrupt proved not to work: poll as before

static void IRAM_ATTR canIntIsr() {
  s_irqs = s_irqs + 1;
  TaskHandle_t t = s_rxWaiter;
  if (!t) return;
  BaseType_t woke = pdFALSE;
  vTaskNotifyGiveFromISR(t, &woke);
  if (woke) portYIELD_FROM_ISR();
}

Tcan4550::RxWaitStats Tcan4550::rxWaitStats() { return {s_irqs, s_woken, s_polled, s_timeouts, s_irqOk}; }

bool Tcan4550::rxPending() { return (rd(M_RXF0S) & 0x7F) != 0; }

bool Tcan4550::waitRx(uint32_t timeoutMs) {
  if (rxPending()) return true;
  if (!timeoutMs) return false;
  wr(M_IR, 1u);                    // W1C RF0N: nINT can rise, so the next frame gives a new edge
  if (rxPending()) return true;    // a frame that came in meanwhile (its edge may be gone)
  if (!s_isrAttached || !s_irqOk || digitalRead(PIN_CAN_INT) == LOW) {
    s_polled++;                    // no usable edge: behave like the old 1-tick polling
    vTaskDelay(1);
    return rxPending();
  }
  s_rxWaiter = xTaskGetCurrentTaskHandle();
  uint32_t irqsBefore = s_irqs;
  TickType_t ticks = pdMS_TO_TICKS(timeoutMs);
  bool notified = ulTaskNotifyTake(pdTRUE, ticks ? ticks : 1) > 0;
  bool got = rxPending();
  if (notified) s_woken++;
  else {
    s_timeouts++;
    // a frame arrived but no interrupt: count it; several in a row with no interrupt ever
    // seen = nINT is not usable on this board -> keep polling (logged once)
    if (got && s_irqs == irqsBefore && ++s_missed >= 8 && s_irqs == 0) {
      s_irqOk = false;
      LOGW(TAG, "nINT never fired - falling back to polling the RX FIFO");
    }
  }
  return got;
}

bool Tcan4550::begin() {
  pinMode(PIN_CAN_CS, OUTPUT);
  digitalWrite(PIN_CAN_CS, HIGH);
  pinMode(PIN_CAN_RST, OUTPUT);
  digitalWrite(PIN_CAN_RST, LOW);
  pinMode(PIN_CAN_INT, INPUT_PULLUP);
  if (!s_isrAttached) {  // begin() is retried while unplugged: attach once
    attachInterrupt(digitalPinToInterrupt(PIN_CAN_INT), canIntIsr, FALLING);
    s_isrAttached = true;
  }
  s_spi.begin(PIN_CAN_SCLK, PIN_CAN_MISO, PIN_CAN_MOSI, -1);
  s_spiReady = true;
  hardReset();
  uint32_t id0 = rd(REG_ID0), id1 = rd(REG_ID1), rev = rd(REG_REV);
  if (id0 != 0x4E414354 || id1 != 0x30353534) {
    // not an error by itself: without vehicle supply (VSUP, OBD pin 16 - tracker unplugged)
    // the chip cannot answer. The OBD task decides (event vehicle_power / watchdog can silent).
    // the OBD task retries every 30 s while unplugged: warn once, then every 5 min
    if (!s_quietWarnMs || millis() - s_quietWarnMs >= 300000UL) {
      s_quietWarnMs = millis();
      if (!s_quietWarnMs) s_quietWarnMs = 1;
      LOGW(TAG, "TCAN4550 not answering (id 0x%08lX 0x%08lX) - no vehicle supply?", (unsigned long)id0,
           (unsigned long)id1);
    }
    return false;
  }
  s_quietWarnMs = 0;  // answering again: the next outage warns at once
  LOGI(TAG, "TCAN4550 rev 0x%08lX", (unsigned long)rev);
  if (keepAwake() < 0) LOGE(TAG, "TCAN4550 sleep timer could not be disabled");
  return true;
}

// DEV_IR (0x0820) fault flags (TI TCAN4x5x DEVICE_INTERRUPTS): why the chip may have gone
// to sleep or reset. Read before clearing so the cause is reported, not lost.
static const struct { uint32_t bit; const char* name; } IR_FAULTS[] = {
    {1u << 23, "SMS"},    // entered sleep because of a fault (UVIO / TSD / WKERR)
    {1u << 22, "UVSUP"},  // VSUP undervoltage (battery / supply too low)
    {1u << 21, "UVIO"},   // VIO undervoltage (3.3 V logic supply)
    {1u << 19, "TSD"},    // thermal shutdown
    {1u << 18, "WDTO"},   // chip watchdog timeout
    {1u << 13, "WKERR"},  // wake error (sleep-wake-error timer expired)
};
void Tcan4550::faultNames(uint32_t flags, char* names, size_t len) {
  if (!names || !len) return;
  names[0] = 0;
  for (const auto& e : IR_FAULTS)
    if (flags & e.bit) {
      if (names[0]) strlcat(names, " ", len);
      strlcat(names, e.name, len);
    }
}

uint32_t Tcan4550::faultFlags(char* names, size_t len) {
  uint32_t ir = rd(REG_DEV_IR);
  if (ir == 0xFFFFFFFF) ir = 0;
  uint32_t f = 0;
  for (const auto& e : IR_FAULTS) f |= ir & e.bit;
  faultNames(f, names, len);
  return f;
}

int Tcan4550::keepAwake() {
  uint32_t v = rd(REG_MODE);
  if (v == 0 || v == 0xFFFFFFFF) return -1;
  _faults = faultFlags(_faultNames, sizeof _faultNames);  // before clearing (obd reports them)
  wr(REG_DEV_IR, rd(REG_DEV_IR));  // W1C: power-on / wake flags (what the SWE timer waits for)
  if ((v & MODE_SWE_DIS) && !(v & MODE_WD_EN)) return 0;
  // defaults are back (power-on reset of the chip, e.g. a supply dip while cranking)
  v &= ~(MODE_WD_EN | MODE_DEV_RESET);
  v |= MODE_SWE_DIS;
  wr(REG_MODE, v);
  uint32_t now = rd(REG_MODE);
  return (now & MODE_SWE_DIS) && !(now & MODE_WD_EN) ? 1 : -1;
}

bool Tcan4550::answers() {
  return s_spiReady && rd(REG_ID0) == 0x4E414354 && rd(REG_ID1) == 0x30353534;
}

bool Tcan4550::setMode(uint32_t modeBits) {
  uint32_t v = rd(REG_MODE);
  if (v == 0 || v == 0xFFFFFFFF) return false;  // not answering (sleep / SPI fault)
  // never write the reset bit; chip watchdog off (the ESP32 supervises); SWE timer off so
  // the chip never sleeps on its own while the vehicle is off (we wake it by RST anyway)
  v &= ~(MODE_SEL_MASK | MODE_WD_EN | MODE_DEV_RESET);
  v |= modeBits | MODE_SWE_DIS;
  wr(REG_MODE, v);
  delay(2);
  return (rd(REG_MODE) & MODE_SEL_MASK) == modeBits;
}

bool Tcan4550::enterInit() {
  wr(M_CCCR, CCCR_INIT);
  uint32_t t0 = millis();
  while (!(rd(M_CCCR) & CCCR_INIT)) {
    if (millis() - t0 > 50) return false;
  }
  wr(M_CCCR, CCCR_INIT | CCCR_CCE);
  return true;
}

static uint32_t nbtpFor(uint16_t kbps) {
  // 40 MHz clock, ~80 % sample point
  switch (kbps) {
    case 1000: return (7u << 25) | (0u << 16) | (30u << 8) | 7u;   // 40 tq
    case 500:  return (15u << 25) | (0u << 16) | (62u << 8) | 15u; // 80 tq (bench-verified 0x1E003E0F)
    case 250:  return (15u << 25) | (1u << 16) | (62u << 8) | 15u;
    case 125:  return (15u << 25) | (3u << 16) | (62u << 8) | 15u;
    default:   return 0;
  }
}

void Tcan4550::setExtraIds(const uint32_t* ids, int n) {
  _nExtra = 0;
  for (int i = 0; i < n && _nExtra < MAX_EXTRA_IDS; i++)
    if (ids[i] <= 0x7FF) _extra[_nExtra++] = (uint16_t)ids[i];
}

bool Tcan4550::configure(uint16_t kbps, bool listenOnly, bool acceptAll, bool noRetransmit) {
  uint32_t nbtp = nbtpFor(kbps);
  if (!nbtp) { LOGE(TAG, "unsupported bitrate %u", kbps); return false; }

  // clear SPI + device interrupt flags (write back what is set = W1C, never 0xFFFFFFFF)
  wr(REG_SPI_STATUS, rd(REG_SPI_STATUS));
  wr(REG_DEV_IR, rd(REG_DEV_IR));

  // asleep (SWE timeout before 1.1.7, a supply dip) or reset: RST wakes it into standby
  if (!alive()) {
    LOGW(TAG, "TCAN4550 not answering - reset");
    hardReset();
    if (!alive()) { LOGE(TAG, "TCAN4550 not answering after reset"); return false; }
  }
  if (!setMode(MODE_STANDBY)) { LOGE(TAG, "standby mode not confirmed"); return false; }
  if (!enterInit()) { LOGE(TAG, "M_CAN did not enter INIT"); return false; }

  // clear message RAM (avoids ECC errors on uninitialised words)
  static const uint32_t zeros[32] = {0};
  for (uint16_t a = 0; a < MRAM_SIZE; a += sizeof zeros) wrN(MRAM + a, zeros, 32);

  uint32_t cccr = CCCR_INIT | CCCR_CCE;
  if (listenOnly) cccr |= CCCR_MON;
  if (noRetransmit) cccr |= CCCR_DAR;
  wr(M_CCCR, cccr);
  wr(M_NBTP, nbtp);
  wr(M_TSCC, 1);  // timestamp counter on

  // acceptance filters: OBD responses only (unless acceptAll)
  //   std classic: 0x7E8 mask 0x7F8  -> 0x7E8..0x7EF into FIFO0
  //   ext classic: 0x18DAF100 mask 0x1FFFFF00 -> 0x18DAF1xx into FIFO0
  wr(MRAM + SID_OFS, (2u << 30) | (1u << 27) | (0x7E8u << 16) | 0x7F8u);
  uint32_t xf[2] = {(1u << 29) | 0x18DAF100u, (2u << 30) | 0x1FFFFF00u};
  wrN(MRAM + XID_OFS, xf, 2);
  //   std classic, one filter per control unit of the car profile -> FIFO0
  uint8_t nMore = _diagRange ? 1 : _nExtra;
  if (nMore) {
    uint32_t list[1 + MAX_EXTRA_IDS];
    list[0] = (2u << 30) | (1u << 27) | (0x7E8u << 16) | 0x7F8u;
    if (_diagRange) list[1] = (2u << 30) | (1u << 27) | (0x700u << 16) | 0x700u;
    else for (uint8_t i = 0; i < _nExtra; i++) list[1 + i] = (2u << 30) | (1u << 27) | ((uint32_t)_extra[i] << 16) | 0x7FFu;
    wrN(MRAM + SID_LONG_OFS, list, 1 + nMore);
  }
  wr(M_SIDFC, ((uint32_t)(1 + nMore) << 16) | (nMore ? SID_LONG_OFS : SID_OFS));
  wr(M_XIDFC, (1u << 16) | XID_OFS);
  wr(M_XIDAM, 0x1FFFFFFF);
  // GFC: non-matching std/ext -> FIFO0 (accept all) or reject; always reject remote frames
  wr(M_GFC, acceptAll ? 0x03u : 0x2Bu);

  wr(M_RXF0C, ((uint32_t)RXF0_N << 16) | RXF0_OFS);  // blocking mode
  wr(M_RXF1C, 0);
  wr(M_RXBC, 0);
  wr(M_RXESC, 0);                                     // 8 byte data fields
  wr(M_TXBC, ((uint32_t)TXB_N << 24) | TXB_OFS);      // TX FIFO, no dedicated buffers
  wr(M_TXESC, 0);
  wr(M_TXEFC, 0);

  wr(M_IE, (1u << 0) | (1u << 25));  // RX FIFO0 new message, bus-off
  wr(M_ILE, 1);
  // device-level flags (power-on, wake, supply faults) must not hold nINT low: they are read
  // by keepAwake()/faultFlags() every 30 s; nINT is for M_CAN (RX, bus-off) only
  wr(REG_DEV_IE, 0);
  wr(M_IR, rd(M_IR));

  if (!setMode(MODE_NORMAL)) {
    LOGE(TAG, "normal mode not confirmed (MODE=0x%08lX)", (unsigned long)rd(REG_MODE));
    return false;
  }
  wr(M_CCCR, cccr & ~(CCCR_INIT | CCCR_CCE));  // start
  delay(2);
  // a sleeping chip reads CCCR as 0 = "started": check it really answers
  if (!alive() || (rd(M_CCCR) & CCCR_INIT)) { LOGE(TAG, "M_CAN did not start"); return false; }
  _kbps = kbps;
  LOGI(TAG, "configured %u kbit/s%s%s", kbps, listenOnly ? " listen-only" : "", acceptAll ? " accept-all" : "");
  return true;
}

// ---------------------------------------------------------------- data
bool Tcan4550::send(const CanFrame& f) {
  uint32_t fqs = rd(M_TXFQS);
  if (fqs & (1u << 21)) { CNT_INC(can_tx_fail); return false; }  // FIFO full
  uint8_t put = (fqs >> 16) & 0x1F;
  uint32_t el[4];
  el[0] = f.ext ? ((1u << 30) | (f.id & 0x1FFFFFFF)) : ((f.id & 0x7FF) << 18);
  el[1] = (uint32_t)(f.dlc & 0x0F) << 16;
  el[2] = f.data[0] | (f.data[1] << 8) | (f.data[2] << 16) | ((uint32_t)f.data[3] << 24);
  el[3] = f.data[4] | (f.data[5] << 8) | (f.data[6] << 16) | ((uint32_t)f.data[7] << 24);
  wrN(MRAM + TXB_OFS + put * 16, el, 4);
  wr(M_TXBAR, 1u << put);
  _lastPut = put;
  CNT_INC(can_tx);
  return true;
}

bool Tcan4550::lastSent() { return rd(M_TXBTO) & (1u << _lastPut); }

bool Tcan4550::receive(CanFrame& f) {
  uint32_t s = rd(M_RXF0S);
  if ((s & 0x7F) == 0) return false;
  uint8_t gi = (s >> 8) & 0x3F;
  uint32_t el[4];
  rdN(MRAM + RXF0_OFS + gi * 16, el, 4);
  wr(M_RXF0A, gi);
  f.ext = el[0] & (1u << 30);
  f.id = f.ext ? (el[0] & 0x1FFFFFFF) : ((el[0] >> 18) & 0x7FF);
  f.dlc = (el[1] >> 16) & 0x0F;
  if (f.dlc > 8) f.dlc = 8;
  f.ts = el[1] & 0xFFFF;
  for (int i = 0; i < 4; i++) { f.data[i] = (el[2] >> (8 * i)) & 0xFF; f.data[4 + i] = (el[3] >> (8 * i)) & 0xFF; }
  CNT_INC(can_rx);
  return true;
}

CanStatus Tcan4550::status() {
  CanStatus st{};
  st.psr = rd(M_PSR);
  st.ecr = rd(M_ECR);
  st.ir = rd(M_IR);
  st.devIr = rd(REG_DEV_IR);
  st.tec = st.ecr & 0xFF;
  st.rec = (st.ecr >> 8) & 0x7F;
  st.lec = st.psr & 0x07;
  st.errPassive = st.psr & (1u << 5);
  st.errWarn = st.psr & (1u << 6);
  st.busOff = st.psr & (1u << 7);
  return st;
}

void Tcan4550::recoverBusOff() {
  CNT_INC(can_bus_off);
  LOGW(TAG, "bus-off recovery");
  wr(M_IR, rd(M_IR));
  wr(M_CCCR, rd(M_CCCR) & ~(CCCR_INIT | CCCR_CCE));
}
