#pragma once
// "Last moments" before a reset - pure logic, no Arduino (host test: test/watch_host).
//
// Why: OBD-V0.3 boards restart now and then with no firmware trace (task_watchdog with
// no backtrace, power_on bursts). The board has no ADC on its supply rails, so the next
// best clue is what the tracker was doing and the supply readings it had just before:
// modem VBAT (AT+CBC, the backup-battery rail), 12 V vehicle supply (CAN chip VSUP),
// parked/active, CPU clock, modem phase/sleep, Wi-Fi radio use, internal heap.
//
// How: sup::tick() fills a Moments record once a second into RTC memory that is NOT
// initialised at boot (RTC_NOINIT). Two slots are written alternately, each with its own
// sequence number and CRC, so a reset in the middle of a write leaves the other slot good.
// The next boot picks the newest valid slot, reports it once in the boot event ("pre"),
// then invalidates both slots.
//
// A *power_on* reset whose record is still valid means RTC RAM kept its contents: the
// supply never went fully off - a short dip or a pulse on the EN (reset) pin, not an
// unplugged tracker. The boot event says so with "rtc_kept":true. Random RAM after a real
// power loss passes magic + CRC with negligible probability.
//
// Ops data only: no location, nothing E2EE (boot is a plaintext ops event).
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

namespace moments {

constexpr uint32_t MAGIC = 0x4C415354;  // "LAST"
constexpr uint16_t NO_AGE = 0xFFFF;     // no Wi-Fi scan yet / unknown

enum Pwr : uint8_t { PWR_ACTIVE = 0, PWR_PARKED = 1, PWR_BATTERY = 2 };
enum Vsup : uint8_t { VSUP_UNKNOWN = 0, VSUP_PRESENT = 1, VSUP_ABSENT = 2 };
enum Wifi : uint8_t { WIFI_OFF = 0, WIFI_SCAN = 1, WIFI_AP = 2, WIFI_NET = 3 };

struct Moments {
  uint32_t boot;        // boot number this record belongs to
  uint32_t upS;         // uptime of that boot, seconds
  uint16_t vbatCv;      // modem VBAT, centivolts (0 = not read yet)
  uint16_t mhz;         // CPU clock
  uint16_t wifiAgoS;    // seconds since the last completed Wi-Fi scan (NO_AGE = none)
  uint16_t heapKb;      // internal heap free, KB
  uint8_t  pwr;         // Pwr
  uint8_t  vsup;        // Vsup
  uint8_t  wifi;        // Wifi: what the radio was doing
  uint8_t  modemAsleep; // DTR released (modem allowed to sleep)
  char     modem[12];   // network phase name ("online", "register", ...)
};

struct Slot {
  uint32_t magic;
  uint32_t seq;
  Moments  m;
  uint32_t crc;
};

// CRC-32 (IEEE, reflected) - small, table-free; runs once a second on ~40 bytes.
inline uint32_t crc32(const void* data, size_t len) {
  const uint8_t* p = (const uint8_t*)data;
  uint32_t c = 0xFFFFFFFFu;
  for (size_t i = 0; i < len; i++) {
    c ^= p[i];
    for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
  }
  return ~c;
}

inline uint32_t slotCrc(const Slot& s) { return crc32(&s, offsetof(Slot, crc)); }

inline bool valid(const Slot& s) { return s.magic == MAGIC && s.crc == slotCrc(s); }

// Write the next record into the older slot (seq continues from the newer one).
inline void store(Slot slots[2], const Moments& m) {
  bool v0 = valid(slots[0]), v1 = valid(slots[1]);
  uint32_t seq0 = v0 ? slots[0].seq : 0, seq1 = v1 ? slots[1].seq : 0;
  int dst = !v0 ? 0 : !v1 ? 1 : (int32_t)(seq0 - seq1) < 0 ? 0 : 1;
  uint32_t next = (v0 || v1) ? ((int32_t)(seq0 - seq1) >= 0 ? seq0 : seq1) + 1 : 1;
  Slot& s = slots[dst];
  s.magic = 0;  // invalid while being written: a reset now leaves the other slot
  s.seq = next;
  s.m = m;
  s.m.modem[sizeof s.m.modem - 1] = 0;
  s.magic = MAGIC;
  s.crc = slotCrc(s);
}

// Newest valid record, or nullptr.
inline const Moments* newest(const Slot slots[2]) {
  bool v0 = valid(slots[0]), v1 = valid(slots[1]);
  if (v0 && v1) return (int32_t)(slots[0].seq - slots[1].seq) >= 0 ? &slots[0].m : &slots[1].m;
  if (v0) return &slots[0].m;
  if (v1) return &slots[1].m;
  return nullptr;
}

inline void invalidate(Slot slots[2]) {
  slots[0].magic = 0;
  slots[1].magic = 0;
}

inline const char* pwrName(uint8_t p) {
  return p == PWR_PARKED ? "parked" : p == PWR_BATTERY ? "battery" : "active";
}
inline const char* vsupName(uint8_t v) {
  return v == VSUP_PRESENT ? "present" : v == VSUP_ABSENT ? "absent" : "unknown";
}
inline const char* wifiName(uint8_t w) { return w == WIFI_SCAN ? "scan" : w == WIFI_AP ? "app" : w == WIFI_NET ? "net" : "off"; }

// JSON object for the boot event: {"boot":..,"up":..,"vbat":4.75,...}. The modem name is
// copied with only [a-z0-9_ ] so a corrupt record cannot break the JSON. Returns the
// length written, or 0 if it did not fit.
inline int toJson(const Moments& m, char* out, size_t len) {
  char modem[sizeof m.modem];
  size_t j = 0;
  for (size_t i = 0; i < sizeof m.modem - 1 && m.modem[i]; i++) {
    char c = m.modem[i];
    if ((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_' || c == ' ') modem[j++] = c;
  }
  modem[j] = 0;
  char vbat[12] = "null";
  if (m.vbatCv) snprintf(vbat, sizeof vbat, "%u.%02u", (unsigned)(m.vbatCv / 100), (unsigned)(m.vbatCv % 100));
  char ago[8] = "null";
  if (m.wifiAgoS != NO_AGE) snprintf(ago, sizeof ago, "%u", (unsigned)m.wifiAgoS);
  int n = snprintf(out, len,
                   "{\"boot\":%lu,\"up\":%lu,\"vbat\":%s,\"vsup\":\"%s\",\"pwr\":\"%s\",\"mhz\":%u,"
                   "\"modem\":\"%s\",\"msleep\":%s,\"wifi\":\"%s\",\"wifi_ago\":%s,\"heap_kb\":%u}",
                   (unsigned long)m.boot, (unsigned long)m.upS, vbat, vsupName(m.vsup), pwrName(m.pwr),
                   (unsigned)m.mhz, modem, m.modemAsleep ? "true" : "false", wifiName(m.wifi), ago,
                   (unsigned)m.heapKb);
  return (n > 0 && (size_t)n < len) ? n : 0;
}

}  // namespace moments
