#pragma once
// SMS PDU decoder and call bookkeeping - the pure part of the SIM inbox (services/phone).
//
// Place in the flow (docs/MQTT_PROTOCOL.md "`sms` and `call`"): the cellular task reads
// each SMS the modem stored on the SIM as a PDU (AT+CMGF=0, AT+CMGR), decodes it here and
// publishes it sealed as e2e/sms; the browser shows it. PDU mode (not text mode) because
// only the PDU carries the concatenation header of long SMS and an unambiguous alphabet:
// GSM 7-bit (default alphabet + extension table), UCS-2 (Bangla and every non-Latin
// script, surrogate pairs joined) and 8-bit data. Text is produced as UTF-8.
//
// No Arduino, no heap: compiled into the host test (test/sms_host, ASan/UBSan). Inputs
// come from the modem and are untrusted - every length is bounds-checked and a malformed
// PDU yields Result::Bad (the caller then forwards the raw PDU instead of losing it).
#include <stddef.h>
#include <stdint.h>
#include <string>

namespace sms {

enum class Result : uint8_t {
  Ok,          // SMS-DELIVER decoded
  NotDeliver,  // valid PDU of another type (status report, stored outgoing message)
  Bad,         // malformed / unsupported (compressed text) - err() says why
};

struct Message {
  char from[48] = "";     // "+8801...", "1234", or the alphanumeric sender as UTF-8
  uint32_t sent = 0;      // service-centre time stamp, Unix UTC (0 = invalid)
  bool bin = false;       // 8-bit data: text holds the payload as hex
  bool hasPart = false;   // concatenated SMS
  uint16_t ref = 0;       // concatenation reference (same for all parts)
  uint8_t parts = 0, seq = 0;  // part `seq` (1-based) of `parts`
  char text[600] = "";    // UTF-8 (160 GSM chars x 3 bytes worst case fits)
  const char* err = "";   // reason for Result::Bad (string literal)
};

// Decode one PDU as AT+CMGR prints it in PDU mode (hex, starting with the SMSC length).
Result decode(const char* hex, Message& out);

// Payload of the sealed e2e/sms envelope (JSON, docs/MQTT_PROTOCOL.md). ts = device time
// (0 = unknown). For Result::Bad pass the raw hex as rawPdu: {"ts","pdu","err"}.
void toJson(const Message& m, uint32_t ts, std::string& out);
void badJson(const char* rawPdu, const char* err, uint32_t ts, std::string& out);

// Caller id from "+CLIP: "<number>",<type>,..." into out ("" if withheld). False if the
// line is not a +CLIP line.
bool parseClip(const char* line, char* out, size_t cap);

// Message indices from the answer to AT+CMGD=? - "+CMGD: (0,1,4-6),(0-4)". Writes up to
// cap indices, returns how many (0 for an empty list or a malformed line).
size_t parseIndexList(const char* line, uint16_t* idx, size_t cap);

// One incoming call = one RING burst. The modem repeats RING (and +CLIP) every few
// seconds until the call ends; after our AT+CHUP a late RING of the same call can still
// arrive. A RING within MERGE_MS of the previous one belongs to the same call.
class CallTracker {
 public:
  static constexpr uint32_t MERGE_MS = 15000;
  static constexpr uint32_t CLIP_WAIT_MS = 600;  // +CLIP follows RING within ~100 ms

  void onRing(uint32_t now);
  void onClip(const char* number, uint32_t now);
  // True when the call should be hung up now: a RING / +CLIP is pending and either the
  // caller id is known or CLIP_WAIT_MS passed (withheld number / CLIP not reported).
  bool hangupDue(uint32_t now) const;
  // After the hang-up attempt: true if this was a new call (to be recorded), false if it
  // merged with the previous one. number receives the caller id ("" = unknown).
  bool finish(uint32_t now, char* number, size_t cap);
  bool pending() const { return _pending; }

 private:
  bool _pending = false;
  bool _haveLast = false;
  uint32_t _ringAt = 0, _lastEnd = 0;
  char _number[40] = "";
  bool _haveNumber = false;
};

// ---- outgoing SMS (SMS-SUBMIT), for replies and SMS alerts (services/phone)
// One part of an encoded SMS: hex PDU for AT+CMGS in PDU mode ("00" = SIM's SMSC, then the
// TPDU) and the TPDU length in octets (the AT+CMGS=<length> argument).
struct Submit {
  std::string hex;
  unsigned tpduLen = 0;
};
// Encode `text` (UTF-8) to `number` ("+8801..." international, else national digits).
// GSM 7-bit when every character is in the default alphabet / extension table, else
// UCS-2 (Bangla, emoji). Longer texts are split into concatenated parts (8-bit reference
// `ref`), never more than maxParts. Returns the part count, 0 on error (*err says why:
// bad number, empty text, text too long).
size_t encodeSubmit(const char* number, const char* text, uint8_t ref, Submit* out, size_t maxParts,
                    const char** err = nullptr);

// UCS-2 hex (AT+CSCS="UCS2" strings: USSD) <-> UTF-8. CR is dropped (menus use CR LF).
bool ucs2HexToUtf8(const char* hex, char* out, size_t cap);
bool utf8ToUcs2Hex(const char* text, std::string& out);

}  // namespace sms
