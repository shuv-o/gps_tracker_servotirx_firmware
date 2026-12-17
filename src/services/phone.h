#pragma once
// SIM inbox: incoming SMS and calls -> sealed e2e/sms and e2e/call (since 1.1.28).
//
// Normative: docs/MQTT_PROTOCOL.md "`sms` and `call`". Runs entirely in the cellular task
// (it owns the modem UART): onUrc() only records what the modem announced (+CMTI, RING,
// +CLIP) - it is called from inside AT parsing, where no AT command may be sent - and
// step() does the AT work afterwards:
//   * calls: hung up at once (AT+CHUP); one e2e/call per call (repeated RINGs merged,
//     sms_pdu.h CallTracker); while unpaired rejected but not recorded;
//   * SMS: read from the SIM in PDU mode, decoded (sms_pdu.cpp), sealed as e2e/sms per part,
//     deleted from the SIM only after the envelope is queued. While unpaired the SIM keeps
//     them (nothing can be sealed and there is no plaintext fallback).
// Numbers and text are personal data: never logged (privacy::personalAtLine redacts the AT
// trace), console output shows counters only.
#include <Arduino.h>

class AtChannel;

namespace phone {

// Modem (re)initialised: SMS / caller-id settings must be applied again.
void modemReset();
// URC from the modem (cellular onUrc). True if consumed.
bool onUrc(const char* line);
// Cellular task, every loop while the SIM is ready (phase >= Register).
void step(AtChannel& at);
// Console `phone`: counters and SIM storage use (no numbers, no text).
void print(Print& out);

}  // namespace phone
