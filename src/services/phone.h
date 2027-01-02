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
//
// Since 1.2.0 also (docs/MQTT_PROTOCOL.md "SMS control, SMS alerts and USSD"; rules in
// phone_ctl.h):
//   * SMS commands "LOC|STATUS|HELP <PIN>" from authorized numbers are answered by SMS
//     (works with no internet); the inbox copy is masked ("LOC ****");
//   * SMS alerts: alerts::emit -> notifyAlert() -> SMS to the chosen numbers;
//   * USSD (E2EE command "ussd send|reply|cancel", admin): dialled here, the network's
//     answer sealed as e2e/ussd. Dialled as plain text first, in the UCS2
//     form when that is refused (1.5.1);
//   * settings: E2EE command "phone set|get|clear" (args = JSON), NVS namespace "phone".
// command() and notifyAlert() run in other tasks (MQTT RX inside AT parsing, alerts): they
// only queue under a mutex; every AT command is sent from step() in the cellular task.
#include <Arduino.h>

#include <string>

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

// setup(): load the SMS settings (NVS "phone").
void begin();
// E2EE commands "phone set|get|clear" and "ussd send <code>|reply <text>|cancel" (class
// already checked by the caller). Never blocks: USSD is queued, its answer is e2e/ussd.
bool command(const std::string& id, const std::string& line, const std::string& args, std::string& out);
// A code is being dialled or a menu is open (4 min at most): without internet the network task
// must not restart the modem in the middle of it.
bool ussdBusy();
// Alert record raised on the device (alerts.cpp emit): SMS it if the owner chose this kind.
void notifyAlert(const char* alertJson);
// E2EE factory reset: settings belong to the previous owner.
void eraseAll();
// USB console "ussd send|reply|cancel" (hardware test). The answer is sealed as usual; it
// is printed to the log only while unpaired.
void console(int argc, char** argv, Print& out);

}  // namespace phone
