#pragma once
// Car profiles - device glue of car_engine.h (web portal docs/CAR_PROFILES.md).
//
//   "car set|get|test|clear"  E2EE commands only (cmd_class.h: member, e2eOnly), routed here by
//                             e2ee.cpp on the cellular task with the decrypted args
//   storage                   LittleFS /car.bin (written as /car.new, then renamed). Not NVS: its
//                             20 KB hold keys and alert rules and must not fill up
//   asking                    obd.cpp runCar(), OBD task, only while the car is on
//   results                   obd.car in sealed e2e/obd, obd.car in sealed e2e/info
//
// Nothing about the profile is ever logged or published in plaintext.
#include <Arduino.h>
#include <ArduinoJson.h>

#include <string>

#include "services/obd/car_engine.h"

namespace car {
void begin();  // after offline::begin (mounts LittleFS), before the OBD task
bool command(const std::string& line, const std::string& args, std::string& out);
void console(int argc, char** argv, Print& out);  // counts only
void eraseAll();                                   // release / factory reset

// OBD task (see Engine)
bool active();
uint32_t generation();
int answerIds(uint32_t* ids, int max);
void drive();
void setVin(const char* vin);  // "" = not reported
bool mustListen();
int requestIds(uint32_t* ids, int max);
void listened(uint32_t gen, const uint32_t* used, int n);
void suspend();
bool next(bool standing, Request& r, uint32_t& token);
bool result(uint32_t token, const uint8_t* resp, int len, bool refused);

void obdJson(JsonObject o);
void infoJson(JsonObject o);
}  // namespace car
