#pragma once
#include <Arduino.h>
inline bool due(uint32_t d) { return d == 0 || (int32_t)(millis() - d) >= 0; }
inline uint32_t after(uint32_t ms) { uint32_t t = millis() + ms; return t ? t : 1; }
