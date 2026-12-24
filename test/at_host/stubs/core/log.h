#pragma once
// Every trace line is kept: the test checks that USSD text never reaches the log.
void testLog(const char* fmt, ...);
#define LOGV(t, ...) testLog(__VA_ARGS__)
#define LOGD(t, ...) testLog(__VA_ARGS__)
#define LOGW(t, ...) testLog(__VA_ARGS__)
