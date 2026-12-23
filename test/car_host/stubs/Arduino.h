#pragma once
// Just enough Arduino for isotp.cpp on the host; time is the test's fake clock.
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <algorithm>
using std::min;
uint32_t millis();
