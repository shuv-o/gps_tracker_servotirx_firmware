#!/usr/bin/env bash
# Host test of the status LED language (src/drivers/led_logic.*, docs/STATUS_LED.md):
# priorities, every code has a distinct colour + rhythm and text, blink timing, brightness
# scaling, led_bright 0 = dark, lamp test.
#
#   test/led_host/run.sh
#
# Needs only a host C++17 compiler. Nothing is downloaded.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
BUILD="$HERE/build"
CXX="${CXX:-c++}"
mkdir -p "$BUILD"
"$CXX" -std=c++17 -O1 -g -Wall -Wextra -fsanitize=address,undefined \
  -I"$ROOT/src" "$ROOT/src/drivers/led_logic.cpp" "$HERE/test_led.cpp" -o "$BUILD/test_led"
"$BUILD/test_led"
