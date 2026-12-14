#!/usr/bin/env bash
# Host test of the USB console output helpers (src/core/usb_out_logic.h), ASan/UBSan.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
mkdir -p "$HERE/build"
"${CXX:-c++}" -std=c++17 -O1 -g -Wall -Wextra -fsanitize=address,undefined \
  -I"$ROOT/src" "$HERE/test_usbout.cpp" -o "$HERE/build/test_usbout"
"$HERE/build/test_usbout"
