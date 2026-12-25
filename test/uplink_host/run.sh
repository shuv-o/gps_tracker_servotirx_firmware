#!/usr/bin/env bash
# Host test of the known-Wi-Fi rules (src/services/uplink/uplink_logic.cpp), ASan/UBSan.
# Needs ArduinoJson from .pio/libdeps/fleet_tracker (present after one build).
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
AJ="${ARDUINOJSON_DIR:-$ROOT/.pio/libdeps/fleet_tracker/ArduinoJson/src}"
[ -f "$AJ/ArduinoJson.h" ] || { echo "ArduinoJson not found at $AJ (run 'pio run -e fleet_tracker' once)"; exit 2; }
mkdir -p "$HERE/build"
"${CXX:-c++}" -std=c++17 -O1 -g -Wall -Wextra -fsanitize=address,undefined -fno-sanitize-recover=all \
  -I"$ROOT/src" -I"$AJ" "$ROOT/src/services/uplink/uplink_logic.cpp" "$HERE/test_uplink.cpp" \
  -o "$HERE/build/test_uplink"
"$HERE/build/test_uplink"
