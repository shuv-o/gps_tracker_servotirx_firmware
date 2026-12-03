#!/usr/bin/env bash
# Host test of the tracker-side network geolocation core (src/services/netloc_core.cpp,
# docs/MQTT_PROTOCOL.md `loc` src "net"): request body (no IP fallback, cell + Wi-Fi),
# response parsing (success, not found, garbage, out-of-range), "same place" test and
# the query schedule (one request per place, backoff on failures).
#
#   test/netloc_host/run.sh
#
# Needs a host C++17 compiler and ArduinoJson (header only) from
# .pio/libdeps/fleet_tracker/ArduinoJson, present after one `pio run -e fleet_tracker`.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
ARDUINOJSON_DIR="${ARDUINOJSON_DIR:-$ROOT/.pio/libdeps/fleet_tracker/ArduinoJson/src}"
BUILD="$HERE/build"
CXX="${CXX:-c++}"
[ -f "$ARDUINOJSON_DIR/ArduinoJson.h" ] || { echo "ArduinoJson not found at $ARDUINOJSON_DIR (run 'pio run -e fleet_tracker' once)"; exit 2; }
mkdir -p "$BUILD"
"$CXX" -std=c++17 -O1 -g -Wall -Wextra -Wno-unused-parameter -fsanitize=address,undefined \
  -I"$ROOT/src" -I"$ARDUINOJSON_DIR" \
  "$ROOT/src/services/netloc_core.cpp" "$ROOT/src/services/wifiloc_core.cpp" "$HERE/test_netloc.cpp" \
  -o "$BUILD/test_netloc"
"$BUILD/test_netloc"
