#!/usr/bin/env bash
# Host test of the on-device alert engine (src/services/alerts/alert_engine.cpp):
# config validation, geometry, debounce, persistence, every rule, rate limits.
#
#   test/alerts_host/run.sh
#
# Needs a host C++17 compiler and ArduinoJson (header only) from
# .pio/libdeps/fleet_tracker/ArduinoJson, present after one `pio run -e fleet_tracker`.
# Override with ARDUINOJSON_DIR. Nothing is downloaded.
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
  "$ROOT/src/services/alerts/alert_engine.cpp" "$HERE/test_alerts.cpp" -o "$BUILD/test_alerts"
"$BUILD/test_alerts"
