#!/usr/bin/env bash
# Host test of the full vehicle diagnosis (src/services/obd/diag_engine.cpp, web portal
# docs/DIAGNOSTICS.md §1): decoders, the whole bus sequence against a simulated 2-ECU
# vehicle (recorded / synthetic CAN responses), errors, time budget, size cap + truncation,
# the one-at-a-time / 1-per-minute gate.
#
#   test/diag_host/run.sh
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
  "$ROOT/src/services/obd/diag_engine.cpp" "$ROOT/src/services/obd/pid_table.cpp" "$HERE/test_diag.cpp" \
  -o "$BUILD/test_diag"
"$BUILD/test_diag"

# fault codes of all control units (src/services/obd/unit_scan.cpp, DIAGNOSTICS.md §1b)
"$CXX" -std=c++17 -O1 -g -Wall -Wextra -Wno-unused-parameter -fsanitize=address,undefined \
  -I"$ROOT/src" -I"$ARDUINOJSON_DIR" \
  "$ROOT/src/services/obd/unit_scan.cpp" "$ROOT/src/services/obd/diag_engine.cpp" \
  "$ROOT/src/services/obd/pid_table.cpp" "$HERE/test_units.cpp" -o "$BUILD/test_units"
"$BUILD/test_units"
