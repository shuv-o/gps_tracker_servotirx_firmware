#!/usr/bin/env bash
# Host test of the firmware E2EE crypto/protocol layer against the shared vectors
# (test_e2ee) and of the stateful tracker engine at handler level (test_engine).
#
#   test/e2ee_host/run.sh [path/to/e2ee-test-vectors.json]
#
# Default vectors: ../servotrix_gps_tracker_webportal/docs/e2ee-test-vectors.json
# (sibling checkout of the web portal repo).
#
# Needs only what is already on a machine that builds the firmware - nothing is
# downloaded:
#   * a host C/C++ compiler (clang or gcc, C++17)
#   * mbedTLS sources from the local ESP-IDF package that PlatformIO installed:
#       ~/.platformio/packages/framework-espidf/components/mbedtls/mbedtls
#     (that copy is mbedTLS 3.6; the firmware links mbedTLS 2.28 from the Arduino
#     core. e2ee_crypto.cpp only uses APIs that are identical in both, and the
#     modules enabled here - mbedtls_host_config.h - match the device config.)
#     Override with MBEDTLS_DIR=/path/to/mbedtls.
#   * ArduinoJson (header only) from .pio/libdeps/fleet_tracker/ArduinoJson,
#     present after one `pio run -e fleet_tracker`. Override with ARDUINOJSON_DIR.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
MBEDTLS_DIR="${MBEDTLS_DIR:-$HOME/.platformio/packages/framework-espidf/components/mbedtls/mbedtls}"
ARDUINOJSON_DIR="${ARDUINOJSON_DIR:-$ROOT/.pio/libdeps/fleet_tracker/ArduinoJson/src}"
VECTORS="${1:-$ROOT/../servotrix_gps_tracker_webportal/docs/e2ee-test-vectors.json}"
BUILD="$HERE/build"
CC="${CC:-cc}"
CXX="${CXX:-c++}"

[ -d "$MBEDTLS_DIR/library" ] || {
  echo "mbedTLS sources not found at $MBEDTLS_DIR"
  echo "get them once (no ESP-IDF needed): git clone --depth 1 --branch v3.6.2 https://github.com/Mbed-TLS/mbedtls.git <dir>"
  echo "then run with MBEDTLS_DIR=<dir>"
  exit 2
}
[ -f "$ARDUINOJSON_DIR/ArduinoJson.h" ] || { echo "ArduinoJson not found at $ARDUINOJSON_DIR (run 'pio run -e fleet_tracker' once)"; exit 2; }
mkdir -p "$BUILD/mbedtls"

MBED_FLAGS=(-O1 -I"$MBEDTLS_DIR/include" -I"$MBEDTLS_DIR/library" -I"$HERE" -DMBEDTLS_CONFIG_FILE='"mbedtls_host_config.h"')

# mbedTLS library (only the modules enabled in the config produce code); cached
objs=()
for src in "$MBEDTLS_DIR"/library/*.c; do
  obj="$BUILD/mbedtls/$(basename "${src%.c}").o"
  if [ ! -f "$obj" ] || [ "$src" -nt "$obj" ] || [ "$HERE/mbedtls_host_config.h" -nt "$obj" ]; then
    "$CC" "${MBED_FLAGS[@]}" -w -c "$src" -o "$obj"
  fi
  objs+=("$obj")
done

"$CXX" -std=c++17 -O1 -g -Wall -Wextra -Wno-unused-parameter \
  "${MBED_FLAGS[@]}" -I"$ROOT/src" -I"$ARDUINOJSON_DIR" \
  "$ROOT/src/services/e2ee/e2ee_crypto.cpp" "$ROOT/src/services/e2ee/e2ee_proto.cpp" "$HERE/test_e2ee.cpp" \
  "${objs[@]}" -o "$BUILD/test_e2ee"

# handler-level test of the stateful engine (pairing, keyupdate, DEKs, commands, ...)
"$CXX" -std=c++17 -O1 -g -Wall -Wextra -Wno-unused-parameter \
  "${MBED_FLAGS[@]}" -I"$ROOT/src" -I"$ARDUINOJSON_DIR" \
  "$ROOT/src/services/e2ee/e2ee_crypto.cpp" "$ROOT/src/services/e2ee/e2ee_proto.cpp" \
  "$ROOT/src/services/e2ee/e2ee_engine.cpp" "$ROOT/src/core/privacy.cpp" "$HERE/test_engine.cpp" \
  "${objs[@]}" -o "$BUILD/test_engine"

echo "vectors: $VECTORS"
"$BUILD/test_e2ee" "$VECTORS"
"$BUILD/test_engine" "$VECTORS"
