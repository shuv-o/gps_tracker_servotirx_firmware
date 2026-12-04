#!/usr/bin/env bash
# Host test of the local link protocol core (src/services/local/local_proto.cpp, web portal
# docs/E2EE_PROTOCOL.md §14) against the shared vectors. Same prerequisites as
# test/e2ee_host/run.sh (mbedTLS sources via MBEDTLS_DIR, ArduinoJson from .pio/libdeps);
# reuses its cached mbedTLS objects. Built with ASan/UBSan.
#
#   test/local_host/run.sh [path/to/e2ee-test-vectors.json]
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
E2EE="$ROOT/test/e2ee_host"
MBEDTLS_DIR="${MBEDTLS_DIR:-$HOME/.platformio/packages/framework-espidf/components/mbedtls/mbedtls}"
ARDUINOJSON_DIR="${ARDUINOJSON_DIR:-$ROOT/.pio/libdeps/fleet_tracker/ArduinoJson/src}"
VECTORS="${1:-$ROOT/../servotrix_gps_tracker_webportal/docs/e2ee-test-vectors.json}"
BUILD="$HERE/build"
CC="${CC:-cc}"
CXX="${CXX:-c++}"
[ -d "$MBEDTLS_DIR/library" ] || { echo "mbedTLS sources not found at $MBEDTLS_DIR (see test/e2ee_host/run.sh)"; exit 2; }
[ -f "$ARDUINOJSON_DIR/ArduinoJson.h" ] || { echo "ArduinoJson not found at $ARDUINOJSON_DIR"; exit 2; }
mkdir -p "$BUILD/mbedtls"
MBED_FLAGS=(-O1 -I"$MBEDTLS_DIR/include" -I"$MBEDTLS_DIR/library" -I"$E2EE" -DMBEDTLS_CONFIG_FILE='"mbedtls_host_config.h"')
objs=()
for src in "$MBEDTLS_DIR"/library/*.c; do
  obj="$BUILD/mbedtls/$(basename "${src%.c}").o"
  if [ ! -f "$obj" ] || [ "$src" -nt "$obj" ] || [ "$E2EE/mbedtls_host_config.h" -nt "$obj" ]; then
    "$CC" "${MBED_FLAGS[@]}" -w -c "$src" -o "$obj"
  fi
  objs+=("$obj")
done
SAN=(-fsanitize=address,undefined -fno-omit-frame-pointer)
"$CXX" -std=c++17 -O1 -g -Wall -Wextra -Wno-unused-parameter "${SAN[@]}" \
  "${MBED_FLAGS[@]}" -I"$ROOT/src" -I"$ARDUINOJSON_DIR" \
  "$ROOT/src/services/e2ee/e2ee_crypto.cpp" "$ROOT/src/services/local/local_proto.cpp" "$HERE/test_local.cpp" \
  "${objs[@]}" -o "$BUILD/test_local"
echo "vectors: $VECTORS"
"$BUILD/test_local" "$VECTORS"
