#!/usr/bin/env bash
# Host test of car profiles (src/services/obd/car_engine.cpp, web portal docs/CAR_PROFILES.md):
# the shared vectors (signature, 57 refused profiles, decoding), binding to a car, testing and
# asking, commands, storage failures - and of the ISO-TP exchange (isotp.cpp) on a simulated
# CAN bus: standard OBD requests as before, plus other ids and extended addressing.
#
#   test/car_host/run.sh [vectors.json]
#
# Needs what test/e2ee_host needs (its mbedTLS objects are reused, built when missing).
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
PORTAL="$ROOT/../servotrix_gps_tracker_webportal"
VECTORS="${1:-$PORTAL/docs/car-profile-vectors.json}"
E2EE="$ROOT/test/e2ee_host"
ARDUINOJSON_DIR="${ARDUINOJSON_DIR:-$ROOT/.pio/libdeps/fleet_tracker/ArduinoJson/src}"
MBEDTLS_DIR="${MBEDTLS_DIR:-$HOME/.platformio/packages/framework-espidf/components/mbedtls/mbedtls}"
BUILD="$HERE/build"
CXX="${CXX:-c++}"
mkdir -p "$BUILD"
ls "$E2EE"/build/mbedtls/*.o >/dev/null 2>&1 || bash "$E2EE/run.sh" >/dev/null
"$CXX" -std=c++17 -O1 -g -Wall -Wextra -Wno-unused-parameter -Wno-missing-field-initializers -fsanitize=address,undefined \
  -I"$HERE/stubs" -I"$MBEDTLS_DIR/include" -I"$MBEDTLS_DIR/library" -I"$E2EE" \
  -DMBEDTLS_CONFIG_FILE='"mbedtls_host_config.h"' -I"$ROOT/src" -I"$ARDUINOJSON_DIR" \
  "$ROOT/src/services/e2ee/e2ee_crypto.cpp" "$ROOT/src/services/fw_sig.cpp" \
  "$ROOT/src/services/obd/car_engine.cpp" "$ROOT/src/services/obd/isotp.cpp" "$HERE/test_car.cpp" \
  "$E2EE"/build/mbedtls/*.o -o "$BUILD/test_car"
"$BUILD/test_car" "$VECTORS"

# tools/fw_sign.py must sign the same bytes
PY="${PYTHON:-$PORTAL/.venv/bin/python}"
if [ -x "$PY" ]; then
  "$PY" - "$VECTORS" "$ROOT/tools" <<'PYEOF'
import json, sys
sys.path.insert(0, sys.argv[2])
import fw_sign
v = json.load(open(sys.argv[1]))
text = fw_sign.car_text(json.loads(v["profile"]))
assert text.decode() == v["profile"] and fw_sign.car_signed_bytes(text).hex() == v["msg_hex"]
try:
    fw_sign.car_text({"req": [{"q": "2EBC03"}]})
except ValueError:
    print("fw_sign.py car: signed bytes match the vector, a write is refused")
else:
    sys.exit("fw_sign.py would sign a write request")
PYEOF
fi
