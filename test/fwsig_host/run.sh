#!/usr/bin/env bash
# Host test of the signed-OTA verifier (src/services/fw_sig.cpp) against the shared vector
# "firmware" in the web portal's docs/e2ee-test-vectors.json, and a cross-check that
# tools/fw_sign.py builds exactly the same signed bytes.
#
#   test/fwsig_host/run.sh [path/to/e2ee-test-vectors.json]
#
# Uses the mbedTLS objects built by test/e2ee_host/run.sh (same sources, same config);
# runs that build first when they are missing. Nothing is downloaded.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
E2EE="$ROOT/test/e2ee_host"
MBEDTLS_DIR="${MBEDTLS_DIR:-$HOME/.platformio/packages/framework-espidf/components/mbedtls/mbedtls}"
ARDUINOJSON_DIR="${ARDUINOJSON_DIR:-$ROOT/.pio/libdeps/fleet_tracker/ArduinoJson/src}"
VECTORS="${1:-$ROOT/../servotrix_gps_tracker_webportal/docs/e2ee-test-vectors.json}"
BUILD="$HERE/build"
CXX="${CXX:-c++}"
mkdir -p "$BUILD"
ls "$E2EE"/build/mbedtls/*.o >/dev/null 2>&1 || bash "$E2EE/run.sh" "$VECTORS" >/dev/null
"$CXX" -std=c++17 -O1 -g -Wall -Wextra -Wno-unused-parameter -fsanitize=address,undefined \
  -I"$MBEDTLS_DIR/include" -I"$MBEDTLS_DIR/library" -I"$E2EE" -DMBEDTLS_CONFIG_FILE='"mbedtls_host_config.h"' \
  -I"$ROOT/src" -I"$ARDUINOJSON_DIR" \
  "$ROOT/src/services/e2ee/e2ee_crypto.cpp" "$ROOT/src/services/fw_sig.cpp" "$HERE/test_fwsig.cpp" \
  "$E2EE"/build/mbedtls/*.o -o "$BUILD/test_fwsig"
"$BUILD/test_fwsig" "$VECTORS"

# tools/fw_sign.py must sign the same bytes (needs python3 with `cryptography`)
PY="${PYTHON:-$ROOT/../servotrix_gps_tracker_webportal/.venv/bin/python}"
if [ -x "$PY" ]; then
  "$PY" - "$VECTORS" "$ROOT/tools" <<'PYEOF'
import json, sys
sys.path.insert(0, sys.argv[2])
import fw_sign
fw = json.load(open(sys.argv[1]))["firmware"]
msg = fw_sign.signed_bytes(fw["fw"], fw["hw"], fw["version"], bytes.fromhex(fw["sha256"]), fw["size"])
assert msg.hex() == fw["expect_msg_hex"], "fw_sign.py signed bytes differ from the vector"
pub = json.load(open(sys.argv[1]))["keys"][fw["signer"]]["public"]
manifest = {"v": 1, "fw": fw["fw"], "hw": fw["hw"], "version": fw["version"], "size": fw["size"],
            "sha256": fw["sha256"], "sig": fw["sig"]}
err = fw_sign.verify_manifest(manifest, bytes.fromhex(fw["image_hex"]), [fw_sign.b64u(bytes.fromhex(pub))])
assert err is None, err
print("fw_sign.py: signed bytes and manifest verify match the vector")
PYEOF
else
  echo "skip fw_sign.py cross-check (no python with cryptography at $PY)"
fi
