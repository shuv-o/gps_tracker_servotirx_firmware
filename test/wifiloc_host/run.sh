#!/usr/bin/env bash
# Host test of the Wi-Fi location filter/ranking (src/services/wifiloc_core.cpp,
# docs/MQTT_PROTOCOL.md `loc`): hotspot / multicast / _nomap APs dropped, strongest-first
# list capped at MAX_APS, duplicate BSSIDs keep the stronger reading, MAC formatting,
# includeInLoc() rules for basement hints vs learning samples.
#
#   test/wifiloc_host/run.sh
#
# Needs only a host C++17 compiler. Nothing is downloaded.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
BUILD="$HERE/build"
CXX="${CXX:-c++}"
mkdir -p "$BUILD"
"$CXX" -std=c++17 -O1 -g -Wall -Wextra -fsanitize=address,undefined \
  -I"$ROOT/src" "$ROOT/src/services/wifiloc_core.cpp" "$HERE/test_wifiloc.cpp" -o "$BUILD/test_wifiloc"
"$BUILD/test_wifiloc"
