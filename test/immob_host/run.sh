#!/usr/bin/env bash
# Host test of the immobilizer state machine (src/services/immob/immob_engine.cpp, web
# portal docs/DIAGNOSTICS.md §2): not fitted, on -> pending -> on only after 10 s
# stationary (GNSS / OBD speed, engine idle), moving keeps pending, off immediate,
# persistence + reboot restore (released level first), save failures, factory reset.
#
#   test/immob_host/run.sh
#
# Needs only a host C++17 compiler. Nothing is downloaded.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
BUILD="$HERE/build"
CXX="${CXX:-c++}"
mkdir -p "$BUILD"
"$CXX" -std=c++17 -O1 -g -Wall -Wextra -Wno-unused-parameter -fsanitize=address,undefined \
  -I"$ROOT/src" "$ROOT/src/services/immob/immob_engine.cpp" "$HERE/test_immob.cpp" -o "$BUILD/test_immob"
"$BUILD/test_immob"
