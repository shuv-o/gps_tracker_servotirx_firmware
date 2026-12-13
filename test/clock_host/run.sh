#!/usr/bin/env bash
# Host test of the clock stale-time guard (src/core/clock_logic.h) and the GNSS record
# freshness check (src/services/gnss_fresh.h), ASan/UBSan.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
mkdir -p "$HERE/build"
"${CXX:-c++}" -std=c++17 -O1 -g -Wall -Wextra -fsanitize=address,undefined \
  -I"$ROOT/src" "$HERE/test_clock.cpp" -o "$HERE/build/test_clock"
"$HERE/build/test_clock"
